#pragma once

#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "GameFramework/HUD.h"

namespace TourMenu
{
    using Color = FLinearColor;
    // Linear values — unified GT7-inspired modern motorsport glass palette.
    inline const Color Paper(.95f,.96f,.985f,1.f);
    inline const Color Soft(.52f,.57f,.66f,1.f);
    inline const Color Muted(.32f,.36f,.44f,1.f);
    inline const Color Accent(1.f,.44f,.075f,1.f);
    inline const Color AccentBright(1.f,.58f,.18f,1.f);
    inline const Color AccentDim(.55f,.21f,.03f,1.f);
    inline const Color Cyan(.16f,.78f,1.f,1.f);
    inline const Color Mint(.10f,.92f,.58f,1.f);
    inline const Color Warning(1.f,.18f,.14f,1.f);
    inline const Color Ink(.004f,.005f,.009f,1.f);
    inline const Color Rule(.13f,.16f,.22f,.85f);
    inline const Color Panel(.007f,.009f,.015f,.86f);
    inline const Color PanelDeep(.005f,.007f,.011f,.92f);
    inline const Color Edge(.74f,.82f,.98f,.13f);
    inline const Color EdgeBright(.88f,.93f,1.f,.26f);
    inline const Color Raised(.016f,.020f,.030f,.90f);
    inline const Color Hover(.034f,.042f,.062f,.94f);
    inline const Color ActiveGlass(.044f,.055f,.080f,.96f);
    inline const Color ActiveTint(.14f,.068f,.022f,.52f);
    inline const Color Selected(.075f,.040f,.018f,.92f);
    inline const Color FooterBg(.004f,.006f,.010f,.86f);

    inline constexpr float TitleSize=44, SectionSize=21, LabelSize=16, BodySize=15, CaptionSize=13;
    inline constexpr const TCHAR* BoldFace=TEXT("Bold");
    inline constexpr const TCHAR* DisplayFace=TEXT("BoldItalic");

    // Keep the same font metrics for wrapping and drawing at fractional viewport scales.
    struct FLabel : FCanvasTextStringViewItem
    {
        using FCanvasTextStringViewItem::FCanvasTextStringViewItem;
        float Width() const { return GetTextSize(1).X; }
    };

    struct FSurface
    {
        AHUD& Hud;
        UCanvas& Target;
        const float S, Left, Top;
        FSurface(AHUD& Owner,UCanvas& C)
            : Hud(Owner), Target(C), S(FMath::Min(C.SizeX/1600.f,C.SizeY/900.f)),
              Left((C.SizeX-1600*S)*.5f), Top((C.SizeY-900*S)*.5f) {}

        void Box(float X,float Y,float W,float H,Color C) const
        {
            if (W>0 && H>0) Hud.DrawRect(C,Left+X*S,Top+Y*S,W*S,FMath::Max(1.f,H*S));
        }
        void Line(float X,float Y,float U,float V,Color C,float Weight=1) const
        {
            Hud.DrawLine(Left+X*S,Top+Y*S,Left+U*S,Top+V*S,C,FMath::Max(1.f,Weight*S));
        }
        void Round(float X,float Y,float W,float H,float Radius,Color C) const
        {
            if (W<=0 || H<=0) return;
            const float R=FMath::Min(Radius,FMath::Min(W,H)*.5f);
            const int N=FMath::Max(1,FMath::RoundToInt(S*R));
            const float Y0=FMath::RoundToFloat(Top+Y*S), Y1=FMath::RoundToFloat(Top+(Y+H)*S);
            if (Y1-Y0-2*N>0) Hud.DrawRect(C,Left+X*S,Y0+N,W*S,Y1-Y0-2*N);
            for (int I=0;I<N;++I)
            {
                const float T=(I+.5f)/N-1;
                const float D=N*(1-FMath::Sqrt(FMath::Max(0.f,1-T*T)));
                Hud.DrawRect(C,Left+X*S+D,Y0+I,W*S-D*2,1);
                Hud.DrawRect(C,Left+X*S+D,Y1-I-1,W*S-D*2,1);
            }
        }
        void RoundBorder(float X,float Y,float W,float H,float Radius,Color Fill,Color Border) const
        {
            Round(X,Y,W,H,Radius,Border);
            Round(X+1,Y+1,W-2,H-2,FMath::Max(1.f,Radius-1),Fill);
        }
        void Card(float X,float Y,float W,float H) const
        {
            // Soft layered elevation shadow
            Round(X-1,Y+7,W+2,H,15,Color(.001f,.002f,.004f,.24f));
            Round(X,Y+3,W,H,14,Color(.001f,.002f,.004f,.34f));
            // Frosted obsidian glass body with hairline cool border
            RoundBorder(X,Y,W,H,14,Panel,Edge);
            // Subtle top glass sheen gradient
            for (int I=0;I<14;++I)
                Box(X+14,Y+2+I*4,W-28,4,Color(.78f,.86f,1.f,.015f*(14-I)/14));
            // Crisp top specular rim
            Box(X+18,Y,W-36,1,EdgeBright);
        }
        void Row(float X,float Y,float W,float H,float Radius,bool Active,bool Hovered,bool Primary=false) const
        {
            if (Primary && Active)
            {
                Round(X,Y+2,W,H,Radius,Color(.001f,.001f,.002f,.35f));
                RoundBorder(X,Y,W,H,Radius,Accent,AccentBright);
                for (int I=0;I<6;++I)
                    Box(X+8,Y+2+I*3,W-16,3,Color(1.f,.92f,.80f,.075f*(6-I)/6));
                Box(X+10,Y,W-20,1,Color(1.f,.88f,.72f,.65f));
                return;
            }
            if (Primary)
            {
                RoundBorder(X,Y,W,H,Radius,Hovered?Color(.16f,.075f,.022f,.95f):Selected,
                    Hovered?Accent:Color(1.f,.44f,.075f,.42f));
                Box(X+10,Y,W-20,1,Color(1.f,.56f,.20f,.38f));
                return;
            }
            if (Active)
            {
                Round(X,Y+2,W,H,Radius,Color(.001f,.001f,.003f,.28f));
                RoundBorder(X,Y,W,H,Radius,ActiveGlass,Color(1.f,.52f,.18f,.55f));
                // Subtle warm directional wash on left edge
                for (int I=0;I<10;++I)
                    Box(X+2+I*14,Y+2,14,H-4,Color(1.f,.44f,.075f,.065f*(10-I)/10));
                Box(X+10,Y,W-20,1,EdgeBright);
                Round(X+3,Y+8,3.5f,H-16,1.75f,Accent);
                return;
            }
            RoundBorder(X,Y,W,H,Radius,Hovered?Hover:Raised,Hovered?EdgeBright:Color(.72f,.80f,.96f,.08f));
        }
        void Badge(float X,float Y,float W,float H,const FString& Label,Color DotColor,Color TextColor) const
        {
            RoundBorder(X,Y,W,H,H*.5f,PanelDeep,Edge);
            Box(X+H*.5f,Y,W-H,1,EdgeBright);
            Pill(X+16,Y+H*.5f-4.f,8,8,DotColor);
            Text(Label,X+W*.5f+7,Y+H*.5f,CaptionSize,TextColor,BoldFace,true);
        }
        void Brand() const
        {
            // Precision motorsport speed-slash monogram
            for (int I=0;I<3;++I)
            {
                const Color Bar=I==0?AccentBright:I==1?Accent:Color(1.f,.44f,.075f,.62f);
                Line(64+I*12,51,73+I*12,33,Bar,5.5f);
            }
            Text(TEXT("UNREALTOUR"),108,42,15,Paper,DisplayFace);
            Box(238,34,1,16,Edge);
            Text(TEXT("MOTORSPORT"),250,42,11,Soft,BoldFace);
        }
        void Keycap(float X,float Y,float Width,float Height,const TCHAR* Keys) const
        {
            RoundBorder(X,Y,Width,Height,6,Raised,Edge);
            Box(X+6,Y,Width-12,1,EdgeBright);
            Text(Keys,X+Width*.5f,Y+Height*.5f,12,Paper,BoldFace,true);
        }
        void Hint(float X,float Width,const TCHAR* Keys,const TCHAR* Action) const
        {
            Keycap(X,844,Width,30,Keys);
            Text(Action,X+Width+13,859,14,Soft,BoldFace);
        }
        void Footer() const
        {
            Hud.DrawRect(FooterBg,0,Top+818*S,Target.SizeX,Target.SizeY);
            Hud.DrawRect(Edge,0,Top+818*S,Target.SizeX,FMath::Max(1.f,S));
        }
        void Pill(float X,float Y,float W,float H,Color C) const
        {
            if (W<=0 || H<=0) return;
            if (W<H) { Round(X,Y,W,H,W/2,C); return; }
            const float R=H/2;
            // Pixel-aligned scan lines keep rounded edges consistent from 720p to 4K.
            const int N=FMath::Max(1,FMath::RoundToInt(S*H));
            for (int I=0;I<N;++I)
            {
                const float T=(I+.5f)*2/N-1;
                const float D=R*(1-FMath::Sqrt(FMath::Max(0.f,1-T*T)));
                Hud.DrawRect(C,Left+(X+D)*S,FMath::RoundToFloat(Top+Y*S)+I,(W-D*2)*S,1);
            }
        }
        FSlateFontInfo Font(float Size,const TCHAR* Face) const
        {
            return FSlateFontInfo(GEngine->GetLargeFont(),FMath::Max(6.f,FMath::RoundToFloat(Size*S)),FName(Face));
        }
        void Text(const FString& Str,float X,float Y,float Size,Color C,const TCHAR* Face=TEXT("Regular"),bool Center=false) const
        {
            FLabel Item({FMath::RoundToFloat(Left+X*S),FMath::RoundToFloat(Top+Y*S)},FStringView(Str),Font(Size,Face),C);
            Item.bCentreX=Center;
            Item.bCentreY=true;
            Target.DrawItem(Item);
        }
        void Paragraph(const FString& Str,float X,float Y,float W,float Size,Color C,int MaxLines=6) const
        {
            TArray<FString> Words;
            Str.ParseIntoArrayWS(Words);
            const auto Typeface=Font(Size,TEXT("Regular"));
            auto Fits=[&](const FString& A){ return FLabel({0,0},FStringView(A),Typeface,C).Width()<=W*S; };
            FString Row;
            for (const FString& Word: Words)
            {
                const FString Next=Row.IsEmpty()?Word:Row+TEXT(" ")+Word;
                if (Fits(Next)) { Row=Next; continue; }
                if (--MaxLines==0 || Row.IsEmpty())
                {
                    Row=Next;
                    while (!Row.IsEmpty() && !Fits(Row+TEXT("..."))) Row.LeftChopInline(1);
                    Row+=TEXT("...");
                    break;
                }
                Text(Row,X,Y,Size,C);
                Y+=Size*1.82f;
                Row=Word;
            }
            Text(Row,X,Y,Size,C);
        }
    };
}
