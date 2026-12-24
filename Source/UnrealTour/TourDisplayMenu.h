#pragma once

#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "GameFramework/HUD.h"

namespace TourMenu
{
    using Color = FLinearColor;
    // Linear values. Amber signals interaction, neutral surfaces carry the hierarchy.
    inline const Color Paper(.925f,.93f,.95f), Soft(.47f,.50f,.56f), Accent(1.f,.435f,.075f),
        Ink(.004f,.0045f,.006f), Rule(.09f,.10f,.125f), Panel(.009f,.010f,.014f,.93f),
        Edge(.8f,.85f,1.f,.13f), Raised(.027f,.030f,.039f), Hover(.065f,.07f,.085f),
        Selected(.092f,.055f,.025f), Warning(1.f,.21f,.15f);
    inline constexpr float TitleSize=46, SectionSize=22, LabelSize=17, BodySize=15, CaptionSize=14;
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
            const int N=FMath::RoundToInt(S*Radius);
            const float Y0=FMath::RoundToFloat(Top+Y*S),Y1=FMath::RoundToFloat(Top+(Y+H)*S);
            Hud.DrawRect(C,Left+X*S,Y0+N,W*S,Y1-Y0-2*N);
            for (int I=0;I<N;++I)
            {
                const float T=(I+.5f)/N-1;
                const float D=N*(1-FMath::Sqrt(1-T*T));
                Hud.DrawRect(C,Left+X*S+D,Y0+I,W*S-D*2,1);
                Hud.DrawRect(C,Left+X*S+D,Y1-I-1,W*S-D*2,1);
            }
        }
        void Card(float X,float Y,float W,float H) const
        {
            Round(X,Y+5,W,H,16,Color(.002f,.002f,.004f,.28f));
            Round(X,Y,W,H,16,Edge);
            Round(X+1,Y+1,W-2,H-2,15,Panel);
            Box(X+16,Y,W-32,1,Edge);
            for (int I=0;I<16;++I)
                Box(X+10,Y+2+I*4,W-20,4,Color(.8f,.85f,1.f,.014f*(16-I)/16));
        }
        void Brand() const
        {
            for (int I=0;I<3;++I) Line(66+I*14,54,77+I*14,32,Accent,8);
            Text(TEXT("UNREALTOUR"),119,43,LabelSize,Paper,DisplayFace);
        }
        void Hint(float X,float Width,const TCHAR* Keys,const TCHAR* Action) const
        {
            Round(X,842,Width,34,7,Rule);
            Round(X+1,843,Width-2,31,6,Raised);
            Text(Keys,X+Width/2,859,13,Paper,BoldFace,true);
            Text(Action,X+Width+14,859,BodySize,Paper);
        }
        void Pill(float X,float Y,float W,float H,Color C) const
        {
            if (W<H) { Round(X,Y,W,H,W/2,C); return; }
            const float R=H/2;
            // Pixel-aligned scan lines keep rounded edges consistent from 720p to 4K.
            const int N=FMath::RoundToInt(S*H);
            for (int I=0;I<N;++I)
            {
                const float T=(I+.5f)*2/N-1;
                const float D=R*(1-FMath::Sqrt(1-T*T));
                Hud.DrawRect(C,Left+(X+D)*S,FMath::RoundToFloat(Top+Y*S)+I,(W-D*2)*S,1);
            }
        }
        FSlateFontInfo Font(float Size,const TCHAR* Face) const
        {
            return FSlateFontInfo(GEngine->GetLargeFont(),FMath::RoundToFloat(Size*S),FName(Face));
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
