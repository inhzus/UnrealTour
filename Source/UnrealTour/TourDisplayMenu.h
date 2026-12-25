#pragma once

#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "GameFramework/HUD.h"

namespace TourMenu
{
    using Color = FLinearColor;

    // Exact sRGB-to-Linear palette helper so colors match designer intent under UE tonemapping/gamma.
    inline Color Srgb(uint8 R, uint8 G, uint8 B, float A = 1.f)
    {
        Color Out = FLinearColor::FromSRGBColor(FColor(R, G, B, 255));
        Out.A = A;
        return Out;
    }

    // Unified GT7 / Forza Motorsport / F1-inspired editorial obsidian & racing vermilion palette.
    inline const Color Paper       = Srgb(245, 247, 251, 1.00f); // Crisp alabaster primary text
    inline const Color Soft        = Srgb(164, 174, 190, 1.00f); // Refined cool silver secondary
    inline const Color Muted       = Srgb(106, 117, 134, 1.00f); // Architectural graphite tertiary
    inline const Color Accent      = Srgb(232,  54,  28, 1.00f); // Flagship Racing Vermilion
    inline const Color AccentDeep  = Srgb(184,  32,  14, 1.00f); // Rich vermilion gradient base
    inline const Color AccentBright= Srgb(255,  94,  62, 1.00f); // Specular vermilion highlight
    inline const Color AccentDim   = Srgb(140,  28,  14, 1.00f); // Muted vermilion tone
    inline const Color Amber       = Srgb(245, 168,  38, 1.00f); // Motorsport caution amber
    inline const Color Cyan        = Srgb( 48, 200, 255, 1.00f); // Optical telemetry cyan
    inline const Color Mint        = Srgb( 34, 218, 138, 1.00f); // Sector fastest / saved mint
    inline const Color Warning     = Srgb(235,  36,  46, 1.00f); // Brake / alert crimson
    inline const Color Ink         = Srgb( 10,  12,  18, 1.00f); // Deep carbon ink
    inline const Color Rule        = Srgb(218, 228, 245, 0.11f); // Hairline architectural divider
    inline const Color RuleSubtle  = Srgb(218, 228, 245, 0.06f); // Ultra-delicate inner separator
    inline const Color Edge        = Srgb(220, 230, 248, 0.14f); // Crisp hairline frame
    inline const Color EdgeBright  = Srgb(240, 246, 255, 0.28f); // Specular top rim
    inline const Color Panel       = Srgb(  9,  12,  18, 0.80f); // Deep translucent obsidian glass
    inline const Color PanelDeep   = Srgb(  6,   8,  13, 0.90f); // Recessed carbon well
    inline const Color Raised      = Srgb( 16,  20,  30, 0.72f); // Subtle interactive lift
    inline const Color Hover       = Srgb(255, 255, 255, 0.055f);// Airy hover wash
    inline const Color ActiveGlass = Srgb(255, 255, 255, 0.095f);// Luminous active row wash
    inline const Color Selected    = Srgb( 48,  16,  12, 0.84f); // Inactive primary CTA carbon-vermilion
    inline const Color FooterBg    = Srgb(  6,   8,  13, 0.88f); // Slim translucent footer strip
    inline const Color ShadowCol   = Srgb(  0,   0,   0, 0.65f); // Optical drop shadow for bright scenes

    inline constexpr float TitleSize = 46, SectionSize = 22, LabelSize = 15.5f, BodySize = 14.5f, CaptionSize = 12.5f;
    inline constexpr const TCHAR* LightFace   = TEXT("Light");
    inline constexpr const TCHAR* RegularFace = TEXT("Regular");
    inline constexpr const TCHAR* BoldFace    = TEXT("Bold");
    inline constexpr const TCHAR* DisplayFace = TEXT("BoldItalic");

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
        const FTexture* WhiteTex;

        FSurface(AHUD& Owner, UCanvas& C)
            : Hud(Owner), Target(C), S(FMath::Min(C.SizeX/1600.f, C.SizeY/900.f)),
              Left((C.SizeX-1600*S)*.5f), Top((C.SizeY-900*S)*.5f),
              WhiteTex(FCanvasTileItem(FVector2D::ZeroVector, FVector2D(1,1), FLinearColor::White).Texture) {}

        void Box(float X, float Y, float W, float H, Color C) const
        {
            if (W>0 && H>0) Hud.DrawRect(C, Left+X*S, Top+Y*S, W*S, FMath::Max(1.f, H*S));
        }
        void Line(float X, float Y, float U, float V, Color C, float Weight=1) const
        {
            Hud.DrawLine(Left+X*S, Top+Y*S, Left+U*S, Top+V*S, C, FMath::Max(1.f, Weight*S));
        }

        // GPU-interpolated linear gradients (zero banding, single draw call).
        void QuadGrad(FVector2D TL, FVector2D TR, FVector2D BR, FVector2D BL,
                      Color CTL, Color CTR, Color CBR, Color CBL) const
        {
            FCanvasTriangleItem Mesh(FVector2D::ZeroVector, FVector2D::ZeroVector, FVector2D::ZeroVector, WhiteTex);
            Mesh.BlendMode = SE_BLEND_Translucent;
            Mesh.TriangleList.Reset();
            Mesh.TriangleList.Reserve(2);
            auto AddTri = [&](FVector2D A, FVector2D B, FVector2D C, Color CA, Color CB, Color CC)
            {
                auto& T = Mesh.TriangleList.AddDefaulted_GetRef();
                T.V0_Pos = A; T.V1_Pos = B; T.V2_Pos = C;
                T.V0_Color = CA; T.V1_Color = CB; T.V2_Color = CC;
                T.V0_UV = T.V1_UV = T.V2_UV = FVector2D::ZeroVector;
            };
            AddTri(TL, TR, BR, CTL, CTR, CBR);
            AddTri(TL, BR, BL, CTL, CBR, CBL);
            Target.DrawItem(Mesh);
        }
        void GradH(float X, float Y, float W, float H, Color LeftC, Color RightC) const
        {
            if (W<=0 || H<=0) return;
            const float X0 = Left+X*S, Y0 = Top+Y*S, X1 = X0+W*S, Y1 = Y0+H*S;
            QuadGrad({X0,Y0}, {X1,Y0}, {X1,Y1}, {X0,Y1}, LeftC, RightC, RightC, LeftC);
        }
        void GradV(float X, float Y, float W, float H, Color TopC, Color BotC) const
        {
            if (W<=0 || H<=0) return;
            const float X0 = Left+X*S, Y0 = Top+Y*S, X1 = X0+W*S, Y1 = Y0+H*S;
            QuadGrad({X0,Y0}, {X1,Y0}, {X1,Y1}, {X0,Y1}, TopC, TopC, BotC, BotC);
        }
        void ScrimH(float NormX0, float NormX1, Color LeftC, Color RightC) const
        {
            const float X0 = Target.SizeX * NormX0, X1 = Target.SizeX * NormX1;
            QuadGrad({X0,0}, {X1,0}, {X1,float(Target.SizeY)}, {X0,float(Target.SizeY)}, LeftC, RightC, RightC, LeftC);
        }
        void ScrimV(float NormY0, float NormY1, Color TopC, Color BotC) const
        {
            const float Y0 = Target.SizeY * NormY0, Y1 = Target.SizeY * NormY1;
            QuadGrad({0,Y0}, {float(Target.SizeX),Y0}, {float(Target.SizeX),Y1}, {0,Y1}, TopC, TopC, BotC, BotC);
        }

        void Round(float X, float Y, float W, float H, float Radius, Color C) const
        {
            if (W<=0 || H<=0) return;
            const float PX=Left+X*S, PY=Top+Y*S, PW=W*S, PH=H*S;
            const float R=FMath::Min(Radius*S,FMath::Min(PW,PH)*.5f);
            if (R<1.f) { Hud.DrawRect(C,PX,PY,PW,PH); return; }
            const int32 Segs=FMath::Clamp(FMath::CeilToInt(R*.45f),4,10);
            const int32 Total=4*(Segs+1);
            TArray<FVector2D,TInlineAllocator<48>> Pts;
            Pts.Reserve(Total);
            const float X0=PX+R, X1=PX+PW-R, Y0=PY+R, Y1=PY+PH-R;
            const float Cx[4]={X1,X1,X0,X0}, Cy[4]={Y0,Y1,Y1,Y0}, A0[4]={-HALF_PI,0.f,HALF_PI,PI};
            for (int32 Corner=0;Corner<4;++Corner)
                for (int32 I=0;I<=Segs;++I)
                {
                    const float A=A0[Corner]+HALF_PI*(float(I)/float(Segs));
                    Pts.Emplace(Cx[Corner]+R*FMath::Cos(A),Cy[Corner]+R*FMath::Sin(A));
                }
            const FVector2D Center(PX+PW*.5f,PY+PH*.5f);
            FCanvasTriangleItem Item(FVector2D::ZeroVector,FVector2D::ZeroVector,FVector2D::ZeroVector,WhiteTex);
            Item.BlendMode=SE_BLEND_Translucent;
            Item.TriangleList.SetNumUninitialized(Total);
            for (int32 I=0;I<Total;++I)
            {
                FCanvasUVTri& Tri=Item.TriangleList[I];
                Tri.V0_Pos=Center; Tri.V1_Pos=Pts[I]; Tri.V2_Pos=Pts[(I+1)%Total];
                Tri.V0_UV=Tri.V1_UV=Tri.V2_UV=FVector2D::ZeroVector;
                Tri.V0_Color=Tri.V1_Color=Tri.V2_Color=C;
            }
            Target.DrawItem(Item);
        }
        void RoundBorder(float X, float Y, float W, float H, float Radius, Color Fill, Color Border) const
        {
            Round(X, Y, W, H, Radius, Border);
            Round(X+1, Y+1, W-2, H-2, FMath::Max(1.f, Radius-1), Fill);
        }

        // Editorial architectural glass pane: crisp minimal silhouette, feathered sheen, zero heavy rounded cage.
        void Pane(float X, float Y, float W, float H, float Alpha = 0.80f) const
        {
            GradV(X, Y, W, H, Srgb(11, 14, 21, Alpha), Srgb(6, 8, 13, FMath::Min(0.92f, Alpha + 0.08f)));
            // Subtle top specular hairline + ultra-delicate perimeter framing
            Box(X, Y, W, 1, EdgeBright);
            Box(X, Y+H-1, W, 1, Rule);
            Box(X, Y, 1, H, RuleSubtle);
            Box(X+W-1, Y, 1, H, RuleSubtle);
        }

        // Precision optical viewfinder corner ticks for 3D viewports & technical schematics.
        void Bracket(float X, float Y, float W, float H, float Len, Color C, float Weight = 1.5f) const
        {
            Line(X, Y, X+Len, Y, C, Weight);           Line(X, Y, X, Y+Len, C, Weight);
            Line(X+W, Y, X+W-Len, Y, C, Weight);       Line(X+W, Y, X+W, Y+Len, C, Weight);
            Line(X, Y+H, X+Len, Y+H, C, Weight);       Line(X, Y+H, X, Y+H-Len, C, Weight);
            Line(X+W, Y+H, X+W-Len, Y+H, C, Weight);   Line(X+W, Y+H, X+W, Y+H-Len, C, Weight);
        }

        // Editorial list row: zero box clutter when inactive; smooth luminous wash & vermilion bar when active.
        void Row(float X, float Y, float W, float H, float Radius, bool Active, bool Hovered, bool Primary=false) const
        {
            if (Primary && Active)
            {
                // Soft ambient shadow + rich racing vermilion gradient CTA
                Box(X+2, Y+4, W-4, H, Srgb(0, 0, 0, 0.36f));
                GradV(X, Y, W, H, Accent, AccentDeep);
                GradH(X, Y, W*.45f, H, Srgb(255, 135, 95, 0.16f), Srgb(255, 135, 95, 0.0f));
                Box(X, Y, W, 1, AccentBright);
                Box(X, Y+H-1, W, 1, Srgb(120, 16, 8, 0.85f));
                return;
            }
            if (Primary)
            {
                GradH(X, Y, W, H, Hovered ? Srgb(112, 26, 16, 0.86f) : Selected, Srgb(18, 12, 16, 0.78f));
                Box(X, Y, 3, H, Hovered ? AccentBright : Accent);
                Box(X, Y, W, 1, Hovered ? Srgb(255, 108, 72, 0.50f) : Srgb(232, 54, 28, 0.32f));
                Box(X, Y+H-1, W, 1, Rule);
                return;
            }
            if (Active)
            {
                // Airy luminous directional wash + clean horizontal framing (rail drawn by caller or bar)
                GradH(X, Y, W, H, Srgb(232, 54, 28, 0.16f), Srgb(255, 255, 255, 0.045f));
                GradH(X, Y, W, H, ActiveGlass, Srgb(255, 255, 255, 0.025f));
                Box(X, Y, W, 1, Srgb(255, 255, 255, 0.16f));
                Box(X, Y+H-1, W, 1, Srgb(255, 255, 255, 0.08f));
                if (Radius >= 0.f) Box(X, Y+4, 3, H-8, Accent);
                return;
            }
            if (Hovered)
            {
                GradH(X, Y, W, H, Hover, Srgb(255, 255, 255, 0.015f));
                Box(X, Y+6, 2, H-12, Srgb(255, 255, 255, 0.30f));
            }
            // Delicate architectural hairline divider along bottom edge
            Box(X+4, Y+H-1, W-8, 1, RuleSubtle);
        }

        // Tactile circular automotive paint jewel with dark bezel + specular upper sheen.
        void PaintChip(float CX, float CY, float D, Color PaintCol, bool Picked, bool Hovered) const
        {
            const float R = D*.5f;
            if (Picked)
            {
                // Crisp outer selection halo
                Round(CX-R-4, CY-R-4, D+8, D+8, R+4, Paper);
                Round(CX-R-2.5f, CY-R-2.5f, D+5, D+5, R+2.5f, PanelDeep);
            }
            else if (Hovered)
            {
                Round(CX-R-3, CY-R-3, D+6, D+6, R+3, EdgeBright);
                Round(CX-R-1.5f, CY-R-1.5f, D+3, D+3, R+1.5f, PanelDeep);
            }
            else
            {
                // Dark recessed ring guarantees white/yellow/black paints all read on dark or sunlit backdrops
                Round(CX-R-1.5f, CY-R-1.5f, D+3, D+3, R+1.5f, Srgb(0, 0, 0, 0.55f));
                Round(CX-R-1.0f, CY-R-1.0f, D+2, D+2, R+1.0f, Edge);
            }
            Round(CX-R, CY-R, D, D, R, PaintCol);
            // Subtle upper clear-coat specular arc
            Round(CX-R*.55f, CY-R*.76f, D*.55f, D*.22f, D*.11f, Srgb(255, 255, 255, 0.24f));
        }

        void Badge(float X, float Y, float W, float H, const FString& Label, Color DotColor, Color TextColor) const
        {
            GradV(X, Y, W, H, Srgb(12, 16, 24, 0.84f), Srgb(7, 9, 14, 0.90f));
            Box(X, Y, W, 1, EdgeBright);
            Box(X, Y+H-1, W, 1, Rule);
            Box(X, Y, 2.5f, H, DotColor);
            Pill(X+15, Y+H*.5f-3.5f, 7, 7, DotColor);
            Text(Label, X+W*.5f+7, Y+H*.5f, 11.f, TextColor, BoldFace, true, 165, true);
        }

        void Brand() const
        {
            // Sharp precision motorsport triple speed-slash monogram
            for (int I=0; I<3; ++I)
            {
                const Color Bar = I==0 ? AccentBright : I==1 ? Accent : Srgb(232, 54, 28, 0.52f);
                Line(62+I*10.5f, 49, 70.5f+I*10.5f, 31, Bar, 4.5f);
            }
            Text(TEXT("UNREALTOUR"), 102, 40, 14.5f, Paper, DisplayFace, false, 90, true);
            Box(234, 32, 1, 16, EdgeBright);
            Text(TEXT("MOTORSPORT"), 248, 40, 10.5f, Soft, LightFace, false, 220, true);
        }

        void Keycap(float X, float Y, float Width, float Height, const TCHAR* Keys) const
        {
            Box(X, Y, Width, Height, Srgb(18, 23, 34, 0.85f));
            Box(X, Y, Width, 1, EdgeBright);
            Box(X, Y+Height-1, Width, 1, Rule);
            Box(X, Y, 1, Height, Rule);
            Box(X+Width-1, Y, 1, Height, Rule);
            Text(Keys, X+Width*.5f, Y+Height*.5f, 10.5f, Paper, BoldFace, true, 80);
        }

        void Hint(float X, float Width, const TCHAR* Keys, const TCHAR* Action) const
        {
            Keycap(X, 847, Width, 26, Keys);
            Text(Action, X+Width+12, 860, 13.f, Soft, RegularFace, false, 30);
        }

        void Footer() const
        {
            Hud.DrawRect(FooterBg, 0, Top+824*S, Target.SizeX, Target.SizeY);
            Hud.DrawRect(Edge, 0, Top+824*S, Target.SizeX, FMath::Max(1.f, S));
        }

        void Pill(float X, float Y, float W, float H, Color C) const
        {
            Round(X, Y, W, H, FMath::Min(W, H) * .5f, C);
        }

        FSlateFontInfo Font(float Size, const TCHAR* Face, int32 Tracking = 0, bool bMono = false) const
        {
            FSlateFontInfo Info(GEngine->GetLargeFont(), FMath::Max(6.f, FMath::RoundToFloat(Size*S)), FName(Face));
            Info.LetterSpacing = Tracking;
            Info.bForceMonospaced = bMono;
            return Info;
        }

        void Text(const FString& Str, float X, float Y, float Size, Color C,
                  const TCHAR* Face = RegularFace, bool Center = false,
                  int32 Tracking = 0, bool bShadow = false, bool bMono = false) const
        {
            FLabel Item({FMath::RoundToFloat(Left+X*S), FMath::RoundToFloat(Top+Y*S)},
                        FStringView(Str), Font(Size, Face, Tracking, bMono), C);
            Item.bCentreX = Center;
            Item.bCentreY = true;
            if (bShadow) Item.EnableShadow(ShadowCol, FVector2D(0, FMath::Max(1.f, 1.25f*S)));
            Target.DrawItem(Item);
        }

        void TextRight(const FString& Str, float RightX, float Y, float Size, Color C,
                       const TCHAR* Face = RegularFace, int32 Tracking = 0,
                       bool bShadow = false, bool bMono = false) const
        {
            const auto F = Font(Size, Face, Tracking, bMono);
            const float W = FLabel({0,0}, FStringView(Str), F, C).Width();
            FLabel Item({FMath::RoundToFloat(Left+RightX*S - W), FMath::RoundToFloat(Top+Y*S)},
                        FStringView(Str), F, C);
            Item.bCentreX = false;
            Item.bCentreY = true;
            if (bShadow) Item.EnableShadow(ShadowCol, FVector2D(0, FMath::Max(1.f, 1.25f*S)));
            Target.DrawItem(Item);
        }

        void Micro(const FString& Str, float X, float Y, Color C, bool Center = false, float Size = 10.f) const
        {
            Text(Str, X, Y, Size, C, BoldFace, Center, 185, true);
        }

        void Paragraph(const FString& Str, float X, float Y, float W, float Size, Color C, int MaxLines = 6) const
        {
            TArray<FString> Words;
            Str.ParseIntoArrayWS(Words);
            const auto Typeface = Font(Size, RegularFace);
            auto Fits = [&](const FString& A) { return FLabel({0,0}, FStringView(A), Typeface, C).Width() <= W*S; };
            FString LineStr;
            for (const FString& Word : Words)
            {
                const FString Next = LineStr.IsEmpty() ? Word : LineStr + TEXT(" ") + Word;
                if (Fits(Next)) { LineStr = Next; continue; }
                if (--MaxLines == 0 || LineStr.IsEmpty())
                {
                    LineStr = Next;
                    while (!LineStr.IsEmpty() && !Fits(LineStr + TEXT("..."))) LineStr.LeftChopInline(1);
                    LineStr += TEXT("...");
                    break;
                }
                Text(LineStr, X, Y, Size, C);
                Y += Size * 1.78f;
                LineStr = Word;
            }
            Text(LineStr, X, Y, Size, C);
        }
    };
}
