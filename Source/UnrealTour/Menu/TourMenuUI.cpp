#include "TourMenuUI.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"
#include "../TourDisplay.h"
#include "../TourMode.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Framework/Application/SlateApplication.h"
#include "Fonts/FontMeasure.h"
#include "Rendering/SlateRenderer.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace
{
    const FName HitStart(TEXT("MenuStart"));
    const FName HitSettings(TEXT("MenuSettings"));
    const FName HitQuit(TEXT("MenuQuit"));
    const FName HitVehiclePrev(TEXT("MenuVehiclePrev"));
    const FName HitVehicleNext(TEXT("MenuVehicleNext"));
    const FName HitTrackPrev(TEXT("MenuTrackPrev"));
    const FName HitTrackNext(TEXT("MenuTrackNext"));
    const FName HitVariationPrev(TEXT("MenuVariationPrev"));
    const FName HitVariationNext(TEXT("MenuVariationNext"));
    const FName HitMapViewPrev(TEXT("MenuMapViewPrev"));
    const FName HitMapViewNext(TEXT("MenuMapViewNext"));
    FName HitPaint(int32 Index) { return FName(*FString::Printf(TEXT("MenuPaint%d"), Index)); }

    const FLinearColor White(.98f, .99f, 1.f), Mist(.72f, .80f, .90f), Dim(.46f, .54f, .64f);
    const FLinearColor Shadow(.002f, .005f, .010f, .85f), Line(1.f, 1.f, 1.f, .14f);
    const FLinearColor Ice(.19f, .79f, 1.f), Mint(.12f, 1.f, .63f), Amber(1.f, .55f, .12f);
    const FLinearColor PanelFill(.006f, .012f, .022f, .80f), TileFill(.004f, .008f, .016f, .62f);
    const FLinearColor SectorUi[3] = {
        FLinearColor(.12f, .62f, 1.f, 1.f), FLinearColor(1.f, .46f, .10f, 1.f), FLinearColor(.14f, .95f, .58f, 1.f)
    };

    TFunction<bool(ATourDriver&)>& SettingsHookStorage()
    {
        static TFunction<bool(ATourDriver&)> Hook;
        return Hook;
    }

    TArray<FString> WrapText(const FString& Text, int32 MaxChars)
    {
        TArray<FString> Lines;
        TArray<FString> Words;
        Text.ParseIntoArray(Words, TEXT(" "), true);
        FString Current;
        for (const FString& Word : Words)
        {
            if (!Current.IsEmpty() && Current.Len() + 1 + Word.Len() > MaxChars)
            {
                Lines.Add(Current);
                Current.Reset();
            }
            if (!Current.IsEmpty()) Current += TEXT(" ");
            Current += Word;
        }
        if (!Current.IsEmpty()) Lines.Add(Current);
        return Lines;
    }

    FString PaintShortName(const FString& Name)
    {
        if (Name.Contains(TEXT("Yellow"))) return TEXT("YELLOW");
        if (Name.Contains(TEXT("Silver"))) return TEXT("SILVER");
        if (Name.Contains(TEXT("White"))) return TEXT("WHITE");
        if (Name.Contains(TEXT("Black"))) return TEXT("BLACK");
        return Name.ToUpper();
    }

    FString GroupNumber(int32 Value)
    {
        FString Raw = FString::FromInt(Value);
        FString Out;
        for (int32 I = 0; I < Raw.Len(); ++I)
        {
            if (I > 0 && (Raw.Len() - I) % 3 == 0) Out += TEXT(",");
            Out += Raw[I];
        }
        return Out;
    }
}

namespace TourMenu
{
    void SetSettingsHook(FSettingsHook Hook)
    {
        SettingsHookStorage() = MoveTemp(Hook);
    }

    bool OpenSettings(ATourDriver& Owner)
    {
        if (TFunction<bool(ATourDriver&)>& Hook = SettingsHookStorage())
        {
            if (Hook(Owner)) return true;
        }
        if (!Owner.MenuSettingsCommand.IsEmpty())
        {
            if (APlayerController* PC = Cast<APlayerController>(Owner.GetController()))
            {
                PC->ConsoleCommand(Owner.MenuSettingsCommand);
                return true;
            }
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR MENU settings requested (no settings provider registered)"));
        Owner.MenuShowStatus(TEXT("SETTINGS PANEL NOT INSTALLED  /  SEE Docs/MainMenu.md"), 3.5);
        return false;
    }
}

void ATourDisplay::DrawMainMenu()
{
    ATourDriver* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas) return;
    const TourMenu::FMenuState& Menu = Car->Menu;
    const TourMenu::FVehicleEntry& Vehicle = TourMenu::GetVehicle(Menu);
    const TourMenu::FPaintVariant& Paint = TourMenu::GetPaint(Menu);
    const TourMenu::FTrackEntry& Track = TourMenu::GetTrack(Menu);
    const TourMenu::FTrackVariant& Variation = TourMenu::GetVariation(Menu);
    const float S = FMath::Min(Canvas->SizeX / 1600.f, Canvas->SizeY / 900.f);
    if (S <= 0.f) return;
    const float W = Canvas->SizeX / S, H = Canvas->SizeY / S;
    const int32 Focus = Menu.Focus;
    float MouseX = -1.f, MouseY = -1.f;
    const bool bMouse = PlayerOwner && PlayerOwner->GetMousePosition(MouseX, MouseY);

    auto Rect = [&](float X, float Y, float Width, float Height, const FLinearColor& Ink)
    {
        if (Width > 0.f && Height > 0.f) DrawRect(Ink, X * S, Y * S, Width * S, Height * S);
    };
    auto Border = [&](float X, float Y, float Width, float Height, const FLinearColor& Ink, float Thick = 1.f)
    {
        Rect(X, Y, Width, Thick, Ink);
        Rect(X, Y + Height - Thick, Width, Thick, Ink);
        Rect(X, Y, Thick, Height, Ink);
        Rect(X + Width - Thick, Y, Thick, Height, Ink);
    };
    auto Text = [&](const FString& Str, float X, float Y, float Size, const FLinearColor& Ink,
                    const TCHAR* Style = TEXT("Regular"), bool bCentreX = false, bool bCentreY = false, float Stretch = 1.f)
    {
        const FSlateFontInfo Font(GEngine->GetLargeFont(), FMath::Max(6.f, FMath::RoundToFloat(Size * S * Stretch)), FName(Style));
        FCanvasTextStringViewItem Item(FVector2D(FMath::RoundToFloat(X * S), FMath::RoundToFloat(Y * S)),
            FStringView(Str), Font, Ink);
        Item.bCentreX = bCentreX;
        Item.bCentreY = bCentreY;
        Item.Scale.Y = 1.f / Stretch;
        Item.EnableShadow(Shadow, FVector2D(0, FMath::Max(1.f, S)));
        Canvas->DrawItem(Item);
    };
    auto Hit = [&](float X, float Y, float Width, float Height, FName Name)
    {
        AddHitBox(FVector2D(X * S, Y * S), FVector2D(Width * S, Height * S), Name, true);
    };
    auto Hover = [&](float X, float Y, float Width, float Height)
    {
        return bMouse && MouseX >= X * S && MouseX <= (X + Width) * S && MouseY >= Y * S && MouseY <= (Y + Height) * S;
    };
    auto Gradient = [&](float X, float Y, float Width, float Height, const FLinearColor& Top, const FLinearColor& Bottom, bool bVertical)
    {
        const int32 Steps = 12;
        for (int32 I = 0; I < Steps; ++I)
        {
            const float T = float(I) / (Steps - 1);
            const FLinearColor C = FMath::Lerp(Top, Bottom, T);
            if (bVertical) Rect(X, Y + Height * I / Steps, Width, Height / Steps + 1.f, C);
            else Rect(X + Width * I / Steps, Y, Width / Steps + 1.f, Height, C);
        }
    };
    auto TextRight = [&](const FString& Str, float RightX, float Y, float Size, const FLinearColor& Ink,
                         const TCHAR* Style = TEXT("Regular"), float Stretch = 1.f)
    {
        const FSlateFontInfo Font(GEngine->GetLargeFont(), FMath::Max(6.f, FMath::RoundToFloat(Size * S * Stretch)), FName(Style));
        float Width = Str.Len() * Size * 0.55f;
        if (FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer())
            Width = FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(Str, Font).X / S;
        Text(Str, RightX - Width, Y, Size, Ink, Style, false, false, Stretch);
    };

    // Full-screen vignette bands keep HUD text legible over the live 3D scene.
    Gradient(0, 0, W, 116, FLinearColor(0.002f, 0.004f, 0.01f, .78f), FLinearColor(0.002f, 0.004f, 0.01f, 0.f), true);
    Gradient(0, H - 104, W, 104, FLinearColor(0.002f, 0.004f, 0.01f, 0.f), FLinearColor(0.002f, 0.004f, 0.01f, .82f), true);
    Gradient(0, 80, 410, H - 150, FLinearColor(0.002f, 0.004f, 0.01f, .35f), FLinearColor(0.002f, 0.004f, 0.01f, 0.f), false);
    Gradient(W - 410, 80, 410, H - 150, FLinearColor(0.002f, 0.004f, 0.01f, 0.f), FLinearColor(0.002f, 0.004f, 0.01f, .35f), false);

    // ---- Top branding ----
    Rect(38, 24, 5, 38, Ice);
    Text(TEXT("UNREALTOUR"), 54, 22, 31, White, TEXT("BoldItalic"), false, false, 1.06f);
    Text(TEXT("MAIN MENU   /   SILVERSTONE 2024   /   UE 5.9"), 56, 62, 10, Mist, TEXT("Regular"), false, false, 1.02f);
    const bool bAIMode = FParse::Param(FCommandLine::Get(), TEXT("TourAI"));
    TextRight(TEXT("DRIVE MODE"), W - 46, 30, 9, Mist, TEXT("Regular"));
    // Draw a right-aligned chip using a measured box. FCanvasTextItem right alignment is not exposed here,
    // so anchor the chip to the right edge with a fixed width.
    const float ChipW = 132.f, ChipX = W - 46 - ChipW;
    Rect(ChipX, 44, ChipW, 24, FLinearColor(.02f, .05f, .08f, .72f));
    Border(ChipX, 44, ChipW, 24, FLinearColor(.19f, .79f, 1.f, .45f), 1.f);
    Text(bAIMode ? TEXT("AUTODRIVE") : TEXT("MANUAL DRIVE"), ChipX + ChipW * .5f, 56, 10, Ice, TEXT("Bold"), true, true);

    // ---- Panel frames ----
    const float PanelW = 356.f, PanelH = 742.f, PanelY = 94.f;
    const float LX = 34.f, RX = W - 34.f - PanelW;
    auto Panel = [&](float X, const TCHAR* Index, const TCHAR* Title, const TCHAR* Hint)
    {
        Rect(X, PanelY, PanelW, PanelH, PanelFill);
        Border(X, PanelY, PanelW, PanelH, Line, 1.f);
        Rect(X, PanelY, 3, PanelH, FLinearColor(.19f, .79f, 1.f, .75f));
        Text(Index, X + 16, PanelY + 12, 26, Ice, TEXT("BoldItalic"), false, false, 1.05f);
        Text(Title, X + 62, PanelY + 22, 13, White, TEXT("Bold"), false, false, 1.12f);
        TextRight(Hint, X + PanelW - 16, PanelY + 25, 9, Dim, TEXT("Regular"));
    };
    Panel(LX, TEXT("01"), TEXT("VEHICLE"), TEXT("GARAGE"));
    Panel(RX, TEXT("02"), TEXT("CIRCUIT"), TEXT("TRACK MAP"));
    const float InL = LX + 18, InW = PanelW - 36, MidL = InL + InW * .5f;
    const float InR = RX + 18, MidR = InR + InW * .5f;

    auto FocusMark = [&](float X, float Y, float Width, float Height, bool bFocused, bool bHovered)
    {
        if (bFocused) Rect(X, Y, Width, Height, FLinearColor(.19f, .79f, 1.f, .13f));
        if (bFocused) Rect(X, Y, 2, Height, Ice);
        if (bHovered) Border(X, Y, Width, Height, FLinearColor(.19f, .79f, 1.f, .55f), 1.f);
    };

    // ---- LEFT PANEL: vehicle, paint, live showroom, stats ----
    float Y = PanelY + 58;
    // Vehicle carousel row.
    {
        const bool bFocus = Focus == int32(TourMenu::EFocus::Vehicle);
        const bool bHovL = Hover(InL, Y, 30, 32), bHovR = Hover(InL + InW - 30, Y, 30, 32);
        FocusMark(InL, Y, InW, 32, bFocus, false);
        Rect(InL, Y, 30, 32, bHovL ? FLinearColor(.19f, .79f, 1.f, .22f) : TileFill);
        Rect(InL + InW - 30, Y, 30, 32, bHovR ? FLinearColor(.19f, .79f, 1.f, .22f) : TileFill);
        Text(TEXT("<"), InL + 15, Y + 16, 16, Ice, TEXT("Bold"), true, true);
        Text(TEXT(">"), InL + InW - 15, Y + 16, 16, Ice, TEXT("Bold"), true, true);
        Text(Vehicle.Name.ToUpper(), MidL, Y + 11, 15, White, TEXT("Bold"), true, true, 1.03f);
        Text(FString::Printf(TEXT("%d / %d"), Menu.Vehicle + 1, TourMenu::Vehicles().Num()), MidL, Y + 25, 8, Mist, TEXT("Regular"), true, true);
        Hit(InL, Y, 30, 32, HitVehiclePrev);
        Hit(InL + InW - 30, Y, 30, 32, HitVehicleNext);
    }
    Y += 38;
    // Live 3D showroom preview.
    const float PrevX = InL, PrevY = Y, PrevW = InW, PrevH = InW * (float(ATourMenuStage::PreviewHeight) / ATourMenuStage::PreviewWidth);
    {
        Rect(PrevX, PrevY, PrevW, PrevH, FLinearColor(.003f, .006f, .012f, .92f));
        UTextureRenderTarget2D* RT = Car->MenuStage ? Car->MenuStage->GetPreviewTexture() : nullptr;
        if (RT && RT->GetResource())
        {
            FCanvasTileItem Tile(FVector2D(PrevX * S, PrevY * S), RT->GetResource(), FVector2D(PrevW * S, PrevH * S), FLinearColor::White);
            Tile.BlendMode = SE_BLEND_Opaque;
            Canvas->DrawItem(Tile);
        }
        else
        {
            Text(TEXT("SHOWROOM RENDERING"), PrevX + PrevW * .5f, PrevY + PrevH * .5f, 11, Mist, TEXT("Bold"), true, true);
        }
        // Caption strips over the preview.
        Gradient(PrevX, PrevY + PrevH - 48, PrevW, 48, FLinearColor(0.f, 0.f, 0.f, 0.f), FLinearColor(.002f, .004f, .01f, .86f), true);
        Gradient(PrevX, PrevY, PrevW, 34, FLinearColor(.002f, .004f, .01f, .70f), FLinearColor(0.f, 0.f, 0.f, 0.f), true);
        Border(PrevX, PrevY, PrevW, PrevH, FLinearColor(1, 1, 1, .18f), 1.f);
        Rect(PrevX, PrevY, 14, 2, Ice);
        Rect(PrevX, PrevY, 2, 14, Ice);
        Rect(PrevX + PrevW - 14, PrevY + PrevH - 2, 14, 2, Ice);
        Rect(PrevX + PrevW - 2, PrevY + PrevH - 14, 2, 14, Ice);
        Text(TEXT("GARAGE PREVIEW   /   LIVE 3D"), PrevX + 10, PrevY + 9, 8, Ice, TEXT("Bold"));
        TextRight(TEXT("ROTATING 360"), PrevX + PrevW - 10, PrevY + 9, 8, Mist, TEXT("Regular"));
        Rect(PrevX + 10, PrevY + PrevH - 28, 12, 12, Paint.Color);
        Border(PrevX + 10, PrevY + PrevH - 28, 12, 12, FLinearColor(1, 1, 1, .55f), 1.f);
        Text(Paint.Name.ToUpper(), PrevX + 28, PrevY + PrevH - 22, 10, White, TEXT("Bold"), false, true);
    }
    Y = PrevY + PrevH + 12;
    // Paint swatches.
    {
        const bool bFocus = Focus == int32(TourMenu::EFocus::Paint);
        Text(TEXT("PAINT"), InL, Y, 9, Mist, TEXT("Bold"));
        TextRight(TEXT("A/D  CYCLE"), InL + InW, Y, 8, Dim, TEXT("Regular"));
        Y += 14;
        const int32 Count = Vehicle.Paints.Num();
        const float Gap = 6.f, Sw = (InW - Gap * (Count - 1)) / Count, Sh = 32.f;
        for (int32 I = 0; I < Count; ++I)
        {
            const float X = InL + I * (Sw + Gap);
            const bool bSelected = I == Menu.Paint;
            const bool bHov = Hover(X, Y, Sw, Sh);
            Rect(X, Y, Sw, Sh, bSelected ? FLinearColor(.06f, .11f, .16f, .92f) : TileFill);
            if (bSelected || (bFocus && bSelected)) Border(X, Y, Sw, Sh, Ice, 2.f);
            else if (bHov) Border(X, Y, Sw, Sh, FLinearColor(.19f, .79f, 1.f, .55f), 1.f);
            else Border(X, Y, Sw, Sh, Line, 1.f);
            Rect(X + 8, Y + 10, 12, 12, Vehicle.Paints[I].Color);
            Border(X + 8, Y + 10, 12, 12, FLinearColor(1, 1, 1, .5f), 1.f);
            Text(PaintShortName(Vehicle.Paints[I].Name), X + 26, Y + 16, 8, bSelected ? White : Mist, TEXT("Bold"), false, true);
            Hit(X, Y, Sw, Sh, HitPaint(I));
        }
        Y += Sh + 12;
    }
    // Divider and technical stats.
    Rect(InL, Y, InW, 1, Line);
    Y += 10;
    Text(TEXT("TECHNICAL DATA   /   PROJECT MODEL"), InL, Y, 9, Mist, TEXT("Bold"));
    Y += 16;
    {
        struct FStat { const TCHAR* Label; FString Value; };
        const FString Torque = FString::Printf(TEXT("%s N\u00B7m"), *GroupNumber(FMath::RoundToInt(Vehicle.TorqueNm)));
        const FString PeakRated = FString::Printf(TEXT("%s / %s kW"), *GroupNumber(FMath::RoundToInt(Vehicle.PeakPowerKw)), *GroupNumber(FMath::RoundToInt(Vehicle.RatedPowerKw)));
        const FString Motor = FString::Printf(TEXT("%s kW"), *GroupNumber(FMath::RoundToInt(Vehicle.MotorPowerKw)));
        const FString Mass = FString::Printf(TEXT("%s kg"), *GroupNumber(FMath::RoundToInt(Vehicle.MassKg)));
        const FString Zero = FString::Printf(TEXT("%.2f s"), Vehicle.ZeroTo100S);
        const FString Top = FString::Printf(TEXT("%.0f km/h"), Vehicle.TopSpeedKph);
        const FString Battery = FString::Printf(TEXT("%.0f kWh USABLE"), Vehicle.BatteryKwh);
        const FStat Stats[8] = {
            {TEXT("PEAK / RATED POWER"), PeakRated},
            {TEXT("MOTORS"), Motor},
            {TEXT("COMBINED TORQUE"), Torque},
            {TEXT("MASS  (CURB + DRIVER)"), Mass},
            {TEXT("0-100 KM/H"), Zero},
            {TEXT("TOP SPEED"), Top},
            {TEXT("DRIVETRAIN"), Vehicle.Drivetrain},
            {TEXT("BATTERY"), Battery},
        };
        const float Gap = 6.f, Tw = (InW - Gap) * .5f, Th = 44.f;
        for (int32 I = 0; I < 8; ++I)
        {
            const float X = InL + (I % 2) * (Tw + Gap);
            const float TY = Y + (I / 2) * (Th + Gap);
            Rect(X, TY, Tw, Th, TileFill);
            Rect(X, TY, Tw, 1, FLinearColor(1, 1, 1, .06f));
            Text(Stats[I].Label, X + 8, TY + 7, 7, Mist, TEXT("Bold"));
            Text(Stats[I].Value, X + 8, TY + 19, I == 6 ? 12.f : 15.f, White, TEXT("Bold"), false, false, 1.02f);
        }
        Y += 4.f * (Th + Gap) + 2;
    }
    Text(TEXT("SIM ESTIMATES: 120 Hz RUNWAY, 96% SOC, DRY ASPHALT. ACTIVE PHYSICS."), InL, Y, 7, Dim, TEXT("Regular"));
        Text(FString::Printf(TEXT("%s  /  1F + 2R  /  ACTIVE PHYSICS"), *Vehicle.Category.ToUpper()), InL, Y + 12, 7.5f, Mist, TEXT("Regular"));
        Text(TEXT("SELECTION SAVED   /   Saved/Config/MainMenu.ini"), InL, PanelY + PanelH - 18, 7.5f, Dim, TEXT("Regular"));

    // ---- RIGHT PANEL: track, info, corners, map controls ----
    Y = PanelY + 58;
    // Track carousel row.
    {
        const bool bFocus = Focus == int32(TourMenu::EFocus::Track);
        const bool bHovL = Hover(InR, Y, 30, 32), bHovR = Hover(InR + InW - 30, Y, 30, 32);
        FocusMark(InR, Y, InW, 32, bFocus, false);
        Rect(InR, Y, 30, 32, bHovL ? FLinearColor(.19f, .79f, 1.f, .22f) : TileFill);
        Rect(InR + InW - 30, Y, 30, 32, bHovR ? FLinearColor(.19f, .79f, 1.f, .22f) : TileFill);
        Text(TEXT("<"), InR + 15, Y + 16, 16, Ice, TEXT("Bold"), true, true);
        Text(TEXT(">"), InR + InW - 15, Y + 16, 16, Ice, TEXT("Bold"), true, true);
        Text(Track.Name.ToUpper(), MidR, Y + 11, 15, White, TEXT("Bold"), true, true, 1.03f);
        Text(FString::Printf(TEXT("%d / %d"), Menu.Track + 1, TourMenu::Tracks().Num()), MidR, Y + 25, 8, Mist, TEXT("Regular"), true, true);
        Hit(InR, Y, 30, 32, HitTrackPrev);
        Hit(InR + InW - 30, Y, 30, 32, HitTrackNext);
    }
    Y += 38;
    // Track numbers.
    {
        const float Gap = 6.f, Tw = (InW - Gap * 2.f) / 3.f, Th = 46.f;
        const FString Values[3] = {
            FString::Printf(TEXT("%.3f km"), Track.LengthM * 0.001),
            FString::Printf(TEXT("%d"), Track.CornerCount),
            FString::Printf(TEXT("%d"), Track.SectorCount),
        };
        const TCHAR* Labels[3] = {TEXT("LENGTH"), TEXT("CORNERS"), TEXT("SECTORS")};
        for (int32 I = 0; I < 3; ++I)
        {
            const float X = InR + I * (Tw + Gap);
            Rect(X, Y, Tw, Th, TileFill);
            Rect(X, Y, Tw, 2, SectorUi[I]);
            Text(Labels[I], X + 8, Y + 9, 7, Mist, TEXT("Bold"));
            Text(Values[I], X + 8, Y + 22, I == 0 ? 13.f : 16.f, White, TEXT("Bold"));
        }
        Y += Th + 10;
    }
    // Layout variation row.
    {
        const bool bFocus = Focus == int32(TourMenu::EFocus::Variation);
        const float RowH = 30.f;
        FocusMark(InR, Y, InW, RowH, bFocus, false);
        Rect(InR, Y, InW, RowH, TileFill);
        Text(TEXT("LAYOUT"), InR + 8, Y + RowH * .5f, 8, Mist, TEXT("Bold"), false, true);
        const bool bHovL = Hover(InR + 60, Y, 24, RowH), bHovR = Hover(InR + InW - 24, Y, 24, RowH);
        Text(TEXT("<"), InR + 68, Y + RowH * .5f, 13, Ice, TEXT("Bold"), true, true);
        Text(TEXT(">"), InR + InW - 12, Y + RowH * .5f, 13, Ice, TEXT("Bold"), true, true);
        Text(Variation.Name.ToUpper(), MidR + 6, Y + RowH * .5f, 11, White, TEXT("Bold"), true, true);
        Text(FString::Printf(TEXT("%d / %d"), Menu.Variation + 1, Track.Variations.Num()), InR + InW - 38, Y + RowH * .5f, 8, Dim, TEXT("Regular"), true, true);
        Hit(InR + 56, Y, 26, RowH, HitVariationPrev);
        Hit(InR + InW - 26, Y, 26, RowH, HitVariationNext);
        (void)bHovL; (void)bHovR;
        Y += RowH + 8;
    }
    // Description.
    for (const FString& L : WrapText(Track.Description, 52))
    {
        Text(L, InR, Y, 9, Mist, TEXT("Regular"));
        Y += 12.5f;
    }
    Text(Track.Region.ToUpper(), InR, Y + 1, 8, Dim, TEXT("Regular"));
    Y += 16;
    Rect(InR, Y, InW, 1, Line);
    Y += 9;
    // Corner complex list, numbered like the in-game brake cue.
    Text(TEXT("CORNERS   /   T01 - T18"), InR, Y, 9, Mist, TEXT("Bold"));
    Y += 15;
    {
        const float ColW = InW * .5f;
        const int32 Count = Track.BendLabels.Num();
        const int32 Rows = (Count + 1) / 2;
        for (int32 I = 0; I < Count; ++I)
        {
            const int32 Col = I / Rows;
            const int32 RowIdx = I % Rows;
            const float X = InR + Col * ColW;
            const float TY = Y + RowIdx * 15.5f;
            Text(FString::Printf(TEXT("T%02d"), I + 1), X, TY, 8, SectorUi[I / 6], TEXT("Bold"));
            Text(Track.BendLabels[I].ToUpper(), X + 26, TY, 8, White, TEXT("Regular"));
        }
        Y += Rows * 15.5f + 6;
    }
    Rect(InR, Y, InW, 1, Line);
    Y += 9;
    // 3D map legend.
    Text(TEXT("LIVE 3D TRACK MAP"), InR, Y, 9, Mist, TEXT("Bold"));
    Y += 15;
    {
        const TCHAR* SecNames[3] = {TEXT("S1"), TEXT("S2"), TEXT("S3")};
        for (int32 I = 0; I < 3; ++I)
        {
            const float X = InR + I * 42.f;
            Rect(X, Y + 1, 10, 10, SectorUi[I]);
            Text(SecNames[I], X + 15, Y + 6, 8, White, TEXT("Bold"), false, true);
        }
        Rect(InR + InW - 116, Y + 1, 10, 10, FLinearColor(1.f, .76f, .30f, 1.f));
        Text(TEXT("START + TURNS"), InR + InW - 76, Y + 6, 8, Mist, TEXT("Regular"), false, true);
        Y += 16;
        Text(FString::Printf(TEXT("%s  /  %s SAMPLES  /  1:100 MODEL"), *Variation.Name.ToUpper(), *GroupNumber(Track.SampleCount)), InR, Y, 7, Dim, TEXT("Regular"));
        Y += 14;
    }
    // Map view selector.
    {
        const bool bFocus = Focus == int32(TourMenu::EFocus::MapView);
        const float RowH = 32.f;
        FocusMark(InR, Y, InW, RowH, bFocus, false);
        Rect(InR, Y, InW, RowH, TileFill);
        Text(TEXT("MAP VIEW"), InR + 8, Y + RowH * .5f, 8, Mist, TEXT("Bold"), false, true);
        const bool bHovL = Hover(InR + 66, Y, 26, RowH), bHovR = Hover(InR + InW - 26, Y, 26, RowH);
        if (bHovL) Rect(InR + 66, Y, 26, RowH, FLinearColor(.19f, .79f, 1.f, .2f));
        if (bHovR) Rect(InR + InW - 26, Y, 26, RowH, FLinearColor(.19f, .79f, 1.f, .2f));
        Text(TEXT("<"), InR + 79, Y + RowH * .5f, 13, Ice, TEXT("Bold"), true, true);
        Text(TEXT(">"), InR + InW - 13, Y + RowH * .5f, 13, Ice, TEXT("Bold"), true, true);
        Text(TourMenu::MapViewLabel(Menu.MapView).ToUpper(), MidR + 6, Y + RowH * .5f, 11, White, TEXT("Bold"), true, true);
        Hit(InR + 62, Y, 30, RowH, HitMapViewPrev);
        Hit(InR + InW - 30, Y, 30, RowH, HitMapViewNext);
        Y += RowH + 5;
        Text(TourMenu::MapViewDescription(Menu.MapView).ToUpper(), InR, Y, 7, Dim, TEXT("Regular"));
        Y += 13;
    }
    // Status line (settings hook feedback).
    const bool bStatus = TourMenu::HasStatus(Menu);
    if (bStatus)
    {
        Rect(InR, Y, InW, 20, FLinearColor(.06f, .05f, .02f, .7f));
        Text(Menu.Status, InR + 8, Y + 10, 9, Amber, TEXT("Bold"), false, true);
    }
    else
    {
        Text(FString::Printf(TEXT("%s  /  2024 GP SURVEY  /  1:100 MODEL"), *Track.Region.ToUpper()), InR, Y, 7, Dim, TEXT("Regular"));
    }
    Y += 24;
    // Start button.
    {
        const bool bFocus = Focus == int32(TourMenu::EFocus::Start);
        const bool bHov = Hover(InR, Y, InW, 50);
        const float BtnY = Y, BtnH = 50.f;
        Rect(InR, BtnY, InW, BtnH, bFocus || bHov ? FLinearColor(.05f, .20f, .28f, .95f) : FLinearColor(.02f, .09f, .14f, .88f));
        Border(InR, BtnY, InW, BtnH, bFocus ? White : FLinearColor(.19f, .79f, 1.f, .7f), bFocus ? 2.f : 1.f);
        Rect(InR, BtnY, 5, BtnH, Ice);
        Text(TEXT("START DRIVE"), InR + 18, BtnY + 25, 19, White, TEXT("BoldItalic"), false, true, 1.04f);
        TextRight(bAIMode ? TEXT("ENTER / A   AUTODRIVE") : TEXT("ENTER / A   MANUAL"), InR + InW - 10, BtnY + 25, 8, Ice, TEXT("Bold"));
        Hit(InR, BtnY, InW, BtnH, HitStart);
        Y += BtnH + 9;
    }
    // Settings and Quit buttons.
    {
        const float Gap = 8.f, Bw = (InW - Gap) * .5f, Bh = 34.f;
        const bool bSetFocus = Focus == int32(TourMenu::EFocus::Settings);
        const bool bQuitFocus = Focus == int32(TourMenu::EFocus::Quit);
        const bool bSetHov = Hover(InR, Y, Bw, Bh), bQuitHov = Hover(InR + Bw + Gap, Y, Bw, Bh);
        Rect(InR, Y, Bw, Bh, bSetHov ? FLinearColor(.19f, .79f, 1.f, .18f) : TileFill);
        Border(InR, Y, Bw, Bh, bSetFocus ? Ice : Line, bSetFocus ? 2.f : 1.f);
        Text(TEXT("SETTINGS"), InR + Bw * .5f - 14, Y + Bh * .5f, 10, White, TEXT("Bold"), true, true);
        Text(TEXT("G"), InR + Bw - 16, Y + Bh * .5f, 8, Ice, TEXT("Bold"), true, true);
        Hit(InR, Y, Bw, Bh, HitSettings);
        const float QX = InR + Bw + Gap;
        Rect(QX, Y, Bw, Bh, bQuitHov ? FLinearColor(.8f, .06f, .03f, .35f) : TileFill);
        Border(QX, Y, Bw, Bh, bQuitFocus ? Amber : Line, bQuitFocus ? 2.f : 1.f);
        Text(TEXT("QUIT"), QX + Bw * .5f - 12, Y + Bh * .5f, 10, White, TEXT("Bold"), true, true);
        Text(TEXT("ESC"), QX + Bw - 18, Y + Bh * .5f, 8, Ice, TEXT("Bold"), true, true);
        Hit(QX, Y, Bw, Bh, HitQuit);
        Y += Bh + 8;
    }
    TextRight(TEXT("ARROWS CHANGE VALUE  /  ENTER ACTIVATES  /  CLICK"), InR + InW, PanelY + PanelH - 18, 7.5f, Dim, TEXT("Regular"));

    // ---- Bottom key hints ----
    const FString Hints = TEXT("ARROWS / D-PAD   NAVIGATE     < > / A D   CHANGE     ENTER / A   SELECT     TAB   PANEL     G   SETTINGS     M   MENU     ESC / B   QUIT");
    const float HintY = H - 34;
    Rect(W * .5f - 450, HintY - 10, 900, 30, FLinearColor(.004f, .008f, .016f, .62f));
    Border(W * .5f - 450, HintY - 10, 900, 30, FLinearColor(1, 1, 1, .10f), 1.f);
    Text(Hints, W * .5f, HintY + 5, 9.5f, Mist, TEXT("Bold"), true, true);
    Text(TEXT("UNREALTOUR  /  SILVERSTONE 2024 GP  /  18 CORNERS  /  5.891 KM"), 38, HintY - 6, 8, Dim, TEXT("Regular"));
    TextRight(FString::Printf(TEXT("LIVE 3D MAP  /  %s"), bAIMode ? TEXT("AUTODRIVE") : TEXT("MANUAL DRIVE")), W - 38, HintY - 6, 8, Dim, TEXT("Bold"));
}

bool ATourDisplay::HandleMenuHitBox(FName BoxName)
{
    ATourDriver* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Car->IsInMenu()) return false;
    if (Car->bMenuOverlay) return false;
    auto Select = [&](TourMenu::EFocus Focus, int32 Delta)
    {
        Car->MenuSetFocus(Focus);
        Car->MenuAdjust(Delta);
    };
    if (BoxName == HitStart)
    {
        Car->MenuSetFocus(TourMenu::EFocus::Start);
        Car->MenuActivate();
        return true;
    }
    if (BoxName == HitSettings)
    {
        Car->MenuSetFocus(TourMenu::EFocus::Settings);
        Car->MenuOpenSettings();
        return true;
    }
    if (BoxName == HitQuit)
    {
        Car->MenuSetFocus(TourMenu::EFocus::Quit);
        Car->MenuQuit();
        return true;
    }
    if (BoxName == HitVehiclePrev) { Select(TourMenu::EFocus::Vehicle, -1); return true; }
    if (BoxName == HitVehicleNext) { Select(TourMenu::EFocus::Vehicle, 1); return true; }
    if (BoxName == HitTrackPrev) { Select(TourMenu::EFocus::Track, -1); return true; }
    if (BoxName == HitTrackNext) { Select(TourMenu::EFocus::Track, 1); return true; }
    if (BoxName == HitVariationPrev) { Select(TourMenu::EFocus::Variation, -1); return true; }
    if (BoxName == HitVariationNext) { Select(TourMenu::EFocus::Variation, 1); return true; }
    if (BoxName == HitMapViewPrev) { Select(TourMenu::EFocus::MapView, -1); return true; }
    if (BoxName == HitMapViewNext) { Select(TourMenu::EFocus::MapView, 1); return true; }
    const FString Name = BoxName.ToString();
    if (Name.StartsWith(TEXT("MenuPaint")))
    {
        const int32 Index = FCString::Atoi(*Name.Mid(9));
        Car->MenuSetFocus(TourMenu::EFocus::Paint);
        Car->MenuSelectPaint(Index);
        return true;
    }
    return false;
}
