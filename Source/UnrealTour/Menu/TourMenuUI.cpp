#include "TourMenuUI.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"
#include "TourCircuitDiagram.h"
#include "../TourDisplay.h"
#include "../TourMode.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/TextureRenderTarget2D.h"
#include "../TourDisplayMenu.h"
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

    TFunction<bool(ATourDriver&)>& SettingsHookStorage()
    {
        static TFunction<bool(ATourDriver&)> Hook;
        return Hook;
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
        Owner.OpenSettings();
        return Owner.IsSettingsOpen();
    }
}

void ATourDisplay::DrawMainMenu()
{
    using namespace TourMenu;
    auto* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas || !Canvas->SizeX || !Canvas->SizeY || !GEngine) return;
    const FSurface U(*this, *Canvas);
    const auto& M = Car->Menu;
    const bool Home = Car->MenuPage == EPage::Home, Garage = Car->MenuPage == EPage::Vehicle;
    const bool Snap = GIsAutomationTesting || FParse::Param(FCommandLine::Get(), TEXT("TourMenuCapture"));
    const bool AI = FParse::Param(FCommandLine::Get(), TEXT("TourAI"));
    const float Fade = Snap ? 0.f : FMath::Clamp(float(1. - (M.Clock - Car->MenuPreviewAt) / .2), 0.f, 1.f);
    float MX = 0, MY = 0;
    const bool Pointer = !Snap && PlayerOwner && PlayerOwner->GetMousePosition(MX, MY);
    MX = (MX - U.Left) / U.S;
    MY = (MY - U.Top) / U.S;

    auto Hit = [&](float X, float Y, float W, float H, FName Name)
    {
        AddHitBox({U.Left + X*U.S, U.Top + Y*U.S}, {W*U.S, H*U.S}, Name, true);
        return Pointer && MX >= X && MX < X+W && MY >= Y && MY < Y+H;
    };
    auto Label = [&](const FString& Str, float X, float Y, float Size, Color C, bool Center = false)
    {
        U.Text(Str, X, Y, Size, C, BoldFace, Center, 0, true);
    };
    // Editorial KPI readout: tracked micro-label over large crisp numeral + delicate unit.
    auto Metric = [&](float X, float Y, const FString& Title, const FString& Number, const FString& Unit)
    {
        U.Micro(Title, X, Y, Muted, false, 9.5f);
        U.Text(Number, X, Y + 32, 26.f, Paper, DisplayFace, false, 0, true);
        if (!Unit.IsEmpty())
        {
            const float NumW = FLabel({0,0}, FStringView(Number), U.Font(26.f, DisplayFace), Paper).Width() / U.S;
            U.Text(Unit, X + NumW + 7.f, Y + 37, 11.5f, Soft, BoldFace, false, 80, true);
        }
    };
    auto Arrow = [&](float X, float Y, int Sign, Color C)
    {
        U.Line(X + Sign*3.5f, Y, X - Sign*2.5f, Y - 5.5f, C, 1.8f);
        U.Line(X + Sign*3.5f, Y, X - Sign*2.5f, Y + 5.5f, C, 1.8f);
    };
    auto Preview = [&](float X, float Y, float W, float H, bool bHero)
    {
        const auto* Stage = Car->MenuStage.Get();
        auto* RT = Stage ? Stage->GetPreviewTexture() : nullptr;
        if (!RT || !RT->GetResource())
        {
            U.Pane(X, Y, W, H, 0.86f);
            U.Micro(TEXT("PREPARING VEHICLE"), X + W*.5f, Y + H*.5f, Soft, true, 11.f);
            return;
        }
        const float TargetAspect = W / FMath::Max(1.f, H);
        const float SourceAspect = float(RT->SizeX) / FMath::Max(1.f, float(RT->SizeY));
        float U0 = 0.f, V0 = 0.f;
        if (TargetAspect > SourceAspect) V0 = .5f * (1.f - SourceAspect / TargetAspect);
        else U0 = .5f * (1.f - TargetAspect / SourceAspect);
        FCanvasTileItem Tile({U.Left + X*U.S, U.Top + Y*U.S}, RT->GetResource(), {W*U.S, H*U.S},
                             {U0, V0}, {1.f - U0, 1.f - V0}, FLinearColor::White);
        Tile.BlendMode = SE_BLEND_Opaque;
        Canvas->DrawItem(Tile);
        // Silky GPU-interpolated studio edge vignettes (zero banding, integrates seamlessly into UI)
        const float EdgeH = bHero ? 56.f : 34.f;
        U.GradV(X, Y, W, EdgeH, Srgb(6, 8, 14, 0.68f), Srgb(6, 8, 14, 0.0f));
        U.GradV(X, Y + H - EdgeH*1.25f, W, EdgeH*1.25f, Srgb(6, 8, 14, 0.0f), Srgb(6, 8, 14, 0.86f));
        U.GradH(X, Y, 28.f, H, Srgb(6, 8, 14, 0.48f), Srgb(6, 8, 14, 0.0f));
        U.GradH(X + W - 28.f, Y, 28.f, H, Srgb(6, 8, 14, 0.0f), Srgb(6, 8, 14, 0.48f));
        // Precision optical viewfinder ticks instead of clunky box borders
        U.Bracket(X + 1, Y + 1, W - 2, H - 2, bHero ? 18.f : 12.f, EdgeBright, 1.5f);
        if (Fade > 0) U.Box(X, Y, W, H, Srgb(6, 8, 14, .65f * Fade));
    };
    auto Rail = [&](float X, float Y, float H, Color Col)
    {
        MenuMarker = Snap || MenuMarker < 0 ? Y : FMath::FInterpTo(MenuMarker, Y, GetWorld()->GetDeltaSeconds(), 22.f);
        U.Box(X, MenuMarker - H*.5f, 3.f, H, Col);
    };

    // Atmospheric feathered scrims: let the 3D scene breathe while guaranteeing crisp contrast
    // over both dark studio shots and bright sunlit glass-atrium scenes.
    if (Garage)
    {
        U.ScrimV(0.0f, 0.52f, Srgb(8, 11, 17, 1.0f), Srgb(15, 20, 30, 1.0f));
        U.ScrimV(0.52f, 1.0f, Srgb(15, 20, 30, 1.0f), Srgb(6, 8, 13, 1.0f));
    }
    else
    {
        // Feathered left scrim behind navigation
        U.ScrimH(0.0f, 0.34f, Srgb(5, 7, 12, 0.86f), Srgb(5, 7, 12, 0.0f));
        // Feathered right scrim on Home behind editorial vehicle/circuit showcase
        if (Home) U.ScrimH(0.66f, 1.0f, Srgb(5, 7, 12, 0.0f), Srgb(5, 7, 12, 0.86f));
    }
    // Top masthead gradient veil (deeper on sunlit Circuit Select for crisp title legibility)
    const bool bCircuit = !Home && !Garage;
    U.ScrimV(0.0f, bCircuit ? 0.25f : 0.22f, Srgb(5, 7, 12, bCircuit ? 0.90f : 0.82f), Srgb(5, 7, 12, 0.0f));

    // Editorial Masthead
    U.Brand();
    U.Text(Home ? TEXT("MAIN MENU") : Garage ? TEXT("SHOWROOM") : TEXT("CIRCUIT"),
           60, 102, TitleSize, Paper, DisplayFace, false, 30, true);
    U.Box(60, 134, 42, 3.f, Accent);
    U.GradH(108, 135, 180, 1, EdgeBright, Srgb(255, 255, 255, 0.0f));

    U.Badge(1332, 74, 208, 36, AI ? TEXT("AUTO DRIVE") : TEXT("MANUAL DRIVE"), AI ? Cyan : Accent, Paper);
    if (GetVehicle(M).Paints.IsEmpty() || GetTrack(M).Variations.IsEmpty())
    {
        Label(TEXT("No vehicle or circuit available"), 800, 450, SectionSize, Warning, true);
        U.Footer();
        U.Hint(1284, 98, TEXT("ESC  /  B"), TEXT("Quit"));
        Hit(1272, 830, 235, 58, HitQuit);
        return;
    }

    const auto& Vehicle = GetVehicle(M);
    const auto& Track = GetTrack(M);
    const auto& Paint = GetPaint(M);
    const auto& Layout = GetVariation(M);
    const FString DistanceNum = FString::Printf(TEXT("%.3f"), Track.LengthM / 1000.);
    const FString TopNum = FString::Printf(TEXT("%.0f"), Vehicle.TopSpeedKph);
    const FString PowerNum = FString::Printf(TEXT("%.0f"), Vehicle.PeakPowerKw);
    const FString SprintNum = FString::Printf(TEXT("%.2f"), Vehicle.ZeroTo100S);

    if (Home)
    {
        // Left Navigation Column: clean translucent editorial veil (zero bulky rounded card border)
        U.Pane(60, 162, 392, 628, 0.72f);

        auto Selector = [&](EFocus Focus, float Y, const TCHAR* Title, const FString& Value,
                            FName Prev, FName Next, FName Center)
        {
            const bool Active = M.Focus == int32(Focus);
            const bool LeftOver = Hit(76, Y, 45, 66, Prev);
            const bool CenterOver = Hit(121, Y, 270, 66, Center);
            const bool RightOver = Hit(391, Y, 45, 66, Next);
            const bool Over = LeftOver || CenterOver || RightOver;
            U.Row(76, Y, 360, 66, -1.f, Active, Over, false);
            if (Active) Rail(76, Y + 33, 58, AccentBright);
            U.Micro(Title, 256, Y + 18, Active ? AccentBright : Muted, true, 9.5f);
            U.Text(Value, 256, Y + 44, 16.5f, Paper, Active ? BoldFace : RegularFace, true, 15, true);
            Arrow(99, Y + 33, -1, Active || LeftOver ? AccentBright : Muted);
            Arrow(413, Y + 33, 1, Active || RightOver ? AccentBright : Muted);
        };

        Selector(EFocus::Vehicle, 178, TEXT("VEHICLE"), Vehicle.Name, HitVehiclePrev, HitVehicleNext, TEXT("OpenVehicle"));

        // Automotive Paint Swatch Strip (exact hitboxes preserved for MenuPaint0..N)
        const bool PaintFocus = M.Focus == int32(EFocus::Paint);
        if (PaintFocus)
        {
            U.GradH(76, 253, 360, 49, Srgb(232, 54, 28, 0.14f), Srgb(255, 255, 255, 0.02f));
            Rail(76, 277, 41, AccentBright);
        }
        U.Micro(TEXT("FINISH"), 88, 277, PaintFocus ? AccentBright : Muted, false, 9.5f);
        const int32 PaintCount = FMath::Max(1, Vehicle.Paints.Num());
        const float Swatch = 258.f / PaintCount;
        const float ChipD = FMath::Clamp(Swatch - 16.f, 20.f, 28.f);
        for (int I = 0; I < Vehicle.Paints.Num(); ++I)
        {
            const float X = 178 + Swatch * I;
            const bool Over = Hit(X, 253, Swatch, 49, HitPaint(I));
            const bool Picked = I == M.Paint;
            const float CX = X + (Swatch - 4.f) * .5f;
            const float CY = 276.f;
            U.PaintChip(CX, CY, ChipD, Vehicle.Paints[I].Color, Picked, Over);
            if (Picked) U.Box(CX - 7.f, 297.f, 14.f, 2.f, AccentBright);
        }
        U.Box(80, 305, 352, 1, RuleSubtle);

        Selector(EFocus::Track, 312, TEXT("CIRCUIT"), Track.Name, HitTrackPrev, HitTrackNext, TEXT("OpenTrack"));
        Selector(EFocus::Variation, 386, TEXT("LAYOUT"), Layout.Name, HitVariationPrev, HitVariationNext, TEXT("CycleLayout"));
        Selector(EFocus::MapView, 460, TEXT("MAP VIEW"), MapViewLabel(M.MapView), HitMapViewPrev, HitMapViewNext, TEXT("CycleView"));

        U.Box(76, 544, 360, 1, Rule);

        auto Action = [&](EFocus Focus, float Y, FName Name, const TCHAR* Title)
        {
            const bool Active = M.Focus == int32(Focus), Primary = Focus == EFocus::Start;
            const bool Over = Hit(76, Y, 360, 62, Name);
            U.Row(76, Y, 360, 62, -1.f, Active, Over, Primary);
            if (Active) Rail(76, Y + 31, Primary ? 62 : 54, Primary ? Paper : AccentBright);
            U.Text(Title, 100, Y + 31, Primary ? 20.f : 15.5f, Paper, Primary ? DisplayFace : BoldFace,
                   false, Primary ? 95 : 25, true);
            if (Primary)
            {
                for (int J = 0; J < 3; ++J)
                {
                    const Color Chev = Active ? Srgb(255, 255, 255, 0.55f + 0.22f*J) : Srgb(255, 94, 62, 0.45f + 0.25f*J);
                    Arrow(382 + J * 10, Y + 31, 1, Chev);
                }
            }
            else
            {
                U.Box(374, Y + 19, 44, 24, Srgb(10, 14, 22, 0.85f));
                U.Box(374, Y + 19, 44, 1, Active ? AccentBright : Edge);
                U.Text(Focus == EFocus::Settings ? TEXT("F1") : TEXT("ESC"),
                       396, Y + 31, 10.5f, Active ? AccentBright : Soft, BoldFace, true, 90);
            }
        };
        Action(EFocus::Start, 565, HitStart, TEXT("START DRIVE"));
        Action(EFocus::Settings, 639, HitSettings, TEXT("Settings"));
        Action(EFocus::Quit, 713, HitQuit, TEXT("Quit"));

        // Right Editorial Showcase Column: single cohesive architectural glass column (no double-boxed cards!)
        const bool OverGarage = Hit(1148, 162, 392, 366, TEXT("GarageCard"));
        const bool OverTrack = Hit(1148, 544, 392, 246, TEXT("TrackCard"));
        U.Pane(1148, 162, 392, 628, 0.72f);

        // Borderless edge-feathered 3D vehicle preview
        Preview(1156, 170, 376, 228, false);
        U.Micro(Vehicle.bCombustion ? TEXT("GT3 CLASS") : TEXT("HYPER EV"), 1172, 420, AccentBright, false, 9.5f);
        U.Text(Vehicle.Name, 1172, 450, 21.f, Paper, DisplayFace, false, 0, true);
        U.PaintChip(1181, 486, 14.f, Paint.Color, false, false);
        U.Text(Paint.Name, 1202, 486, 13.5f, Soft, RegularFace, false, 20, true);
        if (OverGarage) U.Box(1148, 526, 392, 2, AccentBright);

        // Clean hairline split between Vehicle and Circuit summaries
        U.Box(1172, 534, 344, 1, Rule);
        U.Micro(TEXT("SELECTED CIRCUIT"), 1172, 564, AccentBright, false, 9.5f);
        U.Text(Track.Name, 1172, 598, 23.f, Paper, DisplayFace, false, 0, true);
        U.Text(Layout.Name, 1172, 630, 14.f, Soft, LightFace, false, 20, true);
        U.Box(1172, 662, 344, 1, RuleSubtle);
        Metric(1172, 692, TEXT("DISTANCE"), DistanceNum, TEXT("KM"));
        U.Box(1364, 690, 1, 56, RuleSubtle);
        Metric(1386, 692, TEXT("TURNS"), FString::FromInt(Track.CornerCount), TEXT(""));
        if (OverTrack) U.Box(1148, 788, 392, 2, AccentBright);
    }
    else
    {
        // Showroom / Track Guide Left Atelier Column
        U.Pane(60, 162, 430, 628, 0.78f);
        const bool Detail = Car->bMenuDetails;
        U.Micro(Garage ? TEXT("SHOWROOM ATELIER") : TEXT("TRACK GUIDE"), 84, 194, AccentBright, false, 9.5f);
        U.Text(Garage ? Vehicle.Name : Track.Name, 84, 232, 24.f, Paper, DisplayFace, false, 0, true);
        U.Box(84, 266, 382, 1, Rule);

        if (!Detail)
        {
            U.Micro(Garage ? TEXT("BODY FINISH") : TEXT("CAMERA PRESET"), 84, 304, Muted, false, 9.5f);
            const int Count = Garage ? Vehicle.Paints.Num() : MapViewNames().Num();
            const int Current = Garage ? M.Paint : int(M.MapView);
            const int Saved = Garage ? Car->MenuBeforeEdit.Paint : int(Car->MenuBeforeEdit.MapView);
            const float Step = FMath::Min(67.f, 288.f / FMath::Max(1, Count));
            const bool bCompact = Step < 48.f;
            for (int I = 0; I < Count; ++I)
            {
                const float Y = 340 + I * Step;
                const float RowH = Step - 2.f;
                const float Mid = Y + RowH * .5f;
                const bool Active = Current == I;
                const FName Name = Garage ? HitPaint(I) : FName(*FString::Printf(TEXT("View%d"), I));
                const bool Over = Hit(78, Y, 394, Step - 4, Name);
                U.Row(78, Y, 394, RowH, -1.f, Active, Over, false);
                if (Active) Rail(78, Mid, RowH - 6.f, AccentBright);
                U.Text(FString::Printf(TEXT("%02d"), I + 1), 98, Mid, bCompact ? 11.5f : 12.5f,
                       Active ? AccentBright : Muted, DisplayFace, false, 40);
                if (Garage)
                {
                    const float SwatchD = bCompact ? 17.f : 23.f;
                    U.PaintChip(146, Mid, SwatchD, Vehicle.Paints[I].Color, Active, Over);
                }
                U.Text(Garage ? Vehicle.Paints[I].Name : MapViewNames()[I],
                       Garage ? 178 : 138, Mid, bCompact ? 14.f : 15.5f,
                       Active ? Paper : Soft, Active ? BoldFace : RegularFace, false, 10, true);
                if (Garage && !Active && Saved == I && M.Vehicle == Car->MenuBeforeEdit.Vehicle)
                    U.Micro(TEXT("SAVED"), 432, Mid, Muted, true, 9.f);
                if (Garage ? Active : Saved == I)
                {
                    const Color CheckCol = Active ? AccentBright : Mint;
                    U.Line(430, Mid, 436, Mid + 6, CheckCol, 2.2f);
                    U.Line(436, Mid + 6, 448, Mid - 7, CheckCol, 2.2f);
                }
            }
            if (!Garage)
            {
                U.Paragraph(MapViewDescription(M.MapView), 86, 562, 378, 13.5f, Soft, 1);
                U.Micro(TEXT("TRACK WIDTH"), 86, 600, Muted, false, 9.f);
                U.Text(FString::Printf(TEXT("%.1f - %.1f m"), Track.MinWidthM, Track.MaxWidthM),
                       206, 600, 13.5f, Paper, BoldFace, false, 20);
            }
        }
        else if (Garage)
        {
            if (Vehicle.bCombustion)
            {
                const FString Values[] = {
                    Vehicle.Drivetrain,
                    FString::Printf(TEXT("%.1f kW"), Vehicle.PeakPowerKw),
                    FString::Printf(TEXT("%.0f Nm"), Vehicle.TorqueNm),
                    FString::Printf(TEXT("%.0f kg"), Vehicle.MassKg),
                    FString::Printf(TEXT("%.2f x %.2f x %.2f m"), Vehicle.LengthM, Vehicle.WidthM, Vehicle.HeightM),
                    FString::Printf(TEXT("%.2f m"), Vehicle.WheelbaseM),
                    Paint.Name
                };
                const TCHAR* Names[] = {
                    TEXT("DRIVETRAIN"), TEXT("PEAK POWER"), TEXT("PEAK TORQUE"),
                    TEXT("MASS"), TEXT("DIMENSIONS"), TEXT("WHEELBASE"), TEXT("FINISH")
                };
                for (int I = 0; I < UE_ARRAY_COUNT(Names); ++I)
                {
                    const float RowY = 304 + I * 44;
                    if (I % 2 == 0) U.Box(78, RowY - 21, 394, 42, Srgb(255, 255, 255, 0.022f));
                    U.Box(84, RowY + 21, 382, 1, RuleSubtle);
                    U.Micro(Names[I], 86, RowY, Muted, false, 9.5f);
                    U.TextRight(Values[I], 464, RowY, 13.5f, Paper, BoldFace, 10);
                }
            }
            else
            {
                const FString Values[] = {
                    Vehicle.Drivetrain,
                    FString::Printf(TEXT("%.0f kW"), Vehicle.RatedPowerKw),
                    FString::Printf(TEXT("%.0f kW"), Vehicle.MotorPowerKw),
                    FString::Printf(TEXT("%.0f Nm"), Vehicle.TorqueNm),
                    FString::Printf(TEXT("%.0f kg"), Vehicle.MassKg),
                    FString::Printf(TEXT("%.0f kWh"), Vehicle.BatteryKwh),
                    FString::Printf(TEXT("%.0f%%"), Vehicle.InitialSoc * 100)
                };
                const TCHAR* Names[] = {
                    TEXT("DRIVETRAIN"), TEXT("RATED POWER"), TEXT("MOTOR POWER"), TEXT("TORQUE"),
                    TEXT("MASS W/ DRIVER"), TEXT("BATTERY"), TEXT("START CHARGE")
                };
                for (int I = 0; I < UE_ARRAY_COUNT(Names); ++I)
                {
                    const float RowY = 304 + I * 44;
                    if (I % 2 == 0) U.Box(78, RowY - 21, 394, 42, Srgb(255, 255, 255, 0.022f));
                    U.Box(84, RowY + 21, 382, 1, RuleSubtle);
                    U.Micro(Names[I], 86, RowY, Muted, false, 9.5f);
                    U.TextRight(Values[I], 464, RowY, 13.5f, Paper, BoldFace, 10);
                }
            }
        }
        else
        {
            for (int I = 0; I < Track.BendLabels.Num() && I < 18; ++I)
            {
                const float X = 86 + (I / 9) * 194, Y = 306 + (I % 9) * 35;
                U.Text(FString::Printf(TEXT("%02d"), I + 1), X, Y, 11.5f, AccentBright, DisplayFace, false, 30);
                U.Text(Track.BendLabels[I], X + 30, Y, 13.5f, Paper, RegularFace, false, 0, true);
            }
        }

        // Bottom Actions in Left Column (exact hitboxes preserved)
        const bool OverDetails = Hit(78, 630, 394, 62, TEXT("Details"));
        U.Row(78, 630, 394, 62, 0, false, OverDetails, false);
        U.Box(78, 630, 394, 1, Rule);
        U.Text(Detail ? TEXT("Show options") : Garage ? TEXT("Technical data") : TEXT("Corner guide"),
               98, 661, 15.f, Paper, BoldFace, false, 20, true);
        U.Box(408, 649, 46, 24, Srgb(10, 14, 22, 0.85f));
        U.Box(408, 649, 46, 1, Edge);
        U.Text(TEXT("TAB"), 431, 661, 10.5f, Soft, BoldFace, true, 90);

        const bool OverConfirm = Hit(78, 706, 394, 65, TEXT("Confirm"));
        U.Row(78, 706, 394, 65, 0, true, OverConfirm, true);
        U.Text(Garage ? TEXT("CONFIRM VEHICLE") : TEXT("CONFIRM CIRCUIT"),
               275, 738, 16.5f, Paper, DisplayFace, true, 110, true);

        // Right Stage: Open borderless hero preview (Showroom) + Sleek floating telemetry bar
        if (Garage)
        {
            Preview(508, 164, 1032, 468, true);
        }
        else
        {
            DrawCircuitDiagram(U, M, Car->MenuStage.Get());
        }
        U.Pane(508, 648, 1032, 142, 0.78f);
        U.Box(508, 648, 3.5f, 142, Accent);
        U.Micro(Garage ? TEXT("SELECTED FINISH") : TEXT("SELECTED CIRCUIT"), 536, 676, AccentBright, false, 9.5f);
        if (Garage)
        {
            U.PaintChip(546, 712, 16.f, Paint.Color, false, false);
            U.Text(Paint.Name, 566, 712, 24.f, Paper, DisplayFace, false, 0, true);
            U.Text(TEXT("Simulation estimates"), 536, 752, 13.f, Muted, LightFace, false, 30);
        }
        else
        {
            U.Text(Layout.Name, 536, 710, 24.f, Paper, DisplayFace, false, 0, true);
            if (!Track.Direction.IsEmpty())
                U.Micro(Track.Direction.ToUpper(), 536, 742, Cyan, false, 9.5f);
            U.Text(Track.Region, 536, 766, 13.f, Soft, LightFace, false, 20);
        }

        U.Box(892, 674, 1, 90, Rule);
        Metric(924, 694, Garage ? TEXT("PEAK POWER") : TEXT("DISTANCE"),
               Garage ? PowerNum : DistanceNum, Garage ? TEXT("KW") : TEXT("KM"));
        U.Box(1108, 692, 1, 56, RuleSubtle);
        Metric(1132, 694, Garage ? TEXT("0-100 KM/H") : TEXT("TURNS"),
               Garage ? SprintNum : FString::FromInt(Track.CornerCount), Garage ? TEXT("S") : TEXT(""));
        U.Box(1312, 692, 1, 56, RuleSubtle);
        Metric(1336, 694, Garage ? TEXT("TOP SPEED") : TEXT("SECTORS"),
               Garage ? TopNum : FString::FromInt(Track.SectorCount), Garage ? TEXT("KM/H") : TEXT(""));
    }

    if (HasStatus(M)) U.Paragraph(M.Status, 520, 100, 760, BodySize, AccentBright, 2);

    U.Footer();
    U.Hint(60, Home ? 92 : 114, Home ? TEXT("TAB") : TEXT("TAB  /  X"), Home ? TEXT("Switch panel") : TEXT("Details"));
    U.Hint(378, 132, TEXT("W S  /  D-PAD"), TEXT("Select"));
    U.Hint(671, Home ? 132 : 92, Home ? TEXT("A D  /  D-PAD") : TEXT("G  /  F1"), Home ? TEXT("Adjust") : TEXT("Settings"));
    U.Hint(987, 108, TEXT("ENTER  /  A"), Home ? TEXT("Activate") : TEXT("Confirm"));
    if (!Home && Hit(1272, 830, 235, 58, TEXT("PageBack"))) U.Box(1272, 836, 235, 48, Hover);
    U.Hint(1284, 94, TEXT("ESC  /  B"), Home ? TEXT("Quit") : TEXT("Back"));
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
    using namespace TourMenu;
    if (BoxName == TEXT("OpenVehicle") || BoxName == TEXT("GarageCard"))
    {
        Car->MenuSetFocus(EFocus::Vehicle);
        Car->OpenMenuPage(EPage::Vehicle);
        return true;
    }
    if (BoxName == TEXT("OpenTrack") || BoxName == TEXT("TrackCard"))
    {
        Car->MenuSetFocus(EFocus::Track);
        Car->OpenMenuPage(EPage::Track);
        return true;
    }
    if (BoxName == TEXT("CycleLayout")) { Select(EFocus::Variation, 1); return true; }
    if (BoxName == TEXT("CycleView")) { Select(EFocus::MapView, 1); return true; }
    if (BoxName == TEXT("Details")) { Car->bMenuDetails = !Car->bMenuDetails; return true; }
    if (BoxName == TEXT("Confirm")) { Car->FinishMenuPage(true); return true; }
    if (BoxName == TEXT("PageBack")) { Car->FinishMenuPage(false); return true; }
    if (BoxName.ToString().StartsWith(TEXT("View")))
    {
        Car->MenuSetMapView(EMapView(FCString::Atoi(*BoxName.ToString().Mid(4))));
        return true;
    }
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
