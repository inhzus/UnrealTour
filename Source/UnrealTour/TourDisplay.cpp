#include "TourDisplay.h"
#include "TourDisplayMenu.h"
#include "TourMode.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "GameFramework/HUDHitBox.h"
#include "GameFramework/PlayerController.h"

void FTourTelemetry::FTire::Update(double Dt, double LoadRatio, double GripUsed, double SlipRadians)
{
    Load+=(FMath::Clamp(LoadRatio,0.,2.)-Load)*(1.-FMath::Exp(-Dt*14.));
    const double Scrub=GripUsed*.72+FMath::Abs(SlipRadians)*4.;
    const double Target=FMath::Clamp(Scrub*LoadRatio,0.,1.);
    Heat+=(Target-Heat)*(1.-FMath::Exp(-Dt*(Target>Heat ? 1.6 : .33)));
}

void FTourTelemetry::UpdateGear(double SignedKph, float Throttle)
{
    // Nominal road speeds at the limiter. Downshift hysteresis prevents
    // flicker if the car holds a speed very close to a change point.
    // Shared presentation tach for the dash and audio. The EV uses no ratios.
    constexpr double Limit[]={61.,101.,143.,184.,226.,275.,365.};
    constexpr int32 TopGear=UE_ARRAY_COUNT(Limit);
    const double Kph=FMath::Abs(SignedKph);
    if (Kph<.8 && Throttle<.04f) Gear=0;
    else if (SignedKph<-.8) Gear=-1;
    else
    {
        Gear=FMath::Max(1,Gear);
        while (Gear<TopGear && Kph>=Limit[Gear-1]) ++Gear;
        while (Gear>1 && Kph<(Gear==TopGear ? 245. : Limit[Gear-2]*.89)) --Gear;
    }
    const double Ratio=Gear>0 ? Kph/Limit[Gear-1] : Gear<0 ? Kph/58. : 0.;
    Rpm=FMath::Clamp(Ratio*Redline,950.+1400.*Throttle,Redline);
}

void FTourTelemetry::ResetRun()
{
    Recorded=0;
    PreviousTime=PreviousBin=0.;
    Sector=1;
    Delta.Reset();
    Gear=0;
    Rpm=950.;
    LongitudinalG=LateralG=0.;
    for (auto& Tire : Tires) Tire=FTire();
}

void FTourTelemetry::UpdateSplit(const TourDrive::FLap& Lap, double Length)
{
    auto Sample=[&](double Bin, double Elapsed)
    {
        while (Recorded+1<=Bin && Recorded<Bins)
        {
            ++Recorded;
            Current[Recorded]=FMath::Lerp(PreviousTime,Elapsed,(Recorded-PreviousBin)/(Bin-PreviousBin));
        }
        PreviousBin=Bin;
        PreviousTime=Elapsed;
    };
    Delta.Reset();
    if (Completed!=Lap.Count)
    {
        if (Lap.Last==Lap.Best)
        {
            Sample(Bins,Lap.Last);
            Current[Bins]=Lap.Last;
            FMemory::Memcpy(Reference,Current,sizeof(Current));
        }
        Completed=Lap.Count;
        Recorded=0;
        PreviousTime=PreviousBin=0.;
    }
    if (!Lap.bValid || Lap.Elapsed<PreviousTime)
    {
        Recorded=0;
        PreviousTime=PreviousBin=0.;
        if (!Lap.bValid) return;
    }
    const double Bin=FMath::Clamp(Lap.Progress/Length*Bins,0.,double(Bins));
    Sample(Bin,Lap.Elapsed);
    const int32 Index=FMath::Min(int32(Bin),Bins-1);
    Sector=Index<SplitOne ? 1 : Index<SplitTwo ? 2 : 3;
    const int32 Start=Sector==1 ? 0 : Sector==2 ? SplitOne : SplitTwo;
    if (Reference[Bins]>0.)
    {
        const double Target=FMath::Lerp(Reference[Index],Reference[Index+1],Bin-Index);
        Delta=(Lap.Elapsed-Current[Start])-(Target-Reference[Start]);
    }
}

namespace
{
    const FName ExitButton(TEXT("ExitAutoDrive"));

    // Calibrated sRGB-to-Linear HUD palette (crisp over both dark shadows and bright sunlit tarmac/sky).
    inline FLinearColor HudSrgb(uint8 R, uint8 G, uint8 B, float A = 1.f)
    {
        return TourMenu::Srgb(R, G, B, A);
    }

    const FLinearColor White      = HudSrgb(246, 248, 252, 1.00f);
    const FLinearColor Mist       = HudSrgb(168, 179, 196, 1.00f);
    const FLinearColor HudDim     = HudSrgb(112, 124, 142, 1.00f);
    const FLinearColor HudShadow  = HudSrgb(  0,   0,   0, 0.78f);
    const FLinearColor HudLine    = HudSrgb(220, 232, 250, 0.14f);
    const FLinearColor HudSpec    = HudSrgb(240, 246, 255, 0.28f);
    const FLinearColor HudObsidian= HudSrgb(  7,   9,  14, 0.86f);
    const FLinearColor HudWing    = HudSrgb(  7,   9,  14, 0.56f);
    const FLinearColor HudWell    = HudSrgb(  4,   6,  10, 0.90f);
    const FLinearColor Mint       = HudSrgb( 34, 218, 138, 1.00f);
    const FLinearColor HudRed     = HudSrgb(236,  34,  44, 1.00f);
    const FLinearColor HudVermilion = HudSrgb(232,  54,  28, 1.00f);
    const FLinearColor Amber      = HudSrgb(245, 168,  38, 1.00f);
    const FLinearColor Ice        = HudSrgb( 48, 200, 255, 1.00f);

    FString ClockText(double Seconds)
    {
        const int32 Ms=FMath::RoundToInt32(Seconds*1000.);
        return FString::Printf(TEXT("%d:%02d.%03d"),Ms/60000,(Ms/1000)%60,Ms%1000);
    }

    // Batch smooth gradients, feathered HUD backings, and anti-aliased route geometry on one triangle mesh.
    struct FOverlay
    {
        FCanvasTileItem Tile{FVector2D::ZeroVector,FVector2D(1,1),White};
        FCanvasTriangleItem Mesh{FVector2D::ZeroVector,FVector2D::ZeroVector,FVector2D::ZeroVector,Tile.Texture};

        FOverlay()
        {
            Mesh.BlendMode=SE_BLEND_Translucent;
            Mesh.TriangleList.Reset();
        }

        void Triangle(FVector2D A, FVector2D B, FVector2D C, FLinearColor X, FLinearColor Y, FLinearColor Z)
        {
            auto& T=Mesh.TriangleList.AddDefaulted_GetRef();
            T.V0_Pos=A; T.V1_Pos=B; T.V2_Pos=C;
            T.V0_Color=X; T.V1_Color=Y; T.V2_Color=Z;
            T.V0_UV=T.V1_UV=T.V2_UV=FVector2D::ZeroVector;
        }

        void Band(FVector2D A,FVector2D B,FVector2D C,FVector2D D,FLinearColor Top,FLinearColor Bottom)
        {
            Triangle(A,B,C,Top,Top,Bottom);
            Triangle(A,C,D,Top,Bottom,Bottom);
        }

        void QuadH(double X, double Y, double W, double H, FLinearColor Left, FLinearColor Right)
        {
            Triangle({X,Y},{X+W,Y},{X+W,Y+H},Left,Right,Right);
            Triangle({X,Y},{X+W,Y+H},{X,Y+H},Left,Right,Left);
        }

        void QuadV(double X, double Y, double W, double H, FLinearColor Top, FLinearColor Bottom)
        {
            Band({X,Y},{X+W,Y},{X+W,Y+H},{X,Y+H},Top,Bottom);
        }

        // Feathered horizontal telemetry deck: deep obsidian core tapering smoothly into translucent wings.
        void FeatheredDeck(double X, double Y, double W, double H, double Feather, FLinearColor Core, FLinearColor Edge)
        {
            const double F = FMath::Min(Feather, W * 0.35);
            QuadH(X, Y, F, H, Edge, Core);
            QuadH(X + F, Y, W - 2*F, H, Core, Core);
            QuadH(X + W - F, Y, F, H, Core, Edge);
        }

        void DrawMap(const ATourDriver& Car, double S, FVector2D Centre)
        {
            const auto& Road=Car.Route;
            const FVector2D Span=Road.Bounds.GetSize();
            const double Scale=FMath::Min(206./Span.X,106./Span.Y)*S;
            const auto Screen=[&](FVector2D P) {return Centre+(P-Road.Bounds.GetCenter())*Scale;};
            const int32 N=Road.Points.Num()-1;
            Mesh.TriangleList.Reserve(Mesh.TriangleList.Num()+10*((N+4)/5)+20);
            const auto Normal=[&](int32 I)
            {
                const auto D=(Road.Points[(I+2)%N]-Road.Points[(I+N-2)%N]).GetSafeNormal();
                return FVector2D(-D.Y,D.X);
            };
            const double Radius=FMath::Max(1.45*S,.85);
            const FLinearColor Track=HudSrgb(242,246,252,.94f);
            FVector2D A=Screen(Road.Points[0]), U=Normal(0);
            for (int32 I=0; I<N; I+=5)
            {
                const int32 J=FMath::Min(N,I+5);
                const FVector2D B=Screen(Road.Points[J]), V=Normal(J);
                auto Strip=[&](double From,double To,FLinearColor X,FLinearColor Y)
                {
                    Band(A+U*From,B+V*From,B+V*To,A+U*To,X,Y);
                };
                Strip(-Radius+.5,Radius-.5,Track,Track);
                for (int Side : {-1,1})
                {
                    Strip(Side*(Radius-.5),Side*(Radius+.6),Track,HudShadow);
                    Strip(Side*(Radius+.6),Side*(Radius+2.2),HudShadow,FLinearColor::Transparent);
                }
                A=B;
                U=V;
            }
            for (int32 Bin : {FTourTelemetry::SplitOne,FTourTelemetry::SplitTwo})
            {
                const int32 K=FMath::RoundToInt(double(N)*Bin/FTourTelemetry::Bins);
                const FVector2D Mark=Screen(Road.Points[K]),Across=Normal(K)*4.8*S;
                const FVector2D LineDir(Across.Y*.26,-Across.X*.26);
                Band(Mark-Across-LineDir,Mark+Across-LineDir,Mark+Across+LineDir,Mark-Across+LineDir,Ice,Ice);
            }
            // Start stripe runs across the local track normal.
            const FVector2D Along(U.Y,-U.X);
            for (int Side : {-1,1})
                Band(A-U*6.*S+Along*(Side*2.2*S),A-U*6.*S,A+U*6.*S,A+U*6.*S+Along*(Side*2.2*S),
                    Side<0 ? HudShadow : White, Side<0 ? HudShadow : White);
            auto DrawChevron=[&](const ATourDriver* Target, const FLinearColor& FillCol, double ScaleMul)
            {
                if (!Target) return;
                const FVector2D P=Screen(FVector2D(Target->GetActorLocation()));
                const FVector2D D=FVector2D(Target->GetActorForwardVector()).GetSafeNormal();
                const FVector2D L(-D.Y,D.X);
                for (int Pass=0; Pass<2; ++Pass)
                {
                    const FLinearColor Ink=Pass ? FillCol : HudShadow;
                    const double R=(Pass ? 1. : 1.38)*S*ScaleMul;
                    for (int Side : {-1,1})
                        Triangle(P+D*10.5*R,P-D*7.2*R+L*(Side*7.2*R),P-D*3.5*R,Ink,Ink,Ink);
                }
            };
            const ATourDriver* Focused=Car.GetFocusedCar();
            if (Car.IsMultiCarSession())
            {
                for (int32 I=0; I<Car.GetRaceCarCount(); ++I)
                {
                    const ATourDriver* Other=Car.GetRaceCar(I);
                    if (!Other || Other==Focused) continue;
                    FLinearColor Marker=Other->GetDriverIdentity().AccentColor;
                    Marker.A=1.f;
                    // Lift dark paints so markers stay legible on the dark minimap glass.
                    Marker.R=FMath::Clamp(Marker.R*0.75f+0.25f,0.f,1.f);
                    Marker.G=FMath::Clamp(Marker.G*0.75f+0.25f,0.f,1.f);
                    Marker.B=FMath::Clamp(Marker.B*0.75f+0.25f,0.f,1.f);
                    DrawChevron(Other,Marker,0.82);
                }
            }
            DrawChevron(Focused,HudVermilion,1.0);
        }
    };
}

void ATourDisplay::NotifyHitBoxClick(FName BoxName)
{
    Super::NotifyHitBoxClick(BoxName);
    if (HandleMenuHitBox(BoxName)) return;
    if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
    {
        if (BoxName==ExitButton)
        {
            Car->ExitAutoDrive(TEXT("button"));
            return;
        }
        const FString NameStr=BoxName.ToString();
        if (NameStr.StartsWith(TEXT("SpectateCar")) && Car->IsSpectatorSession())
        {
            const int32 TargetIdx=FCString::Atoi(*NameStr.Mid(11));
            Car->SetFocusCar(TargetIdx);
        }
    }
}

namespace
{
    // Precision technical schematic illustrations floating cleanly on the Settings inspector reticle.
    void DrawInstrument(const TourMenu::FSurface& U, int Category)
    {
        using namespace TourMenu;
        constexpr float X = 1350, Y = 286;
        const Color Grid = Srgb(180, 200, 232, 0.055f);
        const Color Axis = Srgb(190, 210, 240, 0.14f);
        const Color Wire = Srgb(196, 210, 232, 0.78f);
        const Color WireDim = Srgb(120, 136, 160, 0.45f);

        // Open architectural reticle grid with delicate viewfinder ticks (no boxy frame!)
        for (int I = -6; I <= 6; ++I) U.Box(X + I*24, Y - 92, 1, 184, Grid);
        for (int I = -3; I <= 3; ++I) U.Box(X - 144, Y + I*24, 288, 1, Grid);
        U.Box(X - 148, Y, 296, 1, Axis);
        U.Box(X, Y - 96, 1, 192, Axis);
        U.Bracket(X - 156, Y - 102, 312, 204, 12.f, Edge, 1.25f);

        auto Spoke = [&](float Angle, float A, float B, Color C, float Width = 1.5f)
        {
            const float Dx = FMath::Cos(Angle), Dy = FMath::Sin(Angle);
            U.Line(X + A*Dx, Y + A*Dy, X + B*Dx, Y + B*Dy, C, Width);
        };
        auto Ring = [&](float R, Color C, float Width = 1.5f, float Start = 0, float Sweep = 2*PI, int Segs = 72)
        {
            for (int I = 0; I < Segs; ++I)
            {
                const float A = Start + I*Sweep/Segs, B = A + Sweep/Segs;
                U.Line(X + R*FMath::Cos(A), Y + R*FMath::Sin(A), X + R*FMath::Cos(B), Y + R*FMath::Sin(B), C, Width);
            }
        };

        switch (TourSettings::ECategory(Category))
        {
        case TourSettings::ECategory::PhysicsBrakes:
            Ring(78, Wire, 1.6f); Ring(71, WireDim, 1.1f); Ring(44, WireDim, 1.2f); Ring(36, Wire, 1.5f); Ring(14, Cyan, 1.8f);
            for (int I = 0; I < 24; ++I)
            {
                const float A = I*PI/12.f;
                Spoke(A, 50, 56, WireDim, 1.8f);
                Spoke(A + .11f, 60, 66, Wire, 1.8f);
                if (I % 4 == 0) Spoke(A, 21, 31, Accent, 2.2f);
            }
            Ring(69, Accent, 12, -.68f, 1.22f, 36);
            Ring(69, PanelDeep, 7.5f, -.64f, 1.14f, 36);
            Ring(81, AccentBright, 1.8f, -.72f, 1.30f, 36);
            Ring(57, Accent, 1.4f, -.68f, 1.22f, 36);
            U.Micro(TEXT("BRAKE TELEMETRY"), X, Y + 92, Muted, true, 9.f);
            break;
        case TourSettings::ECategory::Driving:
            Ring(78, WireDim, 1.4f, 2.35f, 4.72f);
            Ring(72, Cyan, 2.0f, 2.35f, 3.3f);
            Ring(72, Accent, 2.4f, 5.65f, 1.42f);
            for (int I = 0; I <= 32; ++I)
            {
                const float A = 2.35f + I*(4.72f/32.f);
                Spoke(A, I % 4 ? 62 : 53, 70, I < 23 ? Wire : AccentBright, I % 4 ? 1.2f : 2.0f);
            }
            Spoke(-.45f, -10, 64, AccentBright, 2.4f);
            Ring(8, Paper, 1.8f);
            U.Micro(TEXT("KM/H"), X, Y + 36, Soft, true, 10.f);
            break;
        case TourSettings::ECategory::CameraDisplay:
            for (int I : {-1, 1}) for (int J : {-1, 1})
            {
                U.Line(X + I*102, Y + J*64, X + I*74, Y + J*64, Cyan, 2.0f);
                U.Line(X + I*102, Y + J*64, X + I*102, Y + J*40, Cyan, 2.0f);
            }
            Ring(58, Wire, 1.5f); Ring(50, WireDim, 1.1f); Ring(19, Accent, 1.6f);
            for (int I = 0; I < 6; ++I)
            {
                const float A = I*PI/3.f;
                U.Line(X + 50*FMath::Cos(A), Y + 50*FMath::Sin(A),
                       X + 23*FMath::Cos(A + 1.25f), Y + 23*FMath::Sin(A + 1.25f), Wire, 1.5f);
            }
            U.Micro(TEXT("OPTICS & VIEWPORT"), X, Y + 92, Muted, true, 9.f);
            break;
        case TourSettings::ECategory::Audio:
            for (int I = -19; I <= 19; ++I)
            {
                const float H = 4 + (20 - FMath::Abs(I))*3.0f*FMath::Abs(FMath::Cos(I*.42f)*FMath::Cos(I*.14f));
                const Color Bar = FMath::Abs(I) < 7 ? AccentBright : FMath::Abs(I) < 13 ? Cyan : WireDim;
                U.Box(X + I*6.5f - 1.25f, Y - H, 2.5f, H*2, Bar);
            }
            U.Micro(TEXT("ACOUSTIC MIX"), X, Y + 92, Muted, true, 9.f);
            break;
        case TourSettings::ECategory::Controls:
            Ring(72, Wire, 3.2f); Ring(64, WireDim, 1.1f); Ring(20, Cyan, 1.8f);
            for (float A : {-.16f, PI + .16f, PI/2.f}) Spoke(A, 22, 66, Wire, 3.6f);
            Spoke(-PI/2.f, 65, 78, AccentBright, 4.0f);
            U.Micro(TEXT("STEERING INPUT"), X, Y + 92, Muted, true, 9.f);
            break;
        case TourSettings::ECategory::Credits:
            Ring(74, WireDim, 1.2f); Ring(63, Cyan, 1.7f, -.9f, 4.5f); Ring(50, Wire, 1.3f); Ring(34, Accent, 1.8f);
            for (int I = 0; I < 12; ++I)
            {
                const float A = I*PI/6.f;
                Spoke(A, 54, 61, I % 3 == 0 ? AccentBright : WireDim, I % 3 == 0 ? 2.0f : 1.1f);
            }
            U.Text(TEXT("CC"), X, Y - 5, 22, Paper, DisplayFace, true);
            U.Micro(TEXT("BY"), X, Y + 17, AccentBright, true, 9.5f);
            U.Micro(TEXT("ATTRIBUTIONS"), X, Y + 92, Muted, true, 9.f);
            break;
        default:
            for (int I = -1; I <= 1; ++I)
            {
                U.Box(X - 92, Y + I*38 - 1.5f, 184, 3, WireDim);
                U.Box(X - 92, Y + I*38 - 1.5f, 92 + I*46, 3, I == 0 ? Cyan : Accent);
                U.Box(X + I*46 - 4, Y + I*38 - 9, 8, 18, PanelDeep);
                U.Box(X + I*46 - 3, Y + I*38 - 8, 6, 16, I == 0 ? Cyan : AccentBright);
                U.Box(X + I*46 - 1, Y + I*38 - 5, 2, 10, Paper);
            }
            U.Micro(TEXT("PROFILE & STORAGE"), X, Y + 92, Muted, true, 9.f);
        }
    }
}

namespace
{
    struct FSettingsPointer
    {
        int Category=-1, Row=-1;
        float X=0, Pitch;
        bool Exit=false;

        FSettingsPointer(APlayerController* PC,int Count)
            : Pitch(Count>4?FMath::Min(55.f,550.f/Count):75)
        {
            float Y;
            if (!PC || !PC->bShowMouseCursor || GIsAutomationTesting ||
                FParse::Param(FCommandLine::Get(),TEXT("TourSettingsShot")) || !PC->GetMousePosition(X,Y)) return;
            int W,H;
            PC->GetViewportSize(W,H);
            const float Scale=FMath::Min(W/1600.f,H/900.f);
            if (Scale<=0) return;
            X=(X-W*.5f)/Scale+800;
            Y=(Y-H*.5f)/Scale+450;
            Exit=X>=1284 && X<=1540 && Y>=836 && Y<=882;
            if (Y<224) return;
            if (X>=60 && X<366 && Y<224+62*int(TourSettings::ECategory::Count)) Category=int((Y-224)/62);
            if (Y>=229 && X>=394 && X<1140 && Y<229+Pitch*Count) Row=int((Y-229)/Pitch);
        }
    };
}

// Return true for clicks that should use the normal Enter / A activation path.
bool ATourDisplay::HandleSettingsClick(ATourDriver& Car,APlayerController* PC)
{
    using namespace TourSettings;
    auto& Menu=Car.SettingsMenu;
    const FSettingsPointer Hit(PC,Menu.RowCount());
    if (Hit.Exit) Car.CloseSettings();
    if (Hit.Category>=0) Menu.MoveCategory(Hit.Category-Menu.Category);
    if (Hit.Row<0) return false;
    Menu.MoveSelection(Hit.Row-Menu.Selection);
    const auto Id=Menu.SelectedId();
    const auto* Def=FindOption(Id);
    if (!Def) return false;
    if (Def->Kind==EOptionKind::Choice)
        Menu.AdjustSelected(Hit.X>=770 && Hit.X<955?-1:1);
    else if (Def->Kind==EOptionKind::Slider)
    {
        if (Hit.X>=755)
        {
            const double Target=FMath::Lerp(Def->Min,Def->Max,FMath::Clamp((Hit.X-771)/231,0.f,1.f));
            Menu.AdjustSelected(FMath::RoundToInt((Target-NumericValue(Menu.Draft,Id))/Def->Step));
        }
    }
    else return true;
    return false;
}

void ATourDisplay::DrawSettingsScreen(const ATourDriver& Car)
{
    using namespace TourMenu;
    using namespace TourSettings;
    if (!Canvas || !GEngine || !Canvas->SizeX || !Canvas->SizeY) return;
    FSurface U(*this, *Canvas);
    const auto& Menu = Car.SettingsMenu;
    const auto Cat = ECategory(Menu.Category);
    const auto Rows = CategoryOptions(Cat);
    const FSettingsPointer Pointer(PlayerOwner, Rows.Num());
    const TCHAR* Bold = BoldFace;
    const TCHAR* Fast = DisplayFace;

    // Refined full-screen frosted dark obsidian backdrop (crisp on dark or sunlit scenes)
    DrawRect(Srgb(6, 9, 15, 0.84f), 0, 0, Canvas->SizeX, Canvas->SizeY);
    U.ScrimV(0.0f, 0.24f, Srgb(4, 6, 11, 0.72f), Srgb(4, 6, 11, 0.0f));
    U.ScrimV(0.78f, 1.0f, Srgb(4, 6, 11, 0.0f), Srgb(4, 6, 11, 0.65f));

    // Masthead
    U.Brand();
    U.Text(TEXT("SETTINGS"), 60, 102, TitleSize, Paper, Fast, false, 30, true);
    U.Box(60, 134, 42, 3.f, Accent);
    U.GradH(108, 135, 180, 1, EdgeBright, Srgb(255, 255, 255, 0.0f));

    const Color State = Menu.bDirty ? TourMenu::Amber : TourMenu::Mint;
    const float BadgeW = Menu.bDirty ? 230 : 126;
    U.Badge(1540 - BadgeW, 74, BadgeW, 36, Menu.bDirty ? TEXT("UNSAVED CHANGES") : TEXT("SAVED"),
            State, Menu.bDirty ? TourMenu::Amber : Paper);

    // Unified 3-Zone Architectural Canvas (replaces 3 separate clunky rounded boxes!)
    U.Pane(60, 162, 1480, 628, 0.78f);
    // Razor-thin vertical zone dividers
    U.Box(374, 178, 1, 596, Rule);
    U.Box(1158, 178, 1, 596, Rule);

    // Left Zone: Category Navigation Rail (X: 60..374)
    U.Micro(TEXT("CATEGORIES"), 84, 194, Muted, false, 9.5f);
    constexpr float CatTop = 224.f, CatPitch = 62.f;
    const float Target = CatTop + Menu.Category * CatPitch;
    const bool Snap = FParse::Param(FCommandLine::Get(), TEXT("TourSettingsShot")) || GIsAutomationTesting;
    CategoryMarker = Snap || CategoryMarker < 0 ? Target :
        FMath::FInterpTo(CategoryMarker, Target, GetWorld()->GetDeltaSeconds(), 22.f);
    U.Box(64, CategoryMarker + 12, 3.f, 34, Accent);

    for (int I = 0; I < int(ECategory::Count); ++I)
    {
        const float Y = CatTop + I * CatPitch;
        const bool Active = I == Menu.Category;
        const bool Over = Pointer.Category == I;
        if (Active)
        {
            U.GradH(64, Y + 3, 302, 52, Srgb(232, 54, 28, 0.16f), Srgb(255, 255, 255, 0.025f));
            U.Box(64, Y + 3, 302, 1, Srgb(255, 255, 255, 0.12f));
            U.Box(64, Y + 54, 302, 1, Srgb(255, 255, 255, 0.06f));
        }
        else if (Over)
        {
            U.GradH(64, Y + 3, 302, 52, Hover, Srgb(255, 255, 255, 0.0f));
        }
        else
        {
            U.Box(84, Y + 58, 266, 1, RuleSubtle);
        }
        U.Text(FString::Printf(TEXT("%02d"), I + 1), 88, Y + 29, 12.f, Active ? AccentBright : Muted, Fast, false, 40);
        U.Text(CategoryName(ECategory(I)), 122, Y + 29, 13.5f, Active ? Paper : Soft, Active ? Bold : RegularFace, false, 45);
    }

    U.Box(84, 678, 266, 1, Rule);
    U.Paragraph(Car.SettingsStatus.IsEmpty() ? TEXT("Save changes in System before closing.") : Car.SettingsStatus,
                84, 704, 266, 12.5f,
                Car.SettingsStatus.StartsWith(TEXT("Save failed")) ? Warning : Menu.bDirty ? TourMenu::Amber : Muted, 4);

    // Center Zone: Options or Credits Ledger (X: 374..1158 — full consistent height across ALL tabs!)
    U.Text(CategoryName(Cat), 404, 196, 22.f, Paper, Fast, false, 20, true);
    U.Box(404, 218, 728, 1, Rule);

    if (Cat == ECategory::Credits)
    {
        U.Box(996, 184, 136, 24, Srgb(48, 200, 255, 0.10f));
        U.Box(996, 184, 136, 1, Srgb(48, 200, 255, 0.35f));
        U.Text(TEXT("CC BY 4.0 / 3.0"), 1064, 196, 10.f, Cyan, Bold, true, 120);

        struct FCreditEntry
        {
            const TCHAR* Tag;
            const TCHAR* License;
            const TCHAR* Title;
            const TCHAR* Author;
            const TCHAR* Source;
            const TCHAR* Note;
            Color AccentCol;
        };
        const FCreditEntry Entries[] = {
            {TEXT("CIRCUIT"), TEXT("CC BY 4.0"),
             TEXT("Silverstone Circuit 2024 Layout"),
             TEXT("Dave Love SketchFab (@Tyler_Dave)"),
             TEXT("sketchfab.com/models/bbaf4b12d5244c76998fd44f771fc0b3"),
             TEXT("Resampled 5.891 km GP centerline, flattened driving plane, rebuilt materials, kerbs & FIA splits."),
             Cyan},
            {TEXT("VEHICLE  ·  GT3"), TEXT("CC BY 4.0"),
             TEXT("Lamborghini Huracan GT3"),
             TEXT("toddeppe"),
             TEXT("sketchfab.com/models/96b91c8d81ba4152bb4c7e3c0e59a110"),
             TEXT("Iron Dames #83 livery, 2.65 m wheelbase normalization, PBR clear-coat remapping & GT3 profile."),
             AccentBright},
            {TEXT("VEHICLE  ·  EV"), TEXT("CC BY 4.0"),
             TEXT("Xiaomi SU7 (Ultra Adaptation)"),
             TEXT("Mona x Supercars (inferred source)"),
             TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9"),
             TEXT("Simplified cabin, project PBR materials, Ultra carbon wing, calipers, yellow paint & twin stripes."),
             AccentBright},
            {TEXT("ENVIRONMENT"), TEXT("CC BY 4.0"),
             TEXT("Parkland Trees & Trackside Props"),
             TEXT("evolveduk, sattorov-murodjon, massive-graphisme, ZiemniaQ, Miguel Teixeira, Loic, FrodoUndead"),
             TEXT("Sketchfab CC BY 4.0  (see CREDITS.md & Docs/TrackUpgrade/SketchfabAssets.md)"),
             TEXT("Beech & English oak Nanite trees, tyre walls, traffic cones, fire extinguishers & hay bales."),
             TourMenu::Mint},
            {TEXT("AUDIO  ·  V10"), TEXT("CC BY 3.0"),
             TEXT("Lamborghini Huracan 5.2L V10 Engine & Exhaust"),
             TEXT("Auto-chippen.nl (chiptuning), FiExhaust (YouTube)"),
             TEXT("Wikimedia Commons  (see CREDITS.md & Tools/Audio/BuildAudioBank.py)"),
             TEXT("Extracted, pitch-stabilized multi-RPM seamless loops & shift/overrun transients for Huracan GT3."),
             Cyan}
        };

        // 5 airy editorial ledger entries cleanly inside Y=228..773 (109px pitch, zero clipping!)
        for (int I = 0; I < UE_ARRAY_COUNT(Entries); ++I)
        {
            const float Y = 228 + I * 109.f;
            if (I % 2 == 0) U.GradH(404, Y, 728, 100, Srgb(255, 255, 255, 0.025f), Srgb(255, 255, 255, 0.008f));
            U.Box(404, Y + 6, 3.f, 88, Entries[I].AccentCol);
            if (I < UE_ARRAY_COUNT(Entries) - 1) U.Box(404, Y + 104, 728, 1, RuleSubtle);

            U.Micro(Entries[I].Tag, 420, Y + 14, Entries[I].AccentCol, false, 9.f);
            U.TextRight(Entries[I].License, 1126, Y + 14, 9.5f, Muted, Bold, 110);
            U.Text(Entries[I].Title, 420, Y + 34, 14.5f, Paper, Fast, false, 10);
            U.Text(Entries[I].Author, 420, Y + 54, 11.f, Soft, Bold);
            U.Text(Entries[I].Source, 420, Y + 72, 10.5f, Cyan, RegularFace);
            U.Text(Entries[I].Note, 420, Y + 89, 10.5f, Muted, RegularFace);
        }
    }
    else
    {
        U.TextRight(FString::Printf(TEXT("%02d / %02d"), Menu.Selection + 1, Rows.Num()),
                    1130, 196, 12.f, Soft, Bold, 100, false, true);
    }

    const float Pitch = Pointer.Pitch;
    for (int I = 0; I < Rows.Num(); ++I)
    {
        const auto Id = Rows[I];
        const auto* Def = FindOption(Id);
        if (!Def) continue;
        const bool Active = Menu.Selection == I;
        const float Y = 229 + (I + .5f) * Pitch;
        const bool Over = Pointer.Row == I;
        U.Row(394, Y - Pitch / 2 + 2, 746, Pitch - 4, 0, Active, Over, false);
        U.Text(Def->Label, 416, Y, 15.f, Active ? Paper : Srgb(198, 207, 222), Active ? Bold : RegularFace, false, 10);

        const FString Value = ValueText(Menu.Draft, Id).Replace(TEXT(" (Default)"), TEXT(""));
        switch (Def->Kind)
        {
        case EOptionKind::Toggle:
        {
            const bool On = Value == TEXT("ON");
            U.Micro(Value, 1032, Y, On ? AccentBright : Muted, true, 10.f);
            // Sleek slim capsule toggle switch
            U.RoundBorder(1064, Y - 11, 48, 22, 11,
                          On ? Accent : Srgb(14, 18, 26, 0.95f),
                          On ? AccentBright : Edge);
            U.Pill(On ? 1093 : 1067, Y - 8, 16, 16, Paper);
            break;
        }
        case EOptionKind::Choice:
        {
            if (Active || Over)
            {
                U.Box(814, Y - 16, 282, 32, Srgb(255, 255, 255, 0.055f));
                U.Box(814, Y + 15, 282, 1, Active ? AccentBright : Edge);
            }
            for (int J : {-1, 1})
            {
                const Color ArrowCol = Active ? AccentBright : Muted;
                U.Line(955 + J*126, Y, 955 + J*120, Y - 5.f, ArrowCol, 1.8f);
                U.Line(955 + J*126, Y, 955 + J*120, Y + 5.f, ArrowCol, 1.8f);
            }
            const auto Choices = ChoiceLabels(Id);
            const bool bShowPips = Choices.Num() >= 2 && Choices.Num() <= 6 && Pitch >= 58.f;
            U.Text(Value, 955, Y - (bShowPips ? 3.f : 0.f), 14.5f, Paper, Bold, true, 15);
            if (bShowPips)
            {
                const FString CurKey = ValueText(Menu.Draft, Id);
                const float PipSpan = (Choices.Num() - 1) * 10.f;
                for (int P = 0; P < Choices.Num(); ++P)
                {
                    const bool Cur = Choices[P] == CurKey || Choices[P].Replace(TEXT(" (Default)"), TEXT("")) == Value;
                    U.Box(955 - PipSpan*.5f + P*10.f - (Cur ? 3.f : 1.5f), Y + 13.f,
                          Cur ? 6.f : 3.f, 2.f, Cur ? AccentBright : Srgb(255, 255, 255, 0.22f));
                }
            }
            break;
        }
        case EOptionKind::Action:
        {
            if (Active)
            {
                U.GradV(960, Y - 16, 152, 32, Accent, AccentDeep);
                U.Box(960, Y - 16, 152, 1, AccentBright);
                U.Text(TEXT("ENTER  /  A"), 1036, Y, 11.f, Paper, Bold, true, 120);
            }
            else
            {
                U.Box(960, Y - 16, 152, 32, Srgb(14, 18, 28, 0.85f));
                U.Box(960, Y - 16, 152, 1, Edge);
                U.Box(960, Y + 15, 152, 1, Rule);
                U.Text(TEXT("ENTER  /  A"), 1036, Y, 11.f, Soft, Bold, true, 120);
            }
            break;
        }
        case EOptionKind::Slider:
        {
            const float F = FMath::Clamp((NumericValue(Menu.Draft, Id) - Def->Min) / (Def->Max - Def->Min), 0., 1.);
            // Precision motorsport linear fader (exact click range X=771..1002 preserved)
            U.Box(771, Y - 1.5f, 231, 3, Srgb(255, 255, 255, 0.14f));
            // Subtle 0%, 50%, 100% calibration ticks
            for (float T : {0.f, 0.5f, 1.f})
                U.Box(771 + 231*T - 0.5f, Y + 4.f, 1, 4, Srgb(255, 255, 255, 0.20f));
            if (F > 0.004f)
            {
                U.GradH(771, Y - 1.5f, FMath::Max(3.f, 231*F), 3,
                        Active ? Accent : AccentDim, Active ? AccentBright : Accent);
            }
            // Sleek machined vertical fader thumb
            const float TX = 771 + 231 * F;
            U.Box(TX - 4.f, Y - 8.f, 8.f, 16.f, PanelDeep);
            U.Box(TX - 3.f, Y - 7.f, 6.f, 14.f, Active ? Paper : Soft);
            if (Active) U.Box(TX - 1.f, Y - 4.f, 2.f, 8.f, Accent);
            // Crisp tabular numeric value (no bulky box around the number!)
            U.TextRight(Value, 1114, Y, 14.f, Active ? Paper : Soft, Bold, 30, false, true);
            if (Active) U.Box(1038, Y + 12.f, 76, 1.5f, Accent);
            break;
        }
        }
    }

    if (Cat == ECategory::System || Cat == ECategory::Controls)
    {
        const bool Keys = Cat == ECategory::Controls;
        U.Box(404, 472, 728, 1, Rule);
        U.Micro(Keys ? TEXT("DRIVING CONTROLS") : TEXT("USER PROFILE"), 408, 502, AccentBright, false, 10.f);
        const TCHAR* Bindings[][2] = {
            {TEXT("Throttle / brake"), TEXT("W / S   ·   RT / LT")},
            {TEXT("Steer"), TEXT("A / D   ·   Left stick")},
            {TEXT("Look around"), TEXT("Right mouse drag   ·   Right stick")},
            {TEXT("Rear view"), TEXT("C   ·   R3 / X")},
            {TEXT("Reset car"), TEXT("R   ·   Y")},
            {TEXT("Camera / advice / inspect"), TEXT("V / B / I")}
        };
        if (Keys)
        {
            for (int I = 0; I < 6; ++I)
            {
                if (I > 0) U.Box(408, 528 + I * 39, 720, 1, RuleSubtle);
                U.Text(Bindings[I][0], 408, 548 + I * 39, 13.5f, Soft, RegularFace);
                U.TextRight(Bindings[I][1], 1126, 548 + I * 39, 13.5f, Paper, Bold, 15);
            }
        }
        else
        {
            U.Paragraph(FriendlyPath(Car.SettingsPath), 408, 548, 720, 14.5f, Paper, 2);
            U.Paragraph(TEXT("Manual and AI drives load this profile at startup. Saved values override factory defaults. Launch flags take priority for that drive."), 408, 616, 710, 13.5f, Soft);
            U.Paragraph(TEXT("Tests and benchmarks ignore saved settings unless you pass -TourUseUserSettings or specify a settings file."), 408, 704, 710, 13.5f, Muted);
        }
    }

    // Right Zone: Open Technical Inspector (X: 1158..1540)
    DrawInstrument(U, Menu.Category);
    U.Box(1188, 412, 324, 1, Rule);
    if (Cat == ECategory::Credits)
    {
        U.Micro(TEXT("LICENSING"), 1188, 440, AccentBright, false, 9.5f);
        U.Paragraph(TEXT("Open Asset Credits"), 1188, 476, 324, 20.f, Paper, 2);
        U.Paragraph(TEXT("Third-party 3D circuits, vehicles, trees, props, and V10 engine audio are credited under CC BY 4.0 and CC BY 3.0. No endorsement by authors, circuits, or teams is implied."),
                    1188, 536, 324, 13.5f, Soft, 6);
        U.Box(1188, 724, 324, 1, Rule);
        U.Micro(TEXT("FULL RECORD"), 1188, 754, Muted, false, 9.5f);
        U.TextRight(TEXT("CREDITS.md"), 1512, 754, 13.f, Paper, Bold, 20);
    }
    else if (const auto* Def = FindOption(Menu.SelectedId()))
    {
        U.Micro(TEXT("DETAILS"), 1188, 440, AccentBright, false, 9.5f);
        U.Paragraph(Def->Label, 1188, 476, 324, 20.f, Paper, 2);
        U.Paragraph(Def->Description, 1188, 544, 324, 13.5f, Soft);
        U.Box(1188, 724, 324, 1, Rule);
        if (Def->Kind == EOptionKind::Slider)
        {
            auto Format = [&](double V)
            {
                return Def->bPercent ? FString::Printf(TEXT("%.0f%%"), V * 100)
                                     : FString::SanitizeFloat(V, 0) + TEXT(" ") + Def->Unit;
            };
            U.Micro(TEXT("RANGE"), 1188, 742, Muted, false, 9.f);
            U.Text(Format(Def->Min) + TEXT(" - ") + Format(Def->Max) + TEXT("   ·   Step ") + Format(Def->Step),
                   1188, 764, 12.f, Paper, Bold, false, 20);
        }
        else if (Def->Kind != EOptionKind::Action)
        {
            U.Micro(TEXT("DEFAULT"), 1188, 754, Muted, false, 9.5f);
            U.TextRight(ValueText(FTourSettings{}, Menu.SelectedId()).Replace(TEXT(" (Default)"), TEXT("")),
                        1512, 754, 13.f, Paper, Bold, 15);
        }
        else
        {
            U.Micro(TEXT("ENTER  /  A   ·   CONFIRM"), 1188, 754, AccentBright, false, 10.f);
        }
    }

    U.Footer();
    U.Hint(60, 136, TEXT("Q E  /  LB RB"), TEXT("Category"));
    U.Hint(378, 132, TEXT("W S  /  D-PAD"), TEXT("Select"));
    U.Hint(671, 132, TEXT("A D  /  D-PAD"), TEXT("Adjust"));
    U.Hint(987, 108, TEXT("ENTER  /  A"), TEXT("Activate"));
    if (Pointer.Exit) U.Box(1277, 836, 266, 48, Hover);
    U.Hint(1284, 94, TEXT("ESC  /  B"), TEXT("Discard & exit"));
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    const auto* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas) return;
    if (Car->SettingsMenu.bOpen)
    {
        DrawSettingsScreen(*Car);
        return;
    }
    CategoryMarker = -1.f;
    if (Car->IsInMenu()) { if (!Car->bMenuOverlay) DrawMainMenu(); return; }
    if (!Car->Settings.bHud || Car->bInspect || Car->Route.Length <= 0.) return;

    const ATourDriver* View = Car->GetFocusedCar();
    if (!View) View = Car;
    const bool bMultiCar = Car->IsMultiCarSession();
    const bool bSpectate = Car->IsSpectatorSession();
    const auto& Lap = View->Lap;
    const auto& Data = View->Instruments;
    const float S = FMath::Min(Canvas->SizeX / 1600.f, Canvas->SizeY / 900.f);
    if (S <= 0) return;
    const float W = Canvas->SizeX / S, H = Canvas->SizeY / S, Mid = W * .5f;

    auto Rect = [&](float X, float Y, float Width, float Height, FLinearColor Ink)
    {
        if (Width > 0 && Height > 0) DrawRect(Ink, X*S, Y*S, Width*S, FMath::Max(1.f, Height*S));
    };
    auto Round = [&](float X, float Y, float Width, float Height, float Radius, FLinearColor Ink)
    {
        if (Width <= 0 || Height <= 0) return;
        const float PX = X*S, PY = Y*S, PW = Width*S, PH = Height*S;
        const float R = FMath::Min(Radius*S, FMath::Min(PW, PH) * .5f);
        if (R < 1.f) { DrawRect(Ink, PX, PY, PW, PH); return; }
        const int32 Segs = FMath::Clamp(FMath::CeilToInt(R * .45f), 4, 10);
        const int32 Total = 4 * (Segs + 1);
        TArray<FVector2D, TInlineAllocator<48>> Pts;
        Pts.Reserve(Total);
        const float X0 = PX + R, X1 = PX + PW - R, Y0 = PY + R, Y1 = PY + PH - R;
        const float Cx[4] = {X1, X1, X0, X0}, Cy[4] = {Y0, Y1, Y1, Y0}, A0[4] = {-HALF_PI, 0.f, HALF_PI, PI};
        for (int32 Corner = 0; Corner < 4; ++Corner)
            for (int32 I = 0; I <= Segs; ++I)
            {
                const float A = A0[Corner] + HALF_PI * (float(I) / float(Segs));
                Pts.Emplace(Cx[Corner] + R * FMath::Cos(A), Cy[Corner] + R * FMath::Sin(A));
            }
        const FVector2D Center(PX + PW * .5f, PY + PH * .5f);
        const FTexture* WhiteTex = FCanvasTileItem(FVector2D::ZeroVector, FVector2D(1, 1), FLinearColor::White).Texture;
        FCanvasTriangleItem Item(FVector2D::ZeroVector, FVector2D::ZeroVector, FVector2D::ZeroVector, WhiteTex);
        Item.BlendMode = SE_BLEND_Translucent;
        Item.TriangleList.SetNumUninitialized(Total);
        for (int32 I = 0; I < Total; ++I)
        {
            FCanvasUVTri& Tri = Item.TriangleList[I];
            Tri.V0_Pos = Center; Tri.V1_Pos = Pts[I]; Tri.V2_Pos = Pts[(I + 1) % Total];
            Tri.V0_UV = Tri.V1_UV = Tri.V2_UV = FVector2D::ZeroVector;
            Tri.V0_Color = Tri.V1_Color = Tri.V2_Color = Ink;
        }
        Canvas->DrawItem(Item);
    };
    auto Label = [&](const FString& Str, float X, float Y, float Size, FLinearColor Ink,
                     const TCHAR* Style = TEXT("Bold"), bool bCenterX = true,
                     int32 Tracking = 0, bool bMono = false)
    {
        FSlateFontInfo Font(GEngine->GetLargeFont(), FMath::Max(6.f, FMath::RoundToFloat(Size*S)), FName(Style));
        Font.LetterSpacing = Tracking;
        Font.bForceMonospaced = bMono;
        FCanvasTextStringViewItem Text(FVector2D(FMath::RoundToFloat(X*S), FMath::RoundToFloat(Y*S)),
                                       FStringView(Str), Font, Ink);
        Text.bCentreX = bCenterX;
        Text.bCentreY = true;
        Text.EnableShadow(HudShadow, FVector2D(0, FMath::Max(1.f, 1.3f*S)));
        Canvas->DrawItem(Text);
    };
    auto LabelRight = [&](const FString& Str, float RightX, float Y, float Size, FLinearColor Ink,
                          const TCHAR* Style = TEXT("Bold"), int32 Tracking = 0, bool bMono = false)
    {
        FSlateFontInfo Font(GEngine->GetLargeFont(), FMath::Max(6.f, FMath::RoundToFloat(Size*S)), FName(Style));
        Font.LetterSpacing = Tracking;
        Font.bForceMonospaced = bMono;
        TourMenu::FLabel Measure(FVector2D::ZeroVector, FStringView(Str), Font, Ink);
        const float WidthPx = Measure.Width();
        FCanvasTextStringViewItem Text(FVector2D(FMath::RoundToFloat(RightX*S - WidthPx), FMath::RoundToFloat(Y*S)),
                                       FStringView(Str), Font, Ink);
        Text.bCentreX = false;
        Text.bCentreY = true;
        Text.EnableShadow(HudShadow, FVector2D(0, FMath::Max(1.f, 1.3f*S)));
        Canvas->DrawItem(Text);
    };
    auto MiniKey = [&](float X, float Y, float Width, const TCHAR* KeyText)
    {
        Rect(X, Y - 8, Width, 16, HudSrgb(16, 22, 32, 0.85f));
        Rect(X, Y - 8, Width, 1, HudSpec);
        Rect(X, Y + 7, Width, 1, HudLine);
        Label(KeyText, X + Width*.5f, Y, 8.5f, White, TEXT("Bold"), true, 70);
    };
    auto StatusChip = [&](float X, float Y, const TCHAR* TextStr, FLinearColor AccentCol) -> float
    {
        const float ChipW = FMath::Max(32.f, float(FCString::Strlen(TextStr)) * 7.2f + 12.f);
        Rect(X, Y - 7.5f, ChipW, 15, HudSrgb(0, 0, 0, 0.65f));
        Rect(X, Y - 7.5f, ChipW, 1.5f, AccentCol);
        Label(TextStr, X + ChipW*.5f, Y, 8.5f, AccentCol, TEXT("Bold"), true, 90);
        return ChipW + 6.f;
    };

    // Layout geometry shared between batched feathered gradient mesh and crisp overlays.
    const float MapW = 242, MapH = Car->bStraight ? 66 : 176;
    const float MapX = W - 26 - MapW, MapY = 22;
    const float PodTop = H - 126, PodH = 108, PodW = 604, PodL = Mid - PodW*.5f;
    const auto& Cue = Car->Cue;
    const bool bDrawBottomCue = Car->bShowCue && Cue.Turn && !Car->bWrongWay && Car->IsManualDrive();

    // Build single batched GPU-smooth overlay mesh: edge vignettes + feathered HUD glass decks + minimap vector
    FOverlay Overlay;
    const double WidthPx = Canvas->SizeX, HeightPx = Canvas->SizeY;
    Overlay.Band({0, 0}, {WidthPx, 0}, {WidthPx, 132*S}, {0, 132*S},
                 HudSrgb(4, 6, 11, 0.56f), FLinearColor::Transparent);
    Overlay.Band({0, HeightPx - 144*S}, {WidthPx, HeightPx - 144*S}, {WidthPx, HeightPx}, {0, HeightPx},
                 FLinearColor::Transparent, HudSrgb(4, 6, 11, 0.66f));

    // Top-Left Race Tower feathered backing
    const float TowerW = bMultiCar ? 236.f : 198.f;
    Overlay.QuadH(26*S, 22*S, TowerW*S, 76*S, HudObsidian, HudSrgb(7, 9, 14, 0.52f));
    if (bMultiCar && !Car->GetStandings().IsEmpty())
    {
        const float BoardH = Car->GetStandings().Num() * 24.f + 10.f;
        Overlay.QuadH(26*S, 102*S, TowerW*S, BoardH*S, HudObsidian, HudSrgb(7, 9, 14, 0.44f));
    }

    // Top-Center Lap Timing feathered backing
    Overlay.FeatheredDeck((Mid - 158)*S, 22*S, 316*S, 76*S, 46*S, HudObsidian, HudSrgb(7, 9, 14, 0.42f));
    // Nested Sector/Delta ribbon backing docked flush beneath lap timer
    Overlay.FeatheredDeck((Mid - 72)*S, 98*S, 144*S, 23*S, 26*S, HudObsidian, HudSrgb(7, 9, 14, 0.34f));

    // Top-Right Minimap feathered glass backdrop
    Overlay.QuadH(MapX*S, MapY*S, MapW*S, MapH*S, HudSrgb(7, 9, 14, 0.48f), HudObsidian);

    // Bottom-Center Motorsport Instrument Cluster feathered deck
    Overlay.FeatheredDeck(PodL*S, PodTop*S, PodW*S, PodH*S, 118*S,
                          HudSrgb(6, 8, 13, 0.88f), HudSrgb(6, 8, 13, 0.52f));

    // Bottom-Left Discreet Control Bar feathered strip
    if (Car->IsManualDrive() || Car->IsInteractiveAutoDrive())
    {
        if (Car->IsManualDrive() && View->IsGT3())
            Overlay.QuadH(26*S, (H - 80)*S, 212*S, 24*S, HudSrgb(6, 8, 13, 0.72f), HudSrgb(6, 8, 13, 0.16f));
        const float HintW = bSpectate ? 456.f : 340.f;
        Overlay.QuadH(26*S, (H - 52)*S, HintW*S, 26*S, HudSrgb(6, 8, 13, 0.72f), HudSrgb(6, 8, 13, 0.16f));
    }

    // Draw crisp Silverstone minimap vector onto the same overlay batch
    if (!Car->bStraight) Overlay.DrawMap(*Car, S, {(MapX + MapW*.5f)*S, (MapY + 62)*S});
    Canvas->DrawItem(Overlay.Mesh);

    // --- TOP-RIGHT: Minimalist Floating Minimap Chrome ---
    const float MapMid = MapX + MapW*.5f;
    // Delicate optical viewfinder ticks (zero heavy box outline)
    auto ViewTicks = [&](float X, float Y, float BW, float BH, float L)
    {
        Rect(X, Y, L, 1.5f, HudSpec);       Rect(X, Y, 1.5f, L, HudSpec);
        Rect(X+BW-L, Y, L, 1.5f, HudSpec);  Rect(X+BW-1.5f, Y, 1.5f, L, HudSpec);
        Rect(X, Y+BH-1.5f, L, 1.5f, HudLine); Rect(X, Y+BH-L, 1.5f, L, HudLine);
        Rect(X+BW-L, Y+BH-1.5f, L, 1.5f, HudLine); Rect(X+BW-1.5f, Y+BH-L, 1.5f, L, HudLine);
    };
    ViewTicks(MapX, MapY, MapW, MapH, 10.f);
    if (!Car->bStraight) Rect(MapX + 14, MapY + 122, MapW - 28, 1, HudLine);
    const float MapInfoY = Car->bStraight ? MapY + 20 : MapY + 136;
    Label(Car->bStraight ? TEXT("TEST STRAIGHT  ·  10 KM") : TEXT("SILVERSTONE  ·  5.891 KM"),
          MapMid, MapInfoY, 9.5f, White, TEXT("Bold"), true, 90);
    Label(FString(View->Vehicle().DisplayName).ToUpper(), MapMid, MapInfoY + 15, 8.5f, Mist, TEXT("Regular"), true, 90);
    MiniKey(MapMid - 54, MapInfoY + 30, 24, TEXT("F1"));
    Label(TEXT("SETTINGS"), MapMid + 14, MapInfoY + 30, 8.5f, Mist, TEXT("Bold"), true, 130);

    // --- TOP-LEFT: Broadcast Race Tower ---
    const FLinearColor ModeCol = View->bRecovering ? Amber : bSpectate ? Ice : Car->bAutoDrive ? Ice : HudVermilion;
    Rect(26, 22, 3, 76, ModeCol);
    Rect(29, 22, TowerW - 3.f, 1, HudSpec);
    const int32 FocusRank = bMultiCar ? Car->GetCarRank(View->GetDriverIdentity().CarIndex) : 1;
    const int32 TotalCars = FMath::Max(1, Car->GetRaceCarCount());
    Label(TEXT("POS"), 68, 34, 8.5f, HudDim, TEXT("Bold"), true, 160);
    Label(FString::FromInt(FocusRank), 56, 56, 28, White, TEXT("BoldItalic"));
    Label(FString::Printf(TEXT("/%d"), TotalCars), 78, 61, 12, Mist, TEXT("Light"));
    Rect(114, 32, 1, 38, HudLine);
    Label(TEXT("LAP"), 154, 34, 8.5f, HudDim, TEXT("Bold"), true, 160);
    Label(FString::FromInt(Lap.Count + 1), 154, 56, 24, White, TEXT("BoldItalic"));
    Rect(36, 76, TowerW - 20.f, 1, HudLine);
    Round(38, 85, 5, 5, 2.5f, View->bRecovering ? Amber : (bSpectate || Car->bAutoDrive) ? Ice : Mint);
    if (bMultiCar)
    {
        const auto& Id = View->GetDriverIdentity();
        const FString SubTag = View->bRecovering ? TEXT("RECOVERING")
            : (Id.Role == TourRace::ECarRole::Human ? TEXT("PLAYER")
               : FString::Printf(TEXT("%s · %s"), *Id.ShortCode, TourDrive::PersonalityShortTag(Id.Personality)));
        Label(SubTag, 50, 87.5f, 8.5f, View->bRecovering ? Amber : White, TEXT("Bold"), false, 90);
    }
    else
    {
        Label(View->bRecovering ? TEXT("RECOVERING") : Car->bAutoDrive ? TEXT("AI DRIVER") : TEXT("MANUAL DRIVE"),
              50, 87.5f, 8.5f, View->bRecovering ? Amber : Mist, TEXT("Bold"), false, 140);
    }

    float NextTowerY = 106.f;
    if (bMultiCar && !Car->GetStandings().IsEmpty())
    {
        const auto& Rows = Car->GetStandings();
        const float BoardTop = 102.f;
        Rect(26, BoardTop, TowerW, 1, HudLine);
        for (int32 R = 0; R < Rows.Num(); ++R)
        {
            const auto& Entry = Rows[R];
            const float RowY = BoardTop + 5.f + R * 24.f;
            const bool bWatched = (Entry.CarIndex == Car->GetFocusCarIndex());
            if (bWatched)
            {
                Rect(27, RowY, TowerW - 2.f, 22.f, HudSrgb(232, 54, 28, 0.22f));
                Rect(26, RowY, 3.f, 22.f, HudVermilion);
            }
            else
            {
                FLinearColor Swatch = Entry.Identity.AccentColor;
                Swatch.A = 1.f;
                Rect(28, RowY + 4.f, 3.f, 14.f, Swatch);
            }
            if (bSpectate)
            {
                const FName RowBox(*FString::Printf(TEXT("SpectateCar%d"), Entry.CarIndex));
                AddHitBox({26*S, RowY*S}, {TowerW*S, 22*S}, RowBox, true);
            }
            Label(FString::Printf(TEXT("P%d"), Entry.Rank), 44, RowY + 11.f, 9.5f, bWatched ? White : Mist, TEXT("Bold"), true, 60);
            const FString Tag = (Entry.Identity.Role == TourRace::ECarRole::Human)
                ? TEXT("PLAYER")
                : FString::Printf(TEXT("%s  %s"), *Entry.Identity.ShortCode,
                    Entry.Identity.Personality == TourDrive::EAIPersonality::ApexHunter ? TEXT("APEX")
                    : Entry.Identity.Personality == TourDrive::EAIPersonality::PrecisionPace ? TEXT("PREC") : TEXT("BAL"));
            Label(Tag, 62, RowY + 11.f, 9.5f, bWatched ? White : Mist, TEXT("Bold"), false, 50);
            const FString GapTxt = (Entry.Rank == 1)
                ? TEXT("LEADER")
                : (Entry.LapsBehind > 0
                    ? FString::Printf(TEXT("+%d LAP%s"), Entry.LapsBehind, Entry.LapsBehind == 1 ? TEXT("") : TEXT("S"))
                    : FString::Printf(TEXT("+%.2fs"), Entry.GapToLeaderS));
            LabelRight(GapTxt, 26 + TowerW - 10.f, RowY + 11.f, 9.f,
                Entry.Rank == 1 ? Mint : (bWatched ? White : HudDim), TEXT("Bold"), 30, true);
        }
        NextTowerY = BoardTop + Rows.Num() * 24.f + 16.f;
    }

    if (Car->bAutoDrive)
    {
        AddHitBox({30*S, NextTowerY*S}, {(TowerW - 4.f)*S, 38*S}, ExitButton, true);
        float MX = 0, MY = 0;
        const FHUDHitBox* Hit = (PlayerOwner && PlayerOwner->GetMousePosition(MX, MY))
            ? GetHitBoxAtCoordinates({MX, MY}, true) : nullptr;
        const bool Hover = Hit && Hit->GetName() == ExitButton;
        Rect(26, NextTowerY, TowerW, 34, Hover ? HudSrgb(180, 26, 30, 0.92f) : HudObsidian);
        Rect(26, NextTowerY, 3, 34, HudRed);
        Rect(29, NextTowerY, TowerW - 3.f, 1, Hover ? HudRed : HudLine);
        const float ExitLabelX = bSpectate ? 124.f : 90.f;
        Label(bSpectate ? TEXT("EXIT SPECTATE") : TEXT("EXIT AI"), ExitLabelX, NextTowerY + 17.f, 10.5f, White, TEXT("Bold"), true, 100);
        MiniKey(26 + TowerW - 44.f, NextTowerY + 17.f, 36, TEXT("ESC"));
    }

    // --- TOP-CENTER: Flagship Lap Timing Telemetry ---
    const bool bLapInvalid = !Lap.bValid && Lap.Elapsed > 0.;
    Rect(Mid - 120, 22, 240, 1, HudSpec);
    Label(ClockText(Lap.Elapsed), Mid, 44, 27, bLapInvalid ? Amber : White, TEXT("Bold"), true, 20, true);
    // Razor-thin glowing lap progress bar
    Rect(Mid - 130, 64, 260, 2.5f, HudSrgb(255, 255, 255, 0.14f));
    const float Prog = FMath::Clamp(float(Lap.Previous / Car->Route.Length), 0.f, 1.f);
    if (Prog > 0.002f)
    {
        const float PW = FMath::Max(3.f, 260 * Prog);
        Rect(Mid - 130, 64, PW, 2.5f, bLapInvalid ? Amber : Ice);
        Rect(Mid - 130 + PW - 2, 63, 2, 4.5f, White);
    }
    Label(TEXT("LAST"), Mid - 114, 83, 8.5f, HudDim, TEXT("Bold"), true, 140);
    Label(Lap.Last > 0 ? ClockText(Lap.Last) : TEXT("-:--.---"), Mid - 56, 83, 11.5f, White, TEXT("Regular"), true, 10, true);
    Rect(Mid, 77, 1, 12, HudLine);
    Label(TEXT("BEST"), Mid + 26, 83, 8.5f, HudDim, TEXT("Bold"), true, 140);
    Label(Lap.Best > 0 ? ClockText(Lap.Best) : TEXT("-:--.---"), Mid + 86, 83, 11.5f, White, TEXT("Regular"), true, 10, true);

    // Docked Sector + Live Delta Micro-Ribbon
    if (bLapInvalid || View->bWrongWay)
    {
        Rect(Mid - 68, 98, 136, 23, HudSrgb(168, 28, 22, 0.88f));
        Rect(Mid - 68, 98, 136, 1.5f, HudRed);
        Label(View->bWrongWay ? TEXT("WRONG WAY") : TEXT("LAP INVALID"), Mid, 110, 9.5f, White, TEXT("Bold"), true, 140);
    }
    else
    {
        const double Delta = Data.Delta.Get(0.);
        const FLinearColor DeltaCol = !Data.Delta ? Mist : Delta <= 0 ? Mint : HudRed;
        Rect(Mid - 54, 98, 108, 1.f, Data.Delta ? DeltaCol : HudLine);
        Label(FString::Printf(TEXT("S%d"), Data.Sector), Mid - 34, 110, 9.5f, Mist, TEXT("Bold"), true, 120);
        Rect(Mid - 16, 104, 1, 12, HudLine);
        Label(Data.Delta ? FString::Printf(TEXT("%+.3f"), Delta) : TEXT("--.---"),
              Mid + 20, 110, 11.5f, DeltaCol, TEXT("Bold"), true, 10, true);
    }

    // --- BOTTOM-CENTER: Flagship Motorsport Instrument Cluster ---
    const bool bAlertBrake = bDrawBottomCue && Cue.bBrake;
    const float Pulse = bAlertBrake ? (.78f + .22f * float(FMath::Sin(Lap.Elapsed * 24.))) : 1.f;

    // Corner / Brake Cue Ribbon hovering cleanly above the RPM deck
    if (bDrawBottomCue)
    {
        if (Cue.bBrake)
        {
            const float CueW = 296.f;
            Rect(Mid - CueW*.5f, PodTop - 30, CueW, 24, HudSrgb(218, 24, 34, 0.94f * Pulse));
            Rect(Mid - CueW*.5f, PodTop - 30, CueW, 2, White);
            // Crisp inverted BRAKE tag on left + corner target
            Rect(Mid - CueW*.5f + 4, PodTop - 26, 62, 16, White);
            Label(TEXT("BRAKE"), Mid - CueW*.5f + 35, PodTop - 18, 9.5f, HudSrgb(190, 16, 24), TEXT("Bold"), true, 120);
            const FString TargetTxt = FString::Printf(TEXT("T%02d %s   ·   %.0f KM/H"),
                Cue.Turn, Cue.bRight ? TEXT("R") : TEXT("L"), Cue.TargetKph);
            Label(TargetTxt, Mid + 32, PodTop - 18, 11.f, White, TEXT("Bold"), true, 70);
        }
        else
        {
            const float CueW = 276.f;
            Rect(Mid - CueW*.5f, PodTop - 28, CueW, 22, HudObsidian);
            Rect(Mid - CueW*.5f, PodTop - 28, CueW, 1, HudLine);
            Rect(Mid - CueW*.5f, PodTop - 28, 3, 22, Ice);
            const FString CueTxt = (Cue.MarginM > 0. && Car->Speed > Cue.TargetKph)
                ? FString::Printf(TEXT("T%02d %s   ·   %.0f KM/H   ·   %.0f M"),
                                  Cue.Turn, Cue.bRight ? TEXT("R") : TEXT("L"), Cue.TargetKph, Cue.MarginM)
                : FString::Printf(TEXT("T%02d %s   ·   %.0f KM/H"),
                                  Cue.Turn, Cue.bRight ? TEXT("R") : TEXT("L"), Cue.TargetKph);
            Label(CueTxt, Mid + 2, PodTop - 17, 10.f, Mist, TEXT("Bold"), true, 80);
        }
    }

    // Crisp top rim on the telemetry deck (pulses crimson during BRAKE alert)
    Rect(PodL + 42, PodTop, PodW - 84, bAlertBrake ? 2.f : 1.f,
         bAlertBrake ? HudSrgb(255, 48, 56, Pulse) : HudSpec);

    // 40-Segment Graduated Broadcast RPM Shift Strip (parabolic sweep, F1/GT3 color progression)
    const float Rev = FMath::Clamp(float(Data.Rpm / FMath::Max(1., Data.DisplayRedline)), 0.f, 1.f);
    const bool Flash = (Data.bLimiterActive || Rev > .955f) && FMath::Sin(Lap.Elapsed * 32.) > 0.;
    const float RevX0 = Mid - 140, RevBaseY = PodTop + 21;
    for (int32 I = 0; I < 40; ++I)
    {
        const float Frac = I / 39.f;
        const float SegH = 4.5f + 7.5f * Frac * Frac;
        const float SX = RevX0 + 7.f * I;
        const bool Lit = I < Rev * 40.f || Flash;
        const FLinearColor SegCol = Flash || I >= 35 ? HudRed
                                  : I >= 30 ? Amber
                                  : I >= 24 ? Ice
                                  : White;
        Rect(SX, RevBaseY - SegH, 5.0f, SegH, Lit ? SegCol : HudSrgb(220, 232, 250, 0.11f));
    }

    // Hero Center Readout: Unstretched Crisp Speed + Motorsport Gear Monolith
    const float CoreY = PodTop + 54;
    LabelRight(FString::FromInt(FMath::RoundToInt(View->Speed)), Mid + 2, CoreY - 3, 46, White, TEXT("Bold"), 0, true);
    LabelRight(TEXT("KM/H"), Mid + 1, CoreY + 25, 9.f, Mist, TEXT("Bold"), 170);

    // Hairline divider between Speed and Gear Monolith
    Rect(Mid + 16, PodTop + 29, 1, 52, HudLine);

    // Motorsport Gear Monolith (sleek dark carbon core + sharp bottom accent bar, no clunky rounded box)
    const float GearX = Mid + 28, GearW = 104;
    Rect(GearX, PodTop + 28, GearW, 56, Flash ? HudSrgb(190, 22, 30, 0.92f) : HudWell);
    Rect(GearX, PodTop + 82, GearW, 2.5f, Flash ? White : bAlertBrake ? HudRed : HudVermilion);
    const FString Gear = Data.Gear < 0 ? TEXT("R") : Data.Gear == 0 ? TEXT("N") :
        (View->bUltra && !View->IsGT3()) ? FString::Printf(TEXT("D%d"), Data.Gear) : FString::FromInt(Data.Gear);
    Label(Gear, GearX + GearW*.5f, CoreY - 8, View->bUltra && !View->IsGT3() ? 34 : 42, White, TEXT("BoldItalic"));
    const FString PowerText = View->IsGT3() ? FString::Printf(TEXT("%.0f KW"), View->Powertrain.DriveW * .001) :
        (View->bUltra ? FString::Printf(TEXT("%+.0f KW"), View->Powertrain.DCWatts * .001) : FString(TEXT("GEAR")));
    Label(PowerText, GearX + GearW*.5f, CoreY + 17, 9.f, Flash ? White : Mist, TEXT("Bold"), true, 90, true);

    // Integrated Bottom Micro-Telemetry & Sleek Assist Status Chips
    Rect(Mid - 140, PodTop + 89, 280, 1, HudLine);
    FString SubLine;
    FLinearColor SubCol = Mist;
    if (View->IsGT3())
    {
        SubLine = FString::Printf(TEXT("V10 5.2  ·  %.0f RPM  ·  6-SEQ"), Data.Rpm);
    }
    else if (View->bUltra)
    {
        SubLine = FString::Printf(TEXT("EV  ·  %.0f RPM  ·  SOC %.0f%%"),
                                  FMath::Max(View->Powertrain.Rpm[1], View->Powertrain.Rpm[2]),
                                  View->Battery.Soc * 100.);
    }

    // Collect active dynamic telemetry badges
    struct FChip { const TCHAR* Name; FLinearColor Col; };
    TArray<FChip, TInlineAllocator<6>> Chips;
    if (View->IsGT3())
    {
        if (Data.bLimiterActive) Chips.Add({TEXT("LIMIT"), HudRed});
        else if (Data.ShiftCut < .5) Chips.Add({TEXT("CUT"), Ice});
        else if (Data.ShiftBlip > .1) Chips.Add({TEXT("BLIP"), Amber});
        else if (Data.bOverRevProtected) Chips.Add({TEXT("OVR-REV"), Amber});
        if (Data.BrakeFadeMin < .95) Chips.Add({TEXT("FADE"), Amber});
    }
    else if (View->bUltra && Data.bBrakeWarning)
    {
        Chips.Add({TEXT("BRK HOT"), HudRed});
    }
    if (Data.bBrakeAbs) Chips.Add({TEXT("ABS"), Amber});
    if (Data.bAssistTc) Chips.Add({TEXT("TC"), Amber});
    if (Data.bAssistEsc) Chips.Add({TEXT("ESC"), Amber});
    if (Data.bWheelLocked) Chips.Add({TEXT("LOCK"), HudRed});

    if (Chips.IsEmpty())
    {
        if (!SubLine.IsEmpty()) Label(SubLine, Mid, PodTop + 99, 8.8f, SubCol, TEXT("Bold"), true, 80, true);
    }
    else
    {
        // Left-align powertrain summary and dock crisp micro-badges cleanly on right
        if (!SubLine.IsEmpty()) Label(SubLine, Mid - 138, PodTop + 99, 8.5f, SubCol, TEXT("Bold"), false, 50, true);
        float ChipX = Mid + 140;
        for (int32 C = Chips.Num() - 1; C >= 0; --C)
        {
            const float CW = FMath::Max(32.f, float(FCString::Strlen(Chips[C].Name)) * 7.2f + 12.f);
            ChipX -= CW;
            StatusChip(ChipX, PodTop + 99, Chips[C].Name, Chips[C].Col);
            ChipX -= 5.f;
        }
    }

    // Vertical hairline bay dividers
    Rect(Mid - 154, PodTop + 12, 1, PodH - 24, HudLine);
    Rect(Mid + 154, PodTop + 12, 1, PodH - 24, HudLine);

    // Flanking Precision Vertical Pedal Gauges (BRK left, THR right) with 25/50/75% micro-ticks
    auto Pedal = [&](float X, float Amount, FLinearColor Ink, const TCHAR* Name)
    {
        const float TopY = PodTop + 14, BarH = 70.f;
        Rect(X - 5, TopY, 10, BarH, HudWell);
        Rect(X - 5, TopY, 10, 1, HudLine);
        for (float T : {0.25f, 0.5f, 0.75f})
            Rect(X - 7, TopY + BarH * T, 2, 1, HudLine);
        const float FillH = (BarH - 2.f) * FMath::Clamp(Amount, 0.f, 1.f);
        if (FillH > 1.f)
        {
            Rect(X - 3.5f, TopY + BarH - 1.f - FillH, 7.f, FillH, Ink);
            Rect(X - 3.5f, TopY + BarH - 1.f - FillH, 7.f, 2.f, White);
        }
        Label(Name, X, PodTop + 97, 8.5f, Amount > .01f ? Ink : Mist, TEXT("Bold"), true, 120);
    };
    Pedal(Mid - 170, View->BrakeInput, HudRed, TEXT("BRK"));
    Pedal(Mid + 170, View->ThrottleInput, Ice, TEXT("THR"));

    // Left Wing: Minimalist 4-Wheel Tire Load & Thermal Matrix
    const float TiresX = Mid - 238, TiresY = PodTop + 49;
    Rect(TiresX - 15, TiresY - 15, 30, 1, HudLine);
    Rect(TiresX - 15, TiresY + 14, 30, 1, HudLine);
    Rect(TiresX - 0.5f, TiresY - 15, 1, 30, HudLine);
    for (int32 I = 0; I < 4; ++I)
    {
        const auto& Tire = Data.Tires[I];
        const float TX = TiresX + (I % 2 ? 16 : -16), TTop = TiresY + (I < 2 ? -27 : 3);
        const float Fill = 20.f * FMath::Clamp(float(Tire.Load * .72), 0.f, 1.f);
        const FLinearColor TCol = Tire.Heat < .55 ? FMath::Lerp(Ice, White, Tire.Heat / .55)
            : FMath::Lerp(White, HudRed, (Tire.Heat - .55) / .45);
        Round(TX - 5, TTop, 10, 22, 3, HudWell);
        Rect(TX - 4, TTop, 8, 1, HudLine);
        if (Fill > 1.f) Round(TX - 3.5f, TTop + 21 - Fill, 7, Fill, 2, TCol);
    }
    Label(TEXT("TIRES"), TiresX, PodTop + 97, 8.5f, Mist, TEXT("Bold"), true, 140);

    // Right Wing: Precision Lateral G & Steering Trace
    const float MeterX = Mid + 240, MeterY = PodTop + 56;
    Label(FString::Printf(TEXT("%.2f G"), FMath::Abs(Data.LateralG)),
          MeterX, PodTop + 31, 15.f, White, TEXT("Bold"), true, 20, true);
    Rect(MeterX - 44, MeterY, 88, 4, HudWell);
    Rect(MeterX - 0.5f, MeterY - 4, 1, 12, HudLine);
    const float Side = FMath::Clamp(float(Data.LateralG * 28.), -42.f, 42.f);
    if (FMath::Abs(Side) > .5f) Rect(MeterX + FMath::Min(0.f, Side), MeterY + 0.5f, FMath::Abs(Side), 3, Ice);
    const float SteerX = MeterX + FMath::Clamp(View->SteeringInput, -1.f, 1.f) * 42.f;
    Rect(SteerX - 1.5f, MeterY - 5, 3, 14, HudVermilion);
    Rect(SteerX - 0.5f, MeterY - 3, 1, 10, White);
    Label(TEXT("STEER"), MeterX, PodTop + 97, 8.5f, Mist, TEXT("Bold"), true, 140);

    // --- BOTTOM-LEFT: Ultra-Discreet Control Hints (<= 330px wide -> zero overlap at 16:10 or 720p) ---
    if (Car->IsManualDrive())
    {
        if (View->IsGT3())
        {
            Rect(26, H - 80, 2.5f, 24, HudLine);
            MiniKey(36, H - 68, 82, TEXT("SHIFT / CTRL"));
            Label(TEXT("Shift"), 140, H - 68, 9.5f, Mist, TEXT("Regular"));
            MiniKey(164, H - 68, 44, TEXT("LB/RB"));
        }
        Rect(26, H - 52, 2.5f, 26, HudLine);
        MiniKey(36, H - 39, 32, TEXT("RMB"));  Label(TEXT("Look"), 86, H - 39, 9.5f, Mist, TEXT("Regular"));
        MiniKey(108, H - 39, 16, TEXT("C"));   Label(TEXT("Rear"), 140, H - 39, 9.5f, Mist, TEXT("Regular"));
        MiniKey(162, H - 39, 26, TEXT("Q/E")); Label(TEXT("Side"), 204, H - 39, 9.5f, Mist, TEXT("Regular"));
        MiniKey(224, H - 39, 16, TEXT("V"));   Label(TEXT("View"), 256, H - 39, 9.5f, Mist, TEXT("Regular"));
        MiniKey(276, H - 39, 18, TEXT("M"));   Label(TEXT("Menu"), 312, H - 39, 9.5f, Mist, TEXT("Regular"));
    }
    else if (Car->IsInteractiveAutoDrive())
    {
        Rect(26, H - 52, 2.5f, 26, HudLine);
        if (bSpectate)
        {
            MiniKey(36, H - 39, 64, TEXT("TAB/[ ]")); Label(TEXT("Car"), 118, H - 39, 9.5f, Mist, TEXT("Regular"));
            MiniKey(140, H - 39, 26, TEXT("1-8"));    Label(TEXT("Pick"), 184, H - 39, 9.5f, Mist, TEXT("Regular"));
            MiniKey(208, H - 39, 32, TEXT("RMB"));    Label(TEXT("Look"), 260, H - 39, 9.5f, Mist, TEXT("Regular"));
            MiniKey(284, H - 39, 16, TEXT("V"));      Label(TEXT("View"), 316, H - 39, 9.5f, Mist, TEXT("Regular"));
            MiniKey(340, H - 39, 18, TEXT("M"));      Label(TEXT("Menu"), 376, H - 39, 9.5f, Mist, TEXT("Regular"));
        }
        else
        {
            MiniKey(36, H - 39, 76, TEXT("RMB DRAG")); Label(TEXT("Look"), 128, H - 39, 9.5f, Mist, TEXT("Regular"));
            MiniKey(154, H - 39, 16, TEXT("V"));       Label(TEXT("View"), 186, H - 39, 9.5f, Mist, TEXT("Regular"));
            MiniKey(214, H - 39, 18, TEXT("M"));       Label(TEXT("Menu"), 250, H - 39, 9.5f, Mist, TEXT("Regular"));
        }
    }
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourInstrumentChecks,"UnrealTour.Display.Telemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourInstrumentChecks::RunTest(const FString&)
{
    FTourTelemetry Data;
    Data.UpdateGear(-10.,0.f);
    TestEqual(TEXT("Reverse"),Data.Gear,-1);
    Data.UpdateGear(0.,0.f);
    TestEqual(TEXT("Neutral"),Data.Gear,0);
    Data.UpdateGear(240.,1.f);
    TestEqual(TEXT("Sixth gear"),Data.Gear,6);
    Data.UpdateGear(225.,0.f);
    TestEqual(TEXT("Hysteresis holds gear"),Data.Gear,6);
    Data.UpdateGear(274.99,1.f);
    TestEqual(TEXT("Below final upshift"),Data.Gear,6);
    Data.UpdateGear(275.,1.f);
    TestEqual(TEXT("Seventh begins at 275"),Data.Gear,7);
    Data.UpdateGear(350.,1.f);
    TestTrue(TEXT("Tach still below limiter at 350"),Data.Gear==7 && FMath::IsNearlyEqual(Data.Rpm,7863.,1.));
    Data.UpdateGear(245.,0.f);
    TestEqual(TEXT("Holds seventh at 245"),Data.Gear,7);
    Data.UpdateGear(244.99,0.f);
    TestEqual(TEXT("Returns to sixth below 245"),Data.Gear,6);
    TourDrive::FLap Lap;
    for (int I=1; I<=600; ++I)
    {
        Lap.Advance(.1,(I%600)*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
        if (I==599) TestFalse(TEXT("No reference until finish"),Data.Delta.IsSet());
    }
    for (int I=1; I<=250; ++I)
    {
        Lap.Advance(.095,I*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
    }
    TestEqual(TEXT("Second sector"),Data.Sector,2);
    TestTrue(TEXT("Delta resets at sector boundaries"),FMath::IsNearlyEqual(Data.Delta.Get(0.),-.36,.001));
    Lap.Advance(.1,125500.,300000.,false);
    Data.UpdateSplit(Lap,300000.);
    TestFalse(TEXT("Invalid lap suppresses split"),Data.Delta.IsSet());
    return true;
}
#endif
