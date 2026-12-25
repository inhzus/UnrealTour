#include "TourDisplay.h"
#include "TourDisplayMenu.h"
#include "TourMode.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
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
    const FLinearColor White(.98f,.99f,1), Mist(.74f,.83f,.92f);
    const FLinearColor HudShadow(.002f,.006f,.012f,.76f), HudLine(1,1,1,.32f);
    const FLinearColor Mint(.12f,1.f,.63f), HudRed(1.f,.045f,.03f), Amber(1.f,.48f,.055f);
    const FLinearColor Ice(.19f,.79f,1.f);

    FString ClockText(double Seconds)
    {
        const int32 Ms=FMath::RoundToInt32(Seconds*1000.);
        return FString::Printf(TEXT("%d:%02d.%03d"),Ms/60000,(Ms/1000)%60,Ms%1000);
    }

    // Batch the map and fades on the canvas white texture. Interpolate alpha
    // at the edges of the route instead of drawing overlapping line segments.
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

        void DrawMap(const ATourDriver& Car, double S, FVector2D Centre)
        {
            const auto& Road=Car.Route;
            const FVector2D Span=Road.Bounds.GetSize();
            const double Scale=FMath::Min(268./Span.X,142./Span.Y)*S;
            const auto Screen=[&](FVector2D P) {return Centre+(P-Road.Bounds.GetCenter())*Scale;};
            const int32 N=Road.Points.Num()-1;
            Mesh.TriangleList.Reserve(10*((N+4)/5)+12);
            const auto Normal=[&](int32 I)
            {
                const auto D=(Road.Points[(I+2)%N]-Road.Points[(I+N-2)%N]).GetSafeNormal();
                return FVector2D(-D.Y,D.X);
            };
            const double Radius=FMath::Max(1.45*S,.8);
            const FLinearColor Track(.96f,.98f,1.f,.92f);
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
                    Strip(Side*(Radius-.5),Side*(Radius+.5),Track,HudShadow);
                    Strip(Side*(Radius+.5),Side*(Radius+2.),HudShadow,FLinearColor::Transparent);
                }
                A=B;
                U=V;
            }
            for (int32 Bin : {FTourTelemetry::SplitOne,FTourTelemetry::SplitTwo})
            {
                const int32 K=FMath::RoundToInt(double(N)*Bin/FTourTelemetry::Bins);
                const FVector2D Mark=Screen(Road.Points[K]),Across=Normal(K)*5.*S;
                const FVector2D LineDir(Across.Y*.24,-Across.X*.24);
                Band(Mark-Across-LineDir,Mark+Across-LineDir,Mark+Across+LineDir,Mark-Across+LineDir,Ice,Ice);
            }
            // Start stripe runs across the local track normal.
            const FVector2D Along(U.Y,-U.X);
            for (int Side : {-1,1})
                Band(A-U*7.*S+Along*(Side*2.5*S),A-U*7.*S,A+U*7.*S,A+U*7.*S+Along*(Side*2.5*S),
                    Side<0 ? HudShadow : White, Side<0 ? HudShadow : White);
            const FVector2D P=Screen(FVector2D(Car.GetActorLocation()));
            const FVector2D D=FVector2D(Car.GetActorForwardVector()).GetSafeNormal();
            const FVector2D L(-D.Y,D.X);
            for (int Pass=0; Pass<2; ++Pass)
            {
                const FLinearColor Ink=Pass ? HudRed : HudShadow;
                const double R=(Pass ? 1. : 1.3)*S;
                for (int Side : {-1,1})
                    Triangle(P+D*12.*R,P-D*8.*R+L*(Side*8.*R),P-D*4.*R,Ink,Ink,Ink);
            }
        }
    };
}

void ATourDisplay::NotifyHitBoxClick(FName BoxName)
{
    Super::NotifyHitBoxClick(BoxName);
    if (HandleMenuHitBox(BoxName)) return;
    if (BoxName==ExitButton)
        if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
            Car->ExitAutoDrive(TEXT("button"));
}

namespace
{
    // Instrument drawings use the same logical coordinates and palette as the UI.
    void DrawInstrument(const TourMenu::FSurface& U,int Category)
    {
        using namespace TourMenu;
        constexpr float X=1354,Y=286;
        const Color Dim(.14f,.15f,.18f), Bright(.53f,.56f,.62f);
        for (int I=-8;I<=8;++I) U.Box(X+I*20,Y-100,1,200,Rule*.45f);
        for (int I=-5;I<=5;++I) U.Box(X-160,Y+I*20,320,1,Rule*.45f);
        auto Spoke=[&](float Angle,float A,float B,Color C,float Width=2)
        {
            const float Dx=FMath::Cos(Angle),Dy=FMath::Sin(Angle);
            U.Line(X+A*Dx,Y+A*Dy,X+B*Dx,Y+B*Dy,C,Width);
        };
        auto Ring=[&](float R,Color C,float Width=2,float Start=0,float Sweep=2*PI)
        {
            for (int I=0;I<80;++I)
            {
                const float A=Start+I*Sweep/80,B=A+Sweep/80;
                U.Line(X+R*FMath::Cos(A),Y+R*FMath::Sin(A),X+R*FMath::Cos(B),Y+R*FMath::Sin(B),C,Width);
            }
        };
        switch (TourSettings::ECategory(Category))
        {
        case TourSettings::ECategory::PhysicsBrakes:
            Ring(86,Bright); Ring(80,Dim); Ring(48,Dim); Ring(40,Bright); Ring(16,Accent,3);
            for (int I=0;I<30;++I)
            {
                Spoke(I*PI/15,55,59,Bright,4);
                Spoke((I+.4f)*PI/15,67,71,Bright,4);
                if (I%6==0) Spoke(I*PI/15,25,32,Accent,7);
            }
            Ring(77,Ink,44,-.74f,1.35f);
            Ring(77,Accent,35,-.72f,1.31f);
            Ring(76,Dim,4,-.56f,1.f);
            break;
        case TourSettings::ECategory::Driving:
            Ring(88,Bright,2,2.35f,4.72f);
            for (int I=0;I<=40;++I) Spoke(2.35f+I*.118f,I%4?70:58,81,I<32?Bright:Accent,4);
            Spoke(-.6f,-15,71,Accent,5);
            Ring(12,Paper,3);
            U.Text(TEXT("km/h"),X,Y+42,15,Paper,TEXT("BoldItalic"),true);
            break;
        case TourSettings::ECategory::CameraDisplay:
            for (int I:{-1,1}) for (int J:{-1,1})
            {
                U.Line(X+I*110,Y+J*72,X+I*75,Y+J*72,Accent,4);
                U.Line(X+I*110,Y+J*72,X+I*110,Y+J*40,Accent,4);
            }
            Ring(67,Bright); Ring(61,Dim,4);
            for (int I=0;I<6;++I)
            {
                const float A=I*PI/3;
                U.Line(X+60*FMath::Cos(A),Y+60*FMath::Sin(A),X+30*FMath::Cos(A+1.5f),Y+30*FMath::Sin(A+1.5f),Accent,3);
            }
            break;
        case TourSettings::ECategory::Audio:
            for (int I=-24;I<=24;++I)
            {
                const float H=4+(24-FMath::Abs(I))*3.6f*FMath::Abs(FMath::Cos(I*.39f)*FMath::Cos(I*.12f));
                U.Box(X+I*6-2,Y-H,4,H*2,FMath::Abs(I)<13?Accent:Bright);
            }
            break;
        case TourSettings::ECategory::Controls:
            Ring(80,Bright,12); Ring(25,Accent,4);
            for (float A:{-.2f,PI+.2f,PI/2}) Spoke(A,27,78,Bright,14);
            Spoke(-PI/2,73,87,Accent,10);
            break;
        default:
            for (int I=-1;I<=1;++I)
            {
                U.Box(X-102,Y+I*48-2,204,4,Bright);
                U.Pill(X+I*52-16,Y+I*48-16,32,32,Ink);
                U.Pill(X+I*52-11,Y+I*48-11,22,22,Accent);
            }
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
            if (Y<229) return;
            if (X>=60 && X<366 && Y<649) Category=int((Y-229)/70);
            if (X>=394 && X<1140 && Y<229+Pitch*Count) Row=int((Y-229)/Pitch);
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
    FSurface U(*this,*Canvas);
    const auto& Menu=Car.SettingsMenu;
    const auto Cat=ECategory(Menu.Category);
    const auto Rows=CategoryOptions(Cat);
    const FSettingsPointer Pointer(PlayerOwner,Rows.Num());
    const TCHAR* Bold=BoldFace;
    const TCHAR* Fast=DisplayFace;
    DrawRect(Color(.003f,.0035f,.005f,.74f),0,0,Canvas->SizeX,Canvas->SizeY);
    U.Brand();
    U.Text(TEXT("SETTINGS"),60,104,TitleSize,Paper,Fast);
    const Color State=Menu.bDirty?Accent:Paper;
    const float Badge=Menu.bDirty?237:128;
    U.Pill(1540-Badge,75,Badge,42,Ink);
    U.Pill(1560-Badge,91,10,10,State);
    U.Text(Menu.bDirty?TEXT("UNSAVED CHANGES"):TEXT("SAVED"),1549-Badge/2,96,14,State,Bold,true);

    U.Card(60,162,306,628);
    U.Text(TEXT("CATEGORIES"),82,197,CaptionSize,Soft,Bold);
    const float Target=229+Menu.Category*70;
    const bool Snap=FParse::Param(FCommandLine::Get(),TEXT("TourSettingsShot")) || GIsAutomationTesting;
    CategoryMarker=Snap || CategoryMarker<0 ? Target :
        FMath::FInterpTo(CategoryMarker,Target,GetWorld()->GetDeltaSeconds(),22.f);
    U.Round(69,CategoryMarker+14,4,38,2,Accent);
    for (int I=0;I<int(ECategory::Count);++I)
    {
        const float Y=229+I*70;
        const bool Active=I==Menu.Category;
        if (Active || Pointer.Category==I) U.Round(78,Y+3,278,60,9,Active?Selected:Hover);
        U.Text(FString::Printf(TEXT("%02d"),I+1),89,Y+33,14,Active?Accent:Soft,Fast);
        U.Text(CategoryName(ECategory(I)),126,Y+33,15,Active?Accent:Paper,Bold);
    }
    U.Box(82,668,260,1,Rule);
    U.Paragraph(Car.SettingsStatus.IsEmpty()?TEXT("Save changes in System before closing."):Car.SettingsStatus,
        82,700,260,14,Car.SettingsStatus.StartsWith(TEXT("Save failed"))?Warning:Menu.bDirty?Accent:Soft,4);

    const bool ShortList=Cat==ECategory::Driving || Cat==ECategory::Audio;
    U.Card(382,162,770,ShortList?81+75*Rows.Num():628);
    U.Text(CategoryName(Cat),406,196,SectionSize,Paper,Fast);
    U.Text(FString::Printf(TEXT("%02d  /  %02d"),Menu.Selection+1,Rows.Num()),1083,196,14,Soft,Bold,true);
    const float Pitch=Pointer.Pitch;
    for (int I=0;I<Rows.Num();++I)
    {
        const auto Id=Rows[I];
        const auto* Def=FindOption(Id);
        if (!Def) continue;
        const bool Active=Menu.Selection==I;
        const float Y=229+(I+.5f)*Pitch;
        const Color Fore=Active?Ink:Paper, Mark=Active?Ink:Accent;
        U.Round(394,Y-Pitch/2,746,Pitch-4,8,Active?Paper:Pointer.Row==I?Hover:Raised);
        U.Text(Def->Label,414,Y,LabelSize,Fore,Bold);
        const FString Value=ValueText(Menu.Draft,Id).Replace(TEXT(" (Default)"),TEXT(""));
        switch (Def->Kind)
        {
        case EOptionKind::Toggle:
        {
            const bool On=Value==TEXT("ON");
            U.Text(Value,1022,Y,14,Active?Ink:On?Accent:Soft,Bold,true);
            U.Pill(1058,Y-12,56,24,Active?Ink:On?Accent:Rule);
            U.Pill(On?1093:1061,Y-9,18,18,Active?Paper:On?Ink:Paper);
            break;
        }
        case EOptionKind::Choice:
            for (int J:{-1,1})
            {
                U.Line(955+J*159,Y,955+J*152,Y-7,Mark,2.5f);
                U.Line(955+J*159,Y,955+J*152,Y+7,Mark,2.5f);
            }
            U.Text(Value,955,Y,16,Fore,Bold,true);
            break;
        case EOptionKind::Action:
            U.Pill(957,Y-18,158,36,Ink);
            U.Text(TEXT("ENTER  /  A"),1036,Y,14,Accent,Bold,true);
            break;
        case EOptionKind::Slider:
        {
            const float F=FMath::Clamp((NumericValue(Menu.Draft,Id)-Def->Min)/(Def->Max-Def->Min),0.,1.);
            U.Box(771,Y-3,231,6,Active?Color(.42f,.44f,.47f):Rule);
            U.Box(771,Y-3,231*F,6,Mark);
            for (int J=1;J<10;++J) U.Box(771+23.1f*J,Y-3,2,6,Active?Paper:Ink);
            U.Pill(762+231*F,Y-9,18,18,Fore);
            U.Pill(1021,Y-16,102,32,Ink);
            U.Text(Value,1072,Y,15,Active?Accent:Paper,Bold,true);
            break;
        }
        }
    }
    if (Cat==ECategory::System || Cat==ECategory::Controls)
    {
        const bool Keys=Cat==ECategory::Controls;
        U.Text(Keys?TEXT("DRIVING CONTROLS"):TEXT("USER PROFILE"),410,501,15,Accent,Bold);
        const TCHAR* Bindings[][2]={
            {TEXT("Throttle / brake"),TEXT("W / S     or     RT / LT")},
            {TEXT("Steer"),TEXT("A / D     or     Left stick")},
            {TEXT("Look around"),TEXT("Right mouse drag     or     Right stick")},
            {TEXT("Rear view"),TEXT("C     or     R3 / X")},
            {TEXT("Reset car"),TEXT("R     or     Y")},
            {TEXT("Camera / advice / inspect"),TEXT("V / B / I")}};
        if (Keys)
        {
            for (int I=0;I<6;++I)
            {
                U.Text(Bindings[I][0],410,548+I*39,15,Soft);
                U.Text(Bindings[I][1],738,548+I*39,15,Paper);
            }
        }
        else
        {
            U.Paragraph(FriendlyPath(Car.SettingsPath),410,549,710,16,Paper,2);
            U.Paragraph(TEXT("Manual and AI drives load this profile at startup. Saved values override factory defaults. Launch flags take priority for that drive."),410,622,700,16,Soft);
            U.Paragraph(TEXT("Tests and benchmarks ignore saved settings unless you pass -TourUseUserSettings or specify a settings file."),410,718,700,15,Soft);
        }
    }
    U.Card(1168,162,372,628);
    U.Round(1180,174,348,224,10,Raised);
    DrawInstrument(U,Menu.Category);
    if (const auto* Def=FindOption(Menu.SelectedId()))
    {
        U.Text(TEXT("DETAILS"),1194,449,14,Accent,Bold);
        U.Paragraph(Def->Label,1194,494,320,21,Paper,2);
        U.Paragraph(Def->Description,1194,565,320,15,Soft);
        U.Box(1194,727,320,1,Rule);
        if (Def->Kind==EOptionKind::Slider)
        {
            auto Format=[&](double V){ return Def->bPercent?FString::Printf(TEXT("%.0f%%"),V*100):
                FString::SanitizeFloat(V,0)+TEXT(" ")+Def->Unit; };
            U.Text(Format(Def->Min)+TEXT("  -  ")+Format(Def->Max)+TEXT("    /    Step ")+Format(Def->Step),
                1194,757,13,Paper,Bold);
        }
        else if (Def->Kind!=EOptionKind::Action)
            U.Text(TEXT("Default    ")+ValueText(FTourSettings{},Menu.SelectedId()).Replace(TEXT(" (Default)"),TEXT("")),1194,757,14,Paper,Bold);
        else U.Text(TEXT("ENTER  /  A     Confirm"),1194,757,14,Paper,Bold);
    }

    DrawRect(Ink,0,U.Top+818*U.S,Canvas->SizeX,Canvas->SizeY);
    U.Hint(60,142,TEXT("Q E  /  LB RB"),TEXT("Category"));
    U.Hint(378,136,TEXT("W S  /  D-PAD"),TEXT("Select"));
    U.Hint(671,136,TEXT("A D  /  D-PAD"),TEXT("Adjust"));
    U.Hint(987,112,TEXT("ENTER  /  A"),TEXT("Activate"));
    if (Pointer.Exit) U.Round(1277,835,270,48,9,Hover);
    U.Hint(1284,98,TEXT("ESC  /  B"),TEXT("Discard & exit"));
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    const auto* Car=Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas) return;
    if (Car->SettingsMenu.bOpen)
    {
        DrawSettingsScreen(*Car);
        return;
    }
    CategoryMarker=-1.f;
    if (Car->IsInMenu()) { if (!Car->bMenuOverlay) DrawMainMenu(); return; }
    if (!Car->Settings.bHud || Car->bInspect || Car->Route.Length<=0.) return;
    const auto& Lap=Car->Lap;
    const auto& Data=Car->Instruments;
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    if (S<=0) return;
    const float W=Canvas->SizeX/S, H=Canvas->SizeY/S, Mid=W*.5f;
    auto Rect=[&](float X,float Y,float Width,float Height,FLinearColor Ink)
    {
        if (Width>0 && Height>0) DrawRect(Ink,X*S,Y*S,Width*S,Height*S);
    };
    auto Label=[&](const FString& Str,float X,float Y,float Size,FLinearColor Ink,
                   const TCHAR* Style=TEXT("Bold"),float Stretch=1.f)
    {
        const FSlateFontInfo Font(GEngine->GetLargeFont(),FMath::Max(6.f,FMath::RoundToFloat(Size*S*Stretch)),FName(Style));
        FCanvasTextStringViewItem Text(FVector2D(FMath::RoundToFloat(X*S),FMath::RoundToFloat(Y*S)),
            FStringView(Str),Font,Ink);
        Text.bCentreX=Text.bCentreY=true;
        Text.Scale.Y=1.f/Stretch;
        Text.EnableShadow(HudShadow,FVector2D(0,FMath::Max(1.f,S)));
        Canvas->DrawItem(Text);
    };
    FOverlay Overlay;
    const double Width=Canvas->SizeX, Height=Canvas->SizeY;
    Overlay.Band({0,0},{Width,0},{Width,190*S},{0,190*S},HudShadow,FLinearColor::Transparent);
    Overlay.Band({0,Height-164*S},{Width,Height-164*S},{Width,Height},{0,Height},FLinearColor::Transparent,HudShadow);
    if (!Car->bStraight) Overlay.DrawMap(*Car,S,{(W-170)*S,105*S});
    Canvas->DrawItem(Overlay.Mesh);

    Label(Car->bStraight ? TEXT("TEST STRAIGHT    /    10 KM") : TEXT("SILVERSTONE    /    5.891 KM"),W-170,197,11,White);
    Label(FString(Car->Vehicle().DisplayName).ToUpper(),W-170,214,10,Mist,TEXT("Regular"));
    Label(TEXT("F1   SETTINGS"),W-170,228,10,Mist,TEXT("Bold"));
    // The credits are also available on demand after the opening grid view.
    const bool ShowCredits=PlayerOwner && PlayerOwner->IsInputKeyDown(EKeys::K);
    if (ShowCredits || (Car->IsManualDrive() && Lap.Elapsed<12.))
    {
        // Leave space for the steering scale, which ends at Mid+350.
        constexpr float PanelWidth=414;
        const float Left=W-18-PanelWidth, X=Left+PanelWidth*.5f;
        Rect(Left,H-182,PanelWidth,156,FLinearColor(.005f,.012f,.024f,.80f));
        Rect(Left,H-182,3,156,Ice);
        Label(TEXT("MODEL CREDITS    /    CC BY 4.0    /    HOLD K TO VIEW"),X,H-166,11,Ice);
        Label(TEXT("Silverstone Circuit 2024 layout  /  Dave Love SketchFab"),X,H-143,11,White);
        Label(TEXT("sketchfab.com/models/bbaf4b12d5244c76998fd44f771fc0b3"),X,H-126,10,Mist,TEXT("Regular"));
        Label(TEXT("Resampled road, flat terrain, new materials and trees"),X,H-110,10,Mist,TEXT("Regular"));
        Rect(Left+16,H-97,PanelWidth-32,1,HudLine);
        const auto& Model = Car->Vehicle();
        Label(Model.CreditLine,X,H-82,11,White);
        Label(Model.SourceUrl,X,H-65,10,Mist,TEXT("Regular"));
        Label(Model.Adaptation,X,H-48,10,Mist,TEXT("Regular"));
    }

    // Position, lap and driver. Preserve the tested viewport hit target.
    Rect(36,33,3,44,Car->bAutoDrive ? Ice : White);
    Label(TEXT("1"),61,55,35,White,TEXT("BoldItalic"));
    Label(TEXT("POSITION"),122,42,10,Mist);
    Label(TEXT("/  1"),109,65,17,White,TEXT("Regular"));
    Rect(170,34,1,42,HudLine);
    Label(TEXT("LAP"),202,42,10,Mist);
    Label(FString::FromInt(Lap.Count+1),202,66,19,White,TEXT("BoldItalic"));
    Rect(36,87,192,24,FLinearColor(.01f,.02f,.035f,.5f));
    Rect(36,87,3,24,Car->bAutoDrive ? Ice : White);
    Label(Car->bRecovering ? TEXT("RECOVERING") : Car->bAutoDrive ? TEXT("AI DRIVER") : TEXT("MANUAL"),
        132,99,12,Car->bRecovering ? Amber : White,TEXT("BoldItalic"));
    if (Car->bAutoDrive)
    {
        AddHitBox({36*S,116*S},{192*S,46*S},ExitButton,true);
        float X=0,Y=0;
        const bool Hover=PlayerOwner->GetMousePosition(X,Y) && GetHitBoxAtCoordinates({X,Y},true);
        Rect(36,120,192,38,Hover ? FLinearColor(.8f,.04f,.02f,.85f) : FLinearColor(.012f,.016f,.023f,.64f));
        Rect(36,120,3,38,HudRed);
        Label(TEXT("EXIT"),98,139,14,White);
        Label(TEXT("[ Esc ]"),166,139,12,Mist);
    }

    // Corner braking cue moved to bottom-center GT7-style HUD strip below.

    // Running time and best-lap reference, with a signed live sector comparison.
    Label(ClockText(Lap.Elapsed),Mid,51,27,Lap.bValid ? White : Amber,TEXT("Regular"),1.14f);
    Rect(Mid-155,76,310,1,HudLine);
    Rect(Mid-155,76,310*Lap.Previous/Car->Route.Length,2,Lap.bValid ? Ice : Amber);
    Label(TEXT("LAST"),Mid-132,93,10,Mist);
    Label(Lap.Last>0 ? ClockText(Lap.Last) : TEXT("-:--.---"),Mid-58,93,13,White);
    Label(TEXT("BEST"),Mid+24,93,10,Mist);
    Label(Lap.Best>0 ? ClockText(Lap.Best) : TEXT("-:--.---"),Mid+99,93,13,White);
    if (!Lap.bValid || Car->bWrongWay)
        Label(Car->bWrongWay ? TEXT("WRONG WAY") : TEXT("LAP INVALID"),Mid,122,14,Amber);
    else
    {
        const double Delta=Data.Delta.Get(0.);
        Rect(Mid-61,109,122,26,FLinearColor(.005f,.012f,.024f,.5f));
        Label(FString::Printf(TEXT("S%d"),Data.Sector),Mid-40,122,12,Mist);
        Label(Data.Delta ? FString::Printf(TEXT("%+.3f"),Delta) : TEXT("--.---"),Mid+15,122,14,
            !Data.Delta ? Mist : Delta<=0 ? Mint : HudRed);
    }

    const float Y=H-75;
    // GT7-style bottom-center corner braking cue: compact graphite pill centered
    // above the telemetry/rev cluster; turns high-contrast red/amber with subtle
    // pulse when braking is needed.
    const auto& Cue=Car->Cue;
    const bool bDrawBottomCue=Car->bShowCue && Cue.Turn && !Car->bWrongWay && Car->IsManualDrive();
    if (bDrawBottomCue)
    {
        const float Pulse=Cue.bBrake ? (.78f+.22f*float(FMath::Sin(Lap.Elapsed*24.))) : 1.f;
        const FLinearColor Bg=Cue.bBrake
            ? FLinearColor(.78f*Pulse,.06f,.04f,.88f)
            : FLinearColor(.012f,.014f,.018f,.74f);
        const FLinearColor AccentBar=Cue.bBrake ? Amber : FLinearColor(.82f,.86f,.92f,.45f);
        Rect(Mid-146,Y-122,292,24,Bg);
        Rect(Mid-146,Y-122,292,2,AccentBar);
        const FString CueText=Cue.bBrake
            ? FString::Printf(TEXT("BRAKE   T%02d %s   %.0f KM/H"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L"),Cue.TargetKph)
            : (Cue.MarginM>0. && Car->Speed>Cue.TargetKph
                ? FString::Printf(TEXT("T%02d %s   %.0f KM/H   BRK %.0f M"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L"),Cue.TargetKph,Cue.MarginM)
                : FString::Printf(TEXT("T%02d %s   %.0f KM/H"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L"),Cue.TargetKph));
        Label(CueText,Mid,Y-109,12,Cue.bBrake ? White : Mist,Cue.bBrake ? TEXT("Bold") : TEXT("Regular"));
    }
    // Bottom cluster accent line shifts to braking red when cue warns.
    Rect(Mid-140,Y+46,280,2,bDrawBottomCue && Cue.bBrake ? HudRed : HudLine);
    // Keep physical motor telemetry separate from the seven-stage sound tach.
    if (Car->bUltra && !Car->IsGT3())
        Label(FString::Printf(TEXT("MOTOR  %.0f RPM     /     SOC  %.0f%%"),
            FMath::Max(Car->Powertrain.Rpm[1],Car->Powertrain.Rpm[2]),Car->Battery.Soc*100.),Mid,Y-65,11,Mist);
    else if (Car->IsGT3())
    {
        const FString ShiftTag=Data.bLimiterActive ? TEXT("   LIMIT") :
            (Data.ShiftCut<.5 ? TEXT("   CUT") :
            (Data.ShiftBlip>.1 ? TEXT("   BLIP") :
            (Data.bOverRevProtected ? TEXT("   OVR-REV") :
            (Data.ClutchEngagement<.85 ? TEXT("   CLUTCH") : TEXT("")))));
        Label(FString::Printf(TEXT("V10 5.2  /  %.0f RPM     /     6-SPEED SEQUENTIAL%s"),Data.Rpm,*ShiftTag),Mid,Y-65,11,
            Data.bLimiterActive ? HudRed : (Data.ShiftBlip>.1 || Data.bOverRevProtected ? Amber : Mist));
    }
    const float Rev=Data.Rpm/FMath::Max(1.,Data.DisplayRedline);
    const bool Flash=(Data.bLimiterActive || Rev>.955f) && FMath::Sin(Lap.Elapsed*32.)>0.;
    // A segmented rev strip lights progressively, with a full-width shift flash.
    for (int32 I=0; I<40; ++I)
    {
        const float X=Mid-140+7*I;
        const FLinearColor Ink=Flash || I>=37 ? HudRed : I>=31 ? Amber : White;
        Rect(X,Y-50,6,7,I<Rev*40 || Flash ? Ink : FLinearColor(1,1,1,.2f));
    }
    Label(FString::FromInt(FMath::RoundToInt(Car->Speed)),Mid-44,Y-4,45,White,TEXT("Regular"),1.16f);
    Label(TEXT("KM/H"),Mid-44,Y+33,11,Mist);
    Rect(Mid+30,Y-26,1,62,HudLine);
    const FString Gear=Data.Gear<0 ? TEXT("R") : Data.Gear==0 ? TEXT("N") :
        (Car->bUltra && !Car->IsGT3()) ? FString::Printf(TEXT("D%d"),Data.Gear) : FString::FromInt(Data.Gear);
    Label(Gear,Mid+83,Y-4,Car->bUltra ? 39 : 47,Flash ? HudRed : White,TEXT("BoldItalic"),1.12f);
    Label(Car->IsGT3() ? FString::Printf(TEXT("%.0f kW"),Car->Powertrain.DriveW*.001) :
        (Car->bUltra ? FString::Printf(TEXT("%+.0f kW"),Car->Powertrain.DCWatts*.001) : FString(TEXT("GEAR"))),Mid+83,Y+33,11,Mist);
    auto Pedal=[&](float X,float Amount,FLinearColor Ink,const TCHAR* Name)
    {
        Rect(X-8,Y-50,16,78,HudLine);
        Rect(X-6,Y-48,12,74,HudShadow);
        Rect(X-6,Y+26-74*Amount,12,74*Amount,Ink);
        for (int I=1; I<5; ++I) Rect(X-6,Y+26-14.8f*I,12,1,HudLine);
        Label(Name,X,Y+43,10,Amount>.01f ? Ink : Mist);
    };
    Pedal(Mid-174,Car->BrakeInput,HudRed,TEXT("BRK"));
    Pedal(Mid+174,Car->ThrottleInput,Ice,TEXT("THR"));
    if (Car->bUltra)
    {
        const FLinearColor BrakeInk=Data.bBrakeWarning ? HudRed : (Data.bBrakeAbs ? Amber : Mist);
        const FString Assist=Data.bBrakeAbs ? (Data.AbsMode==2 ? TEXT("  ABS") : TEXT("  ABS*")) :
            (Data.AbsMode==0 ? TEXT("  ABS OFF") : TEXT(""));
        Label(FString::Printf(TEXT("BRK %.0f/%.0f BAR   DISC %.0f C   PAD %.0f C   FLUID %.0f C   FADE %.0f%%%s%s%s%s%s%s%s"),
            Data.BrakePressureFrontBar,Data.BrakePressureRearBar,Data.BrakeDiscFrontC,Data.BrakePadFrontC,
            Data.BrakeFluidC,Data.BrakeFadeMin*100.,*Assist,
            Data.bBrakeAssist?TEXT("   ASSIST"):TEXT(""),
            Data.bAssistTc?TEXT("   TC"):TEXT(""),
            Data.bAssistEsc?TEXT("   ESC"):TEXT(""),
            FMath::Abs(Data.AssistVectorBias)>.02?TEXT("   TV"):TEXT(""),
            Data.bAssistLaunch?TEXT("   LAUNCH"):TEXT(""),
            Data.bWheelLocked?TEXT("   LOCK"):TEXT("")),Mid,Y-88,11,BrakeInk);
    }

    // FL / FR / RL / RR. Fill shows vertical load, hue tracks scrub.
    const float Tires=Mid-272;
    Rect(Tires-19,Y-23,38,2,HudLine);
    Rect(Tires-19,Y+12,38,2,HudLine);
    Rect(Tires-1,Y-23,2,36,HudLine);
    for (int32 I=0; I<4; ++I)
    {
        const auto& Tire=Data.Tires[I];
        const float X=Tires+(I%2 ? 19 : -19), Top=Y+(I<2 ? -35 : 0);
        const float Fill=22*FMath::Clamp(Tire.Load*.72,0.,1.);
        const FLinearColor Ink=Tire.Heat<.55 ? FMath::Lerp(Ice,White,Tire.Heat/.55)
            : FMath::Lerp(White,HudRed,(Tire.Heat-.55)/.45);
        Rect(X-7,Top,14,26,HudLine);
        Rect(X-5,Top+2,10,22,HudShadow);
        Rect(X-5,Top+24-Fill,10,Fill,Ink);
    }
    Label(TEXT("TIRES"),Tires,Y+43,10,Mist);

    if (Car->IsManualDrive())
    {
        // Compact two-row bottom-left control bar (<= 340 px wide) so it never
        // overlaps the bottom-center TIRES / BRK cluster at 16:10, 16:9 or 720p.
        if (Car->IsGT3())
        {
            Rect(36,H-86,260,26,FLinearColor(.005f,.012f,.024f,.56f));
            Label(TEXT("Shift/Ctrl / LB/RB"),124,H-73,11,Ice);
            Label(TEXT("Shift"),238,H-73,11,White,TEXT("Regular"));
        }
        Rect(36,H-54,352,28,FLinearColor(.005f,.012f,.024f,.56f));
        Label(TEXT("RMB"),62,H-40,11,Ice);
        Label(TEXT("Look"),98,H-40,11,White,TEXT("Regular"));
        Label(TEXT("C"),134,H-40,11,Ice);
        Label(TEXT("Rear"),162,H-40,11,White,TEXT("Regular"));
        Label(TEXT("Q/E"),202,H-40,11,Ice);
        Label(TEXT("Sides"),238,H-40,11,White,TEXT("Regular"));
        Label(TEXT("V"),274,H-40,11,Ice);
        Label(TEXT("View"),302,H-40,11,White,TEXT("Regular"));
        Label(TEXT("M"),336,H-40,11,Ice);
        Label(TEXT("Menu"),364,H-40,11,White,TEXT("Regular"));
    }
    else if (Car->IsInteractiveAutoDrive())
    {
        Rect(36,H-54,430,28,FLinearColor(.005f,.012f,.024f,.66f));
        Label(TEXT("Hold right mouse + drag"),134,H-40,11,Ice);
        Label(TEXT("Look"),248,H-40,11,White,TEXT("Regular"));
        Label(TEXT("V"),302,H-40,11,Ice);
        Label(TEXT("View"),342,H-40,11,White,TEXT("Regular"));
        Label(TEXT("M"),374,H-40,11,Ice);
        Label(TEXT("Menu"),398,H-40,11,White,TEXT("Regular"));
    }

    const float Meter=Mid+290;
    Label(FString::Printf(TEXT("%.2f G"),FMath::Abs(Data.LateralG)),Meter,Y-24,17,White,TEXT("Regular"));
    Rect(Meter-60,Y+6,120,2,HudLine);
    for (int I=-2; I<=2; ++I) Rect(Meter+I*30-1,Y+3,2,8,HudLine);
    const double Side=Data.LateralG*40.;
    Rect(Meter+FMath::Min(0.,Side),Y+5,FMath::Abs(Side),4,Ice);
    Rect(Meter+Car->SteeringInput*60-2,Y-1,4,16,White);
    Label(TEXT("STEER"),Meter,Y+43,10,Mist);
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
