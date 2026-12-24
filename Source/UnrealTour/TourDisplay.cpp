#include "TourDisplay.h"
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
    if (BoxName==ExitButton)
        if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
            Car->ExitAutoDrive(TEXT("button"));
}

void ATourDisplay::DrawSettingsScreen(const ATourDriver& Car)
{
    using namespace TourSettings;
    if (!Canvas || !GEngine) return;
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    if (S<=0) return;
    const float W=Canvas->SizeX/S, H=Canvas->SizeY/S;
    auto Rect=[&](float X,float Y,float Width,float Height,FLinearColor Ink)
    {
        if (Width>0 && Height>0) DrawRect(Ink,X*S,Y*S,Width*S,Height*S);
    };
    auto Text=[&](const FString& Str,float X,float Y,float Size,FLinearColor Ink,
                  const TCHAR* Style=TEXT("Regular"),bool bCentre=true)
    {
        const FSlateFontInfo Font(GEngine->GetLargeFont(),FMath::Max(6.f,FMath::RoundToFloat(Size*S)),FName(Style));
        FCanvasTextStringViewItem Item(FVector2D(FMath::RoundToFloat(X*S),FMath::RoundToFloat(Y*S)),
            FStringView(Str),Font,Ink);
        Item.bCentreX=bCentre;
        Item.bCentreY=true;
        Item.EnableShadow(HudShadow,FVector2D(0,FMath::Max(1.f,S*.5f)));
        Canvas->DrawItem(Item);
    };

    const FTourSettingsMenu& Menu=Car.SettingsMenu;
    const FTourSettings& Draft=Menu.Draft;
    // Full-screen scrim and framed panel in the project's 1600x900 logical space.
    Rect(0,0,W,H,FLinearColor(.002f,.005f,.010f,.78f));
    const float PX=72.f, PY=42.f, PW=1456.f, PH=792.f;
    Rect(PX,PY,PW,PH,FLinearColor(.008f,.014f,.024f,.96f));
    Rect(PX,PY,4,PH,Ice);
    Rect(PX+36,PY+78,PW-72,1,HudLine);
    Text(TEXT("SETTINGS"),PX+64,PY+40,32,White,TEXT("BoldItalic"),false);
    Text(FString::Printf(TEXT("UnrealTour  /  %s  /  F1 or START closes"),*FriendlyPath(Car.SettingsPath)),
        PX+372,PY+46,12,Mist,TEXT("Regular"),false);
    if (Menu.bDirty)
        Text(TEXT("UNSAVED CHANGES"),PX+PW-146,PY+42,12,Amber,TEXT("Bold"));
    else
        Text(TEXT("SAVED"),PX+PW-84,PY+42,12,Mist,TEXT("Bold"));

    // Category sidebar.
    const float SX=PX+28.f, SY=PY+104.f, SW=254.f;
    for (int32 I=0;I<int32(ECategory::Count);++I)
    {
        const float Y=SY+I*64.f;
        const bool bSel=Menu.Category==I;
        Rect(SX,Y,SW,52.f,bSel?FLinearColor(.075f,.19f,.30f,.96f):FLinearColor(.018f,.030f,.046f,.72f));
        if (bSel) Rect(SX,Y,4,52.f,Ice);
        Text(FString::Printf(TEXT("%02d"),I+1),SX+26,Y+26,11,bSel?Ice:Mist,TEXT("Bold"));
        Text(CategoryName(static_cast<ECategory>(I)),SX+46,Y+26,13,bSel?White:Mist,
            bSel?TEXT("Bold"):TEXT("Regular"),false);
    }
    Text(TEXT("Q / E  or  LB / RB"),SX+SW*.5f,SY+6*64.f+18,10,Mist,TEXT("Bold"));
    Text(TEXT("change category"),SX+SW*.5f,SY+6*64.f+36,10,Mist,TEXT("Regular"));

    // Option rows for the selected category.
    const float RX=PX+306.f, RY=PY+96.f, RW=PW-332.f;
    Text(CategoryName(static_cast<ECategory>(Menu.Category)),RX+8,RY,18,White,TEXT("BoldItalic"),false);
    Rect(RX,RY+24,RW,1,HudLine);
    const TArray<ESettingId> Rows=CategoryOptions(static_cast<ECategory>(Menu.Category));
    const float RowY0=RY+44.f, RowH=44.f, RowBox=40.f;
    for (int32 I=0;I<Rows.Num();++I)
    {
        const ESettingId Id=Rows[I];
        const FOptionDef* Def=FindOption(Id);
        if (!Def) continue;
        const float Y=RowY0+I*RowH;
        const bool bSel=Menu.Selection==I;
        Rect(RX,Y,RW,RowBox,bSel?FLinearColor(.065f,.16f,.26f,.94f):FLinearColor(.013f,.023f,.036f,.66f));
        if (bSel) Rect(RX,Y,3,RowBox,Ice);
        Text(Def->Label,RX+22,Y+RowBox*.5f,14,White,bSel?TEXT("Bold"):TEXT("Regular"),false);
        if (Def->Kind==EOptionKind::Action)
        {
            Text(TEXT("[ ENTER / A ]"),RX+RW-104,Y+RowBox*.5f,12,bSel?Amber:Ice,TEXT("Bold"));
        }
        else if (Def->Kind==EOptionKind::Toggle)
        {
            const bool bOn=ValueText(Draft,Id)==TEXT("ON");
            const float BX=RX+RW-184, BW=164, BH=24, BY=Y+(RowBox-BH)*.5f;
            Rect(BX,BY,BW,BH,bOn?FLinearColor(.04f,.20f,.16f,.95f):FLinearColor(.14f,.04f,.04f,.85f));
            Rect(BX,BY,BW,2,bOn?Mint:HudRed);
            Text(bOn?TEXT("ON"):TEXT("OFF"),BX+BW*.5f,Y+RowBox*.5f,12,bOn?Mint:Mist,TEXT("Bold"));
        }
        else if (Def->Kind==EOptionKind::Choice)
        {
            const float BX=RX+RW-304, BW=284, BH=26, BY=Y+(RowBox-BH)*.5f;
            Rect(BX,BY,BW,BH,FLinearColor(.02f,.035f,.055f,.92f));
            Text(TEXT("<"),BX+16,Y+RowBox*.5f,14,Ice,TEXT("Bold"));
            Text(TEXT(">"),BX+BW-16,Y+RowBox*.5f,14,Ice,TEXT("Bold"));
            Text(ValueText(Draft,Id),BX+BW*.5f,Y+RowBox*.5f,13,White,TEXT("Regular"));
        }
        else
        {
            const double Value=NumericValue(Draft,Id);
            const float Frac=float(FMath::Clamp((Value-Def->Min)/FMath::Max(1.e-9,Def->Max-Def->Min),0.,1.));
            const float TX=RX+540.f, TW=290.f, TY=Y+RowBox*.5f;
            Rect(TX,TY-2,TW,4,HudLine);
            Rect(TX,TY-2,TW*Frac,4,bSel?Ice:Mist);
            Rect(TX+FMath::Clamp(TW*Frac,0.f,TW)-3,TY-8,6,16,White);
            Text(ValueText(Draft,Id),RX+RW-66,Y+RowBox*.5f,13,bSel?White:Mist,TEXT("Bold"));
        }
    }

    const float DY=PY+PH-152.f;
    // Category-specific read-only information panels.
    const float InfoY=RowY0+Rows.Num()*RowH+8.f;
    const float InfoH=FMath::Max(0.f,DY-InfoY-12.f);
    if (Menu.Category==int32(ECategory::Controls) && InfoH>90.f)
    {
        Rect(RX,InfoY,RW,InfoH,FLinearColor(.006f,.012f,.020f,.76f));
        Rect(RX,InfoY,3,InfoH,Ice);
        Text(TEXT("CURRENT KEYBOARD & GAMEPAD BINDINGS"),RX+22,InfoY+24,12,Ice,TEXT("Bold"),false);
        const TCHAR* Lines[]={
            TEXT("MANUAL     W / S throttle & brake    A / D steer    V camera    B corner advice    R reset    I inspect"),
            TEXT("LOOK       Right mouse drag / RS    C or R3 look rear    Q / E glance    Arrow keys / RS orbit in inspect"),
            TEXT("GAMEPAD    RT / LT throttle & brake    Left stick steer    Y reset    X look rear    B look/rear"),
            TEXT("SETTINGS   F1 or Start open / close    LB / RB category    D-pad navigate    A / Enter toggle or apply"),
            TEXT("ASSISTS    Corner advice is toggled with B per drive; save its default here. Brake aid is opt-in."),
        };
        float Y=InfoY+52;
        for (const TCHAR* Line : Lines)
        {
            if (Y+12>InfoY+InfoH-8) break;
            Text(Line,RX+22,Y,11,White,TEXT("Regular"),false);
            Y+=26;
        }
    }
    else if (Menu.Category==int32(ECategory::System) && InfoH>90.f)
    {
        Rect(RX,InfoY,RW,InfoH,FLinearColor(.006f,.012f,.020f,.76f));
        Rect(RX,InfoY,3,InfoH,Ice);
        Text(TEXT("PERSISTENCE & PRECEDENCE"),RX+22,InfoY+24,12,Ice,TEXT("Bold"),false);
        const TCHAR* Lines[]={
            TEXT("CONFIG FILE   Saved/UserSettings.ini (per-user). Delete it or Reset Defaults + Save & Apply to restore."),
            TEXT("AUTO LOAD     Play.cmd and DriveAI.cmd load saved settings and apply them at startup."),
            TEXT("PRECEDENCE    Built-in defaults < saved UserSettings.ini < explicit command-line flags for that launch."),
            TEXT("CLI OVERRIDES -TourPhysicsCompat  -TourPhysicsMode=active|compat  -TourBrakeMode=<mode>  -TourBrakeAssist"),
            TEXT("              -TourNoBrakeAssist  -TourGripScale=0.6..1.0  -TourCap=<100..173>  -TourNoCue  -TourCue"),
            TEXT("              -windowed  -ResX=  -ResY=  -TourSettingsFile=<path>  -TourResetSettings"),
            TEXT("              -TourIgnoreUserSettings  -TourUseUserSettings"),
            TEXT("TESTS         Deterministic test/benchmark flags ignore saved settings; add -TourUseUserSettings to load."),
        };
        float Y=InfoY+52;
        for (const TCHAR* Line : Lines)
        {
            if (Y+12>InfoY+InfoH-8) break;
            Text(Line,RX+22,Y,11,White,TEXT("Regular"),false);
            Y+=25;
        }
    }

    // Description/status box.
    Rect(RX,DY,RW,132.f,FLinearColor(.006f,.012f,.020f,.84f));
    Rect(RX,DY,3,132.f,Ice);
    const ESettingId Selected=Menu.SelectedId();
    if (const FOptionDef* Def=FindOption(Selected))
    {
        Text(Def->Label,RX+22,DY+22,13,Ice,TEXT("Bold"),false);
        Text(Def->Description,RX+22,DY+50,12,White,TEXT("Regular"),false);
    }
    if (!Car.SettingsStatus.IsEmpty())
        Text(Car.SettingsStatus,RX+22,DY+84,12,
            Car.SettingsStatus.StartsWith(TEXT("Save failed"))?HudRed:Mint,TEXT("Bold"),false);
    else
        Text(TEXT("Changes are staged until Save & Apply. F1 / Esc / B closes without saving."),
            RX+22,DY+84,11,Mist,TEXT("Regular"),false);
    Text(TEXT("UP/DOWN or DPAD: Select     LEFT/RIGHT or DPAD: Adjust     ENTER / A: Toggle or Apply     Q/E or LB/RB: Category     F1/ESC or B: Close"),
        W*.5f,PY+PH+28.f,12,Mist,TEXT("Bold"));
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
    Label(TEXT("F1   SETTINGS"),W-170,215,10,Mist,TEXT("Bold"));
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
        Label(TEXT("Xiaomi SU7  /  Mona x Supercars  /  Inferred source"),X,H-82,11,White);
        Label(TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9"),X,H-65,10,Mist,TEXT("Regular"));
        Label(TEXT("SU7 Max with added wing, calipers, yellow paint and stripes"),X,H-48,10,Mist,TEXT("Regular"));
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

    const auto& Cue=Car->Cue;
    if (Car->bShowCue && Cue.Turn && !Car->bWrongWay && Car->IsManualDrive())
    {
        const FLinearColor Ink=Cue.bBrake ? HudRed : Ice;
        Rect(36,119,192,60,FLinearColor(.005f,.012f,.024f,.77f));
        Rect(36,119,3,60,Ink);
        Label(FString::Printf(TEXT("T%02d   %s"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L")),79,136,13,White);
        Label(FString::Printf(TEXT("%.0f KM/H"),Cue.TargetKph),167,136,14,White);
        Label(Cue.bBrake ? FString(TEXT("BRAKE")) : Cue.MarginM>0. && Car->Speed>Cue.TargetKph ?
            FString::Printf(TEXT("BRAKE IN %.0f M"),Cue.MarginM) : FString(TEXT("TARGET   /   B")),132,161,14,Ink);
    }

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
    // Keep physical motor telemetry separate from the seven-stage sound tach.
    if (Car->bUltra)
        Label(FString::Printf(TEXT("MOTOR  %.0f RPM     /     SOC  %.0f%%"),
            FMath::Max(Car->Powertrain.Rpm[1],Car->Powertrain.Rpm[2]),Car->Battery.Soc*100.),Mid,Y-65,11,Mist);
    const float Rev=Data.Rpm/FTourTelemetry::Redline;
    const bool Flash=Rev>.955f && FMath::Sin(Lap.Elapsed*32.)>0.;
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
        Car->bUltra ? FString::Printf(TEXT("D%d"),Data.Gear) : FString::FromInt(Data.Gear);
    Label(Gear,Mid+83,Y-4,Car->bUltra ? 39 : 47,Flash ? HudRed : White,TEXT("BoldItalic"),1.12f);
    Label(Car->bUltra ? FString::Printf(TEXT("%+.0f kW"),Car->Powertrain.DCWatts*.001) : FString(TEXT("GEAR")),Mid+83,Y+33,11,Mist);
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
        Label(FString::Printf(TEXT("BRK %.0f/%.0f BAR   DISC %.0f C   PAD %.0f C   FLUID %.0f C   FADE %.0f%%%s%s"),
            Data.BrakePressureFrontBar,Data.BrakePressureRearBar,Data.BrakeDiscFrontC,Data.BrakePadFrontC,
            Data.BrakeFluidC,Data.BrakeFadeMin*100.,Data.bBrakeAbs?TEXT("   ABS"):TEXT(""),
            Data.bBrakeAssist?TEXT("   ASSIST"):TEXT("")),Mid,Y-88,11,BrakeInk);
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
        Rect(36,H-54,429,28,FLinearColor(.005f,.012f,.024f,.56f));
        Label(TEXT("RMB drag / RS"),94,H-40,11,Ice);
        Label(TEXT("Look"),170,H-40,11,White,TEXT("Regular"));
        Label(TEXT("C / R3"),228,H-40,11,Ice);
        Label(TEXT("Rear"),275,H-40,11,White,TEXT("Regular"));
        Label(TEXT("Q / E"),327,H-40,11,Ice);
        Label(TEXT("Sides"),369,H-40,11,White,TEXT("Regular"));
        Label(TEXT("V"),414,H-40,11,Ice);
        Label(TEXT("View"),440,H-40,11,White,TEXT("Regular"));
    }
    else if (Car->IsInteractiveAutoDrive())
    {
        Rect(36,H-54,350,28,FLinearColor(.005f,.012f,.024f,.66f));
        Label(TEXT("Hold right mouse + drag"),134,H-40,11,Ice);
        Label(TEXT("Look"),248,H-40,11,White,TEXT("Regular"));
        Label(TEXT("V"),302,H-40,11,Ice);
        Label(TEXT("View"),342,H-40,11,White,TEXT("Regular"));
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
