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
    const FLinearColor White(.96f,.97f,.99f,1.f), Mist(.62f,.70f,.80f,1.f);
    const FLinearColor HudShadow(.002f,.004f,.009f,.72f), HudLine(.74f,.82f,.98f,.16f);
    const FLinearColor HudGlass(.006f,.009f,.015f,.78f), HudWell(.003f,.005f,.009f,.88f);
    const FLinearColor HudBorder(.74f,.82f,.98f,.15f), HudSpec(.88f,.93f,1.f,.26f);
    const FLinearColor Mint(.10f,.92f,.58f,1.f), HudRed(.98f,.14f,.12f,1.f), Amber(1.f,.44f,.075f,1.f);
    const FLinearColor Ice(.16f,.78f,1.f,1.f);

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
            const double Scale=FMath::Min(212./Span.X,112./Span.Y)*S;
            const auto Screen=[&](FVector2D P) {return Centre+(P-Road.Bounds.GetCenter())*Scale;};
            const int32 N=Road.Points.Num()-1;
            Mesh.TriangleList.Reserve(10*((N+4)/5)+12);
            const auto Normal=[&](int32 I)
            {
                const auto D=(Road.Points[(I+2)%N]-Road.Points[(I+N-2)%N]).GetSafeNormal();
                return FVector2D(-D.Y,D.X);
            };
            const double Radius=FMath::Max(1.4*S,.8);
            const FLinearColor Track(.94f,.96f,1.f,.92f);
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
                    Strip(Side*(Radius+.5),Side*(Radius+1.8),HudShadow,FLinearColor::Transparent);
                }
                A=B;
                U=V;
            }
            for (int32 Bin : {FTourTelemetry::SplitOne,FTourTelemetry::SplitTwo})
            {
                const int32 K=FMath::RoundToInt(double(N)*Bin/FTourTelemetry::Bins);
                const FVector2D Mark=Screen(Road.Points[K]),Across=Normal(K)*4.5*S;
                const FVector2D LineDir(Across.Y*.24,-Across.X*.24);
                Band(Mark-Across-LineDir,Mark+Across-LineDir,Mark+Across+LineDir,Mark-Across+LineDir,Ice,Ice);
            }
            // Start stripe runs across the local track normal.
            const FVector2D Along(U.Y,-U.X);
            for (int Side : {-1,1})
                Band(A-U*6.*S+Along*(Side*2.2*S),A-U*6.*S,A+U*6.*S,A+U*6.*S+Along*(Side*2.2*S),
                    Side<0 ? HudShadow : White, Side<0 ? HudShadow : White);
            const FVector2D P=Screen(FVector2D(Car.GetActorLocation()));
            const FVector2D D=FVector2D(Car.GetActorForwardVector()).GetSafeNormal();
            const FVector2D L(-D.Y,D.X);
            for (int Pass=0; Pass<2; ++Pass)
            {
                const FLinearColor Ink=Pass ? Amber : HudShadow;
                const double R=(Pass ? 1. : 1.35)*S;
                for (int Side : {-1,1})
                    Triangle(P+D*10.*R,P-D*7.*R+L*(Side*7.*R),P-D*3.5*R,Ink,Ink,Ink);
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
    // Precision technical schematic illustrations for the Settings inspector card.
    void DrawInstrument(const TourMenu::FSurface& U,int Category)
    {
        using namespace TourMenu;
        constexpr float X=1354, Y=286;
        const Color Grid(.14f,.18f,.26f,.30f), Axis(.28f,.34f,.46f,.55f);
        const Color Wire(.62f,.70f,.82f,.82f), WireDim(.30f,.36f,.46f,.65f);
        // Subtle technical reticle grid
        for (int I=-7;I<=7;++I) U.Box(X+I*22,Y-96,1,192,Grid);
        for (int I=-4;I<=4;++I) U.Box(X-154,Y+I*22,308,1,Grid);
        U.Box(X-154,Y,308,1,Axis*.5f);
        U.Box(X,Y-96,1,192,Axis*.5f);
        auto Spoke=[&](float Angle,float A,float B,Color C,float Width=1.5f)
        {
            const float Dx=FMath::Cos(Angle), Dy=FMath::Sin(Angle);
            U.Line(X+A*Dx,Y+A*Dy,X+B*Dx,Y+B*Dy,C,Width);
        };
        auto Ring=[&](float R,Color C,float Width=1.5f,float Start=0,float Sweep=2*PI,int Segs=72)
        {
            for (int I=0;I<Segs;++I)
            {
                const float A=Start+I*Sweep/Segs, B=A+Sweep/Segs;
                U.Line(X+R*FMath::Cos(A),Y+R*FMath::Sin(A),X+R*FMath::Cos(B),Y+R*FMath::Sin(B),C,Width);
            }
        };
        switch (TourSettings::ECategory(Category))
        {
        case TourSettings::ECategory::PhysicsBrakes:
            // Precision ventilated brake rotor + wireframe monoblock caliper
            Ring(82,Wire,1.8f); Ring(75,WireDim,1.2f); Ring(46,WireDim,1.4f); Ring(38,Wire,1.6f); Ring(15,Cyan,2.f);
            for (int I=0;I<24;++I)
            {
                const float A=I*PI/12.f;
                Spoke(A,52,58,WireDim,2.f);
                Spoke(A+.11f,63,69,Wire,2.f);
                if (I%4==0) Spoke(A,22,33,Accent,2.5f);
            }
            Ring(72,Accent,14,-.68f,1.22f,36);
            Ring(72,PanelDeep,9,-.64f,1.14f,36);
            Ring(85,AccentBright,2,-.72f,1.30f,36);
            Ring(59,Accent,1.5f,-.68f,1.22f,36);
            U.Text(TEXT("BRAKE TELEMETRY"),X,Y+94,10,Soft,BoldFace,true);
            break;
        case TourSettings::ECategory::Driving:
            // Modern motorsport tachometer arc
            Ring(82,WireDim,1.5f,2.35f,4.72f);
            Ring(76,Cyan,2.2f,2.35f,3.3f);
            Ring(76,Accent,2.6f,5.65f,1.42f);
            for (int I=0;I<=32;++I)
            {
                const float A=2.35f+I*(4.72f/32.f);
                Spoke(A,I%4?66:56,74,I<23?Wire:AccentBright,I%4?1.4f:2.2f);
            }
            Spoke(-.45f,-12,68,AccentBright,2.5f);
            Ring(9,Paper,2.f);
            U.Text(TEXT("KM/H"),X,Y+38,12,Soft,BoldFace,true);
            break;
        case TourSettings::ECategory::CameraDisplay:
            // Precision cinema framing reticle + optical iris
            for (int I:{-1,1}) for (int J:{-1,1})
            {
                U.Line(X+I*108,Y+J*68,X+I*78,Y+J*68,Cyan,2.2f);
                U.Line(X+I*108,Y+J*68,X+I*108,Y+J*42,Cyan,2.2f);
            }
            Ring(60,Wire,1.6f); Ring(52,WireDim,1.2f); Ring(20,Accent,1.6f);
            for (int I=0;I<6;++I)
            {
                const float A=I*PI/3.f;
                U.Line(X+52*FMath::Cos(A),Y+52*FMath::Sin(A),X+24*FMath::Cos(A+1.25f),Y+24*FMath::Sin(A+1.25f),Wire,1.6f);
            }
            U.Text(TEXT("OPTICS & VIEWPORT"),X,Y+94,10,Soft,BoldFace,true);
            break;
        case TourSettings::ECategory::Audio:
            // Precision spectrum analyzer bars
            for (int I=-20;I<=20;++I)
            {
                const float H=4+(20-FMath::Abs(I))*3.2f*FMath::Abs(FMath::Cos(I*.42f)*FMath::Cos(I*.14f));
                const Color Bar=FMath::Abs(I)<8?AccentBright:FMath::Abs(I)<14?Cyan:WireDim;
                U.Round(X+I*6.5f-1.5f,Y-H,3,H*2,1.5f,Bar);
            }
            U.Text(TEXT("ACOUSTIC MIX"),X,Y+94,10,Soft,BoldFace,true);
            break;
        case TourSettings::ECategory::Controls:
            // Motorsport GT wheel wireframe
            Ring(76,Wire,3.5f); Ring(68,WireDim,1.2f); Ring(22,Cyan,2.f);
            for (float A:{-.16f,PI+.16f,PI/2.f}) Spoke(A,24,70,Wire,4.f);
            Spoke(-PI/2.f,69,82,AccentBright,4.5f);
            U.Text(TEXT("STEERING INPUT"),X,Y+94,10,Soft,BoldFace,true);
            break;
        case TourSettings::ECategory::Credits:
            // Precision CC BY attribution emblem wireframe
            Ring(78,WireDim,1.4f); Ring(66,Cyan,1.8f,-.9f,4.5f); Ring(52,Wire,1.4f); Ring(36,Accent,2.f);
            for (int I=0;I<12;++I)
            {
                const float A=I*PI/6.f;
                Spoke(A,56,64,I%3==0?AccentBright:WireDim,I%3==0?2.2f:1.2f);
            }
            U.Text(TEXT("CC"),X,Y-4,22,Paper,DisplayFace,true);
            U.Text(TEXT("BY"),X,Y+18,11,AccentBright,BoldFace,true);
            U.Text(TEXT("ATTRIBUTIONS"),X,Y+94,10,Soft,BoldFace,true);
            break;
        default:
            // System profile matrix
            for (int I=-1;I<=1;++I)
            {
                U.Round(X-96,Y+I*40-2,192,4,2,WireDim);
                U.Round(X-96,Y+I*40-2,96+I*48,4,2,I==0?Cyan:Accent);
                U.RoundBorder(X+I*48-11,Y+I*40-11,22,22,11,PanelDeep,I==0?Cyan:AccentBright);
                U.Pill(X+I*48-4,Y+I*40-4,8,8,Paper);
            }
            U.Text(TEXT("PROFILE & STORAGE"),X,Y+94,10,Soft,BoldFace,true);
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
    FSurface U(*this,*Canvas);
    const auto& Menu=Car.SettingsMenu;
    const auto Cat=ECategory(Menu.Category);
    const auto Rows=CategoryOptions(Cat);
    const FSettingsPointer Pointer(PlayerOwner,Rows.Num());
    const TCHAR* Bold=BoldFace;
    const TCHAR* Fast=DisplayFace;

    // Frosted full-screen backdrop scrim
    DrawRect(Color(.003f,.005f,.010f,.78f),0,0,Canvas->SizeX,Canvas->SizeY);
    for (int I=0;I<22;++I)
    {
        const float A=1-I/22.f;
        const float BandH=(U.Top/U.S+170)/22;
        U.Box(-U.Left/U.S,-U.Top/U.S+I*BandH,Canvas->SizeX/U.S,BandH+.2f,Color(.002f,.003f,.007f,A*.72f));
    }
    U.Brand();
    U.Text(TEXT("SETTINGS"),60,104,TitleSize,Paper,Fast);
    U.Box(60,136,44,2.5f,Accent);
    U.Box(110,136,120,1,Edge);

    const Color State=Menu.bDirty?AccentBright:TourMenu::Mint;
    const float BadgeW=Menu.bDirty?226:124;
    U.Badge(1540-BadgeW,76,BadgeW,38,Menu.bDirty?TEXT("UNSAVED CHANGES"):TEXT("SAVED"),State,Menu.bDirty?AccentBright:Paper);

    // Left Column: Categories
    U.Card(60,162,306,628);
    U.Text(TEXT("CATEGORIES"),82,195,11,Soft,Bold);
    constexpr float CatTop=224.f, CatPitch=62.f;
    const float Target=CatTop+Menu.Category*CatPitch;
    const bool Snap=FParse::Param(FCommandLine::Get(),TEXT("TourSettingsShot")) || GIsAutomationTesting;
    CategoryMarker=Snap || CategoryMarker<0 ? Target :
        FMath::FInterpTo(CategoryMarker,Target,GetWorld()->GetDeltaSeconds(),22.f);
    U.Round(69,CategoryMarker+12,3.5f,34,1.75f,Accent);
    for (int I=0;I<int(ECategory::Count);++I)
    {
        const float Y=CatTop+I*CatPitch;
        const bool Active=I==Menu.Category;
        const bool Over=Pointer.Category==I;
        if (Active || Over)
            U.RoundBorder(78,Y+2,278,54,9,Active?ActiveGlass:Hover,Active?Color(1.f,.52f,.18f,.48f):Edge);
        if (Active)
            for (int K=0;K<6;++K) U.Box(80+K*18,Y+4,18,50,Color(1.f,.44f,.075f,.055f*(6-K)/6));
        U.Text(FString::Printf(TEXT("%02d"),I+1),92,Y+29,13,Active?AccentBright:Soft,Fast);
        U.Text(CategoryName(ECategory(I)),128,Y+29,14,Active?Paper:Soft,Bold);
    }
    U.Box(82,672,260,1,Rule);
    U.Paragraph(Car.SettingsStatus.IsEmpty()?TEXT("Save changes in System before closing."):Car.SettingsStatus,
        82,700,260,13,Car.SettingsStatus.StartsWith(TEXT("Save failed"))?Warning:Menu.bDirty?AccentBright:Soft,4);

    // Center Column: Options (or Dedicated Credits Showcase)
    const bool ShortList=Cat==ECategory::Driving || Cat==ECategory::Audio;
    U.Card(382,162,770,ShortList?81+75*Rows.Num():628);
    U.Text(CategoryName(Cat),406,196,SectionSize,Paper,Fast);
    if (Cat==ECategory::Credits)
    {
        U.RoundBorder(990,182,142,28,14,PanelDeep,Color(.16f,.78f,1.f,.45f));
        U.Text(TEXT("CC BY 4.0 / 3.0"),1061,196,11.5f,Cyan,Bold,true);

        struct FCreditCard { const TCHAR* Tag; const TCHAR* Title; const TCHAR* Author; const TCHAR* Source; const TCHAR* Note; Color AccentCol; };
        const FCreditCard Cards[]={
            {TEXT("CIRCUIT"), TEXT("Silverstone Circuit 2024 Layout"),
             TEXT("Dave Love SketchFab (@Tyler_Dave)   ·   CC BY 4.0"),
             TEXT("sketchfab.com/models/bbaf4b12d5244c76998fd44f771fc0b3"),
             TEXT("Resampled 5.891 km GP centerline, flattened driving plane, rebuilt materials, kerbs & FIA splits."),
             Cyan},
            {TEXT("VEHICLE  ·  GT3"), TEXT("Lamborghini Huracan GT3"),
             TEXT("toddeppe   ·   CC BY 4.0"),
             TEXT("sketchfab.com/models/96b91c8d81ba4152bb4c7e3c0e59a110"),
             TEXT("Iron Dames #83 livery, 2.65 m wheelbase normalization, PBR clear-coat remapping & GT3 profile."),
             AccentBright},
            {TEXT("VEHICLE  ·  EV"), TEXT("Xiaomi SU7 (Ultra Adaptation)"),
             TEXT("Mona x Supercars (inferred source)   ·   CC BY 4.0"),
             TEXT("sketchfab.com/models/ca2cda599f5341068c992c9f44551bf9"),
             TEXT("Simplified cabin, project PBR materials, Ultra carbon wing, calipers, yellow paint & twin stripes."),
             AccentBright},
            {TEXT("ENVIRONMENT"), TEXT("Parkland Trees & Trackside Props"),
             TEXT("evolveduk, sattorov-murodjon, massive-graphisme, ZiemniaQ, Miguel Teixeira, Loic, FrodoUndead"),
             TEXT("Sketchfab CC BY 4.0  (see CREDITS.md & Docs/TrackUpgrade/SketchfabAssets.md)"),
             TEXT("Beech & English oak Nanite trees, tyre walls, traffic cones, fire extinguishers & hay bales."),
             TourMenu::Mint},
            {TEXT("AUDIO  ·  V10"), TEXT("Lamborghini Huracan 5.2L V10 Engine & Exhaust"),
             TEXT("Auto-chippen.nl (chiptuning), FiExhaust (YouTube)   ·   CC BY 3.0"),
             TEXT("Wikimedia Commons  (see CREDITS.md & Tools/Audio/BuildAudioBank.py)"),
             TEXT("Extracted, pitch-stabilized multi-RPM seamless loops & shift/overrun transients for Huracan GT3."),
             Cyan}
        };
        for (int I=0;I<UE_ARRAY_COUNT(Cards);++I)
        {
            const float Y=224+I*111;
            U.RoundBorder(400,Y,734,104,10,PanelDeep,Edge);
            U.Round(406,Y+10,3.5f,84,1.75f,Cards[I].AccentCol);
            U.Text(Cards[I].Tag,422,Y+13,9.5f,Cards[I].AccentCol,Bold);
            U.Text(Cards[I].Title,422,Y+32,14.0f,Paper,DisplayFace);
            U.Text(Cards[I].Author,422,Y+53,11.0f,Paper,Bold);
            U.Text(Cards[I].Source,422,Y+72,10.5f,Cyan);
            U.Text(Cards[I].Note,422,Y+90,10.5f,Soft);
        }
    }
    else
    {
        U.RoundBorder(1046,182,86,28,14,PanelDeep,Edge);
        U.Text(FString::Printf(TEXT("%02d / %02d"),Menu.Selection+1,Rows.Num()),1089,196,12,Soft,Bold,true);
    }

    const float Pitch=Pointer.Pitch;
    for (int I=0;I<Rows.Num();++I)
    {
        const auto Id=Rows[I];
        const auto* Def=FindOption(Id);
        if (!Def) continue;
        const bool Active=Menu.Selection==I;
        const float Y=229+(I+.5f)*Pitch;
        const bool Over=Pointer.Row==I;
        U.Row(394,Y-Pitch/2+2,746,Pitch-6,9,Active,Over,false);
        U.Text(Def->Label,416,Y,LabelSize,Paper,Bold);
        const FString Value=ValueText(Menu.Draft,Id).Replace(TEXT(" (Default)"),TEXT(""));
        switch (Def->Kind)
        {
        case EOptionKind::Toggle:
        {
            const bool On=Value==TEXT("ON");
            U.Text(Value,1022,Y,12,On?AccentBright:Soft,Bold,true);
            U.RoundBorder(1058,Y-12,56,24,12,On?Color(.32f,.14f,.03f,.95f):PanelDeep,On?AccentBright:Edge);
            if (On) U.Pill(1060,Y-10,52,20,Accent);
            U.Pill(On?1093:1062,Y-8.5f,17,17,Paper);
            break;
        }
        case EOptionKind::Choice:
            U.RoundBorder(814,Y-16,282,32,8,PanelDeep,Active?Color(1.f,.52f,.18f,.45f):Edge);
            for (int J:{-1,1})
            {
                U.Line(955+J*126,Y,955+J*120,Y-5.5f,Active?AccentBright:Soft,2.f);
                U.Line(955+J*126,Y,955+J*120,Y+5.5f,Active?AccentBright:Soft,2.f);
            }
            U.Text(Value,955,Y,15,Paper,Bold,true);
            break;
        case EOptionKind::Action:
            U.RoundBorder(957,Y-17,158,34,8,Active?Accent:PanelDeep,Active?AccentBright:Edge);
            U.Text(TEXT("ENTER  /  A"),1036,Y,12,Active?Ink:AccentBright,Bold,true);
            break;
        case EOptionKind::Slider:
        {
            const float F=FMath::Clamp((NumericValue(Menu.Draft,Id)-Def->Min)/(Def->Max-Def->Min),0.,1.);
            U.Round(771,Y-3,231,6,3,PanelDeep);
            U.RoundBorder(771,Y-3,231,6,3,Color(.04f,.05f,.08f,.95f),Edge);
            if (F>0.005f) U.Round(771,Y-3,FMath::Max(6.f,231*F),6,3,Active?AccentBright:Accent);
            // Precision thumb
            U.RoundBorder(763+231*F,Y-8,16,16,8,PanelDeep,Active?AccentBright:Paper);
            U.Pill(767+231*F,Y-4,8,8,Paper);
            // Value pill
            U.RoundBorder(1021,Y-15,102,30,8,PanelDeep,Active?Color(1.f,.52f,.18f,.48f):Edge);
            U.Text(Value,1072,Y,14,Active?AccentBright:Paper,Bold,true);
            break;
        }
        }
    }
    if (Cat==ECategory::System || Cat==ECategory::Controls)
    {
        const bool Keys=Cat==ECategory::Controls;
        U.Box(406,472,720,1,Rule);
        U.Text(Keys?TEXT("DRIVING CONTROLS"):TEXT("USER PROFILE"),410,501,12,AccentBright,Bold);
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
                if (I>0) U.Box(410,528+I*39,710,1,Color(.13f,.16f,.22f,.35f));
                U.Text(Bindings[I][0],410,548+I*39,14,Soft);
                U.Text(Bindings[I][1],738,548+I*39,14,Paper,Bold);
            }
        }
        else
        {
            U.Paragraph(FriendlyPath(Car.SettingsPath),410,549,710,15,Paper,2);
            U.Paragraph(TEXT("Manual and AI drives load this profile at startup. Saved values override factory defaults. Launch flags take priority for that drive."),410,622,700,14,Soft);
            U.Paragraph(TEXT("Tests and benchmarks ignore saved settings unless you pass -TourUseUserSettings or specify a settings file."),410,712,700,14,Soft);
        }
    }

    // Right Column: Technical Inspector Card
    U.Card(1168,162,372,628);
    U.RoundBorder(1180,174,348,224,10,PanelDeep,Edge);
    DrawInstrument(U,Menu.Category);
    if (Cat==ECategory::Credits)
    {
        U.Text(TEXT("LICENSING"),1194,440,11,AccentBright,Bold);
        U.Paragraph(TEXT("Open Asset Credits"),1194,478,320,20,Paper,2);
        U.Paragraph(TEXT("Third-party 3D circuits, vehicles, trees, props, and V10 engine audio are credited under CC BY 4.0 and CC BY 3.0. No endorsement by authors, circuits, or teams is implied."),1194,540,320,14,Soft,6);
        U.Box(1194,724,320,1,Rule);
        U.Text(TEXT("FULL RECORD"),1194,755,11,Soft,Bold);
        U.Text(TEXT("CREDITS.md"),1304,755,13,Paper,Bold);
    }
    else if (const auto* Def=FindOption(Menu.SelectedId()))
    {
        U.Text(TEXT("DETAILS"),1194,440,11,AccentBright,Bold);
        U.Paragraph(Def->Label,1194,478,320,20,Paper,2);
        U.Paragraph(Def->Description,1194,548,320,14,Soft);
        U.Box(1194,724,320,1,Rule);
        if (Def->Kind==EOptionKind::Slider)
        {
            auto Format=[&](double V){ return Def->bPercent?FString::Printf(TEXT("%.0f%%"),V*100):
                FString::SanitizeFloat(V,0)+TEXT(" ")+Def->Unit; };
            U.Text(Format(Def->Min)+TEXT("  -  ")+Format(Def->Max)+TEXT("    /    Step ")+Format(Def->Step),
                1194,755,12,Paper,Bold);
        }
        else if (Def->Kind!=EOptionKind::Action)
        {
            U.Text(TEXT("DEFAULT"),1194,755,11,Soft,Bold);
            U.Text(ValueText(FTourSettings{},Menu.SelectedId()).Replace(TEXT(" (Default)"),TEXT("")),1272,755,13,Paper,Bold);
        }
        else U.Text(TEXT("ENTER  /  A     Confirm"),1194,755,13,AccentBright,Bold);
    }

    U.Footer();
    U.Hint(60,142,TEXT("Q E  /  LB RB"),TEXT("Category"));
    U.Hint(378,136,TEXT("W S  /  D-PAD"),TEXT("Select"));
    U.Hint(671,136,TEXT("A D  /  D-PAD"),TEXT("Adjust"));
    U.Hint(987,112,TEXT("ENTER  /  A"),TEXT("Activate"));
    if (Pointer.Exit) U.RoundBorder(1277,835,270,48,9,Hover,EdgeBright);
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
        if (Width>0 && Height>0) DrawRect(Ink,X*S,Y*S,Width*S,FMath::Max(1.f,Height*S));
    };
    auto Round=[&](float X,float Y,float Width,float Height,float Radius,FLinearColor Ink)
    {
        if (Width<=0 || Height<=0) return;
        const float R=FMath::Min(Radius,FMath::Min(Width,Height)*.5f);
        const int N=FMath::Max(1,FMath::RoundToInt(S*R));
        const float Y0=FMath::RoundToFloat(Y*S), Y1=FMath::RoundToFloat((Y+Height)*S);
        if (Y1-Y0-2*N>0) DrawRect(Ink,X*S,Y0+N,Width*S,Y1-Y0-2*N);
        for (int I=0;I<N;++I)
        {
            const float T=(I+.5f)/N-1;
            const float D=N*(1-FMath::Sqrt(FMath::Max(0.f,1-T*T)));
            DrawRect(Ink,X*S+D,Y0+I,Width*S-D*2,1);
            DrawRect(Ink,X*S+D,Y1-I-1,Width*S-D*2,1);
        }
    };
    auto GlassCard=[&](float X,float Y,float Width,float Height,float Radius=10.f,
                       FLinearColor Fill=HudGlass,FLinearColor Border=HudBorder)
    {
        Round(X,Y+2,Width,Height,Radius,FLinearColor(.001f,.002f,.004f,.30f));
        Round(X,Y,Width,Height,Radius,Border);
        Round(X+1,Y+1,Width-2,Height-2,FMath::Max(1.f,Radius-1),Fill);
        Rect(X+Radius,Y,Width-Radius*2,1,HudSpec);
    };
    auto Label=[&](const FString& Str,float X,float Y,float Size,FLinearColor Ink,
                   const TCHAR* Style=TEXT("Bold"),float Stretch=1.f,bool bCenterX=true)
    {
        const FSlateFontInfo Font(GEngine->GetLargeFont(),FMath::Max(6.f,FMath::RoundToFloat(Size*S*Stretch)),FName(Style));
        FCanvasTextStringViewItem Text(FVector2D(FMath::RoundToFloat(X*S),FMath::RoundToFloat(Y*S)),
            FStringView(Str),Font,Ink);
        Text.bCentreX=bCenterX;
        Text.bCentreY=true;
        Text.Scale.Y=1.f/Stretch;
        Text.EnableShadow(HudShadow,FVector2D(0,FMath::Max(1.f,S)));
        Canvas->DrawItem(Text);
    };
    auto MiniKey=[&](float X,float Y,float Width,const TCHAR* KeyText)
    {
        Round(X,Y-9,Width,18,4,HudBorder);
        Round(X+1,Y-8,Width-2,16,3,HudWell);
        Label(KeyText,X+Width*.5f,Y,9.5f,Ice,TEXT("Bold"));
    };

    // Subtle top and bottom edge vignettes for crisp HUD legibility
    FOverlay Overlay;
    const double Width=Canvas->SizeX, Height=Canvas->SizeY;
    Overlay.Band({0,0},{Width,0},{Width,148*S},{0,148*S},FLinearColor(.002f,.004f,.009f,.52f),FLinearColor::Transparent);
    Overlay.Band({0,Height-150*S},{Width,Height-150*S},{Width,Height},{0,Height},FLinearColor::Transparent,FLinearColor(.002f,.004f,.009f,.64f));

    // Top-right minimap glass card drawn BEFORE Overlay.Mesh so track lines render cleanly on top
    const float MapW=248, MapH=Car->bStraight?74:188;
    const float MapX=W-28-MapW, MapY=24;
    GlassCard(MapX,MapY,MapW,MapH,11);
    if (!Car->bStraight) Overlay.DrawMap(*Car,S,{(MapX+MapW*.5f)*S,(MapY+66)*S});
    Canvas->DrawItem(Overlay.Mesh);

    const float MapMid=MapX+MapW*.5f;
    if (!Car->bStraight) Rect(MapX+16,MapY+132,MapW-32,1,HudLine);
    const float MapInfoY=Car->bStraight?MapY+24:MapY+146;
    Label(Car->bStraight ? TEXT("TEST STRAIGHT  ·  10 KM") : TEXT("SILVERSTONE  ·  5.891 KM"),MapMid,MapInfoY,10,White);
    Label(FString(Car->Vehicle().DisplayName).ToUpper(),MapMid,MapInfoY+16,9,Mist,TEXT("Regular"));
    MiniKey(MapMid-56,MapInfoY+32,26,TEXT("F1"));
    Label(TEXT("SETTINGS"),MapMid+14,MapInfoY+32,9.5f,Mist,TEXT("Bold"));

    // Top-Left: Compact Race Status & Mode Card
    GlassCard(28,24,208,86,11);
    Round(36,34,3.5f,40,1.75f,Car->bAutoDrive ? Ice : Amber);
    Label(TEXT("POS"),70,38,9,Mist);
    Label(TEXT("1"),59,59,28,White,TEXT("BoldItalic"));
    Label(TEXT("/ 1"),84,63,13,Mist,TEXT("Regular"));
    Rect(120,34,1,40,HudLine);
    Label(TEXT("LAP"),158,38,9,Mist);
    Label(FString::FromInt(Lap.Count+1),158,59,22,White,TEXT("BoldItalic"));
    Rect(38,81,188,1,HudLine);
    Round(40,91,6,6,3,Car->bRecovering ? Amber : Car->bAutoDrive ? Ice : Mint);
    Label(Car->bRecovering ? TEXT("RECOVERING") : Car->bAutoDrive ? TEXT("AI DRIVER") : TEXT("MANUAL DRIVE"),
        54,94,10,Car->bRecovering ? Amber : White,TEXT("Bold"),1.f,false);

    if (Car->bAutoDrive)
    {
        AddHitBox({36*S,116*S},{192*S,46*S},ExitButton,true);
        float MX=0,MY=0;
        const bool Hover=PlayerOwner && PlayerOwner->GetMousePosition(MX,MY) && GetHitBoxAtCoordinates({MX,MY},true);
        GlassCard(28,118,208,38,9,Hover ? FLinearColor(.65f,.08f,.05f,.92f) : HudGlass,
            Hover ? HudRed : FLinearColor(.98f,.18f,.14f,.45f));
        Round(36,126,3,22,1.5f,HudRed);
        Label(TEXT("EXIT AI"),96,137,12,White);
        MiniKey(158,137,42,TEXT("ESC"));
    }

    // Top-Center: Motorsport Lap Timing Capsule
    GlassCard(Mid-162,24,324,84,12);
    Label(ClockText(Lap.Elapsed),Mid,48,26,Lap.bValid ? White : Amber,TEXT("Regular"),1.12f);
    // Progress track
    Round(Mid-136,70,272,3,1.5f,HudWell);
    const float Prog=FMath::Clamp(float(Lap.Previous/Car->Route.Length),0.f,1.f);
    if (Prog>0.002f) Round(Mid-136,70,FMath::Max(4.f,272*Prog),3,1.5f,Lap.bValid ? Ice : Amber);
    Label(TEXT("LAST"),Mid-118,89,9.5f,Mist);
    Label(Lap.Last>0 ? ClockText(Lap.Last) : TEXT("-:--.---"),Mid-58,89,12,White);
    Rect(Mid,82,1,14,HudLine);
    Label(TEXT("BEST"),Mid+24,89,9.5f,Mist);
    Label(Lap.Best>0 ? ClockText(Lap.Best) : TEXT("-:--.---"),Mid+88,89,12,White);

    if (!Lap.bValid || Car->bWrongWay)
    {
        GlassCard(Mid-76,114,152,24,12,FLinearColor(.26f,.10f,.02f,.88f),Amber);
        Label(Car->bWrongWay ? TEXT("WRONG WAY") : TEXT("LAP INVALID"),Mid,126,11,Amber);
    }
    else
    {
        const double Delta=Data.Delta.Get(0.);
        const FLinearColor DeltaCol=!Data.Delta ? Mist : Delta<=0 ? Mint : HudRed;
        GlassCard(Mid-64,114,128,24,12,HudGlass,!Data.Delta ? HudBorder : DeltaCol*.55f);
        Label(FString::Printf(TEXT("S%d"),Data.Sector),Mid-38,126,10.5f,Mist);
        Rect(Mid-20,119,1,14,HudLine);
        Label(Data.Delta ? FString::Printf(TEXT("%+.3f"),Delta) : TEXT("--.---"),Mid+16,126,12,DeltaCol);
    }

    // Bottom-Center: GT7-Inspired Glass Cockpit Telemetry Pod
    // Compact vertical footprint (H-134 .. H-20) stays cleanly below the car's rear bumper.
    const float PodTop=H-134, PodH=114, PodW=612, PodL=Mid-PodW*.5f;
    const auto& Cue=Car->Cue;
    const bool bDrawBottomCue=Car->bShowCue && Cue.Turn && !Car->bWrongWay && Car->IsManualDrive();
    if (bDrawBottomCue)
    {
        const float Pulse=Cue.bBrake ? (.78f+.22f*float(FMath::Sin(Lap.Elapsed*24.))) : 1.f;
        const FLinearColor CueFill=Cue.bBrake
            ? FLinearColor(.58f*Pulse,.05f,.04f,.92f)
            : HudGlass;
        const FLinearColor CueBorder=Cue.bBrake ? Amber : HudBorder;
        GlassCard(Mid-140,PodTop-32,280,26,13,CueFill,CueBorder);
        const FString CueText=Cue.bBrake
            ? FString::Printf(TEXT("BRAKE   T%02d %s   %.0f KM/H"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L"),Cue.TargetKph)
            : (Cue.MarginM>0. && Car->Speed>Cue.TargetKph
                ? FString::Printf(TEXT("T%02d %s   %.0f KM/H   BRK %.0f M"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L"),Cue.TargetKph,Cue.MarginM)
                : FString::Printf(TEXT("T%02d %s   %.0f KM/H"),Cue.Turn,Cue.bRight ? TEXT("R") : TEXT("L"),Cue.TargetKph));
        Label(CueText,Mid,PodTop-19,11,Cue.bBrake ? White : Mist,Cue.bBrake ? TEXT("Bold") : TEXT("Regular"));
    }

    GlassCard(PodL,PodTop,PodW,PodH,14,HudGlass,bDrawBottomCue && Cue.bBrake ? FLinearColor(.98f,.18f,.14f,.65f) : HudBorder);
    // Subtle top accent bar on the pod
    if (bDrawBottomCue && Cue.bBrake) Rect(PodL+24,PodTop,PodW-48,2,HudRed);

    // Graduated 40-segment motorsport rev strip (smoothly steps up toward redline)
    const float Rev=FMath::Clamp(float(Data.Rpm/FMath::Max(1.,Data.DisplayRedline)),0.f,1.f);
    const bool Flash=(Data.bLimiterActive || Rev>.955f) && FMath::Sin(Lap.Elapsed*32.)>0.;
    const float RevX0=Mid-140, RevBaseY=PodTop+22;
    for (int32 I=0; I<40; ++I)
    {
        const float Frac=I/39.f;
        const float SegH=5.f+6.f*Frac*Frac;
        const float SX=RevX0+7.f*I;
        const bool Lit=I<Rev*40.f || Flash;
        const FLinearColor SegCol=Flash || I>=36 ? HudRed : I>=30 ? Amber : White;
        Round(SX,RevBaseY-SegH,5.2f,SegH,1.5f,Lit ? SegCol : FLinearColor(.74f,.82f,.98f,.12f));
    }

    // Center Digital Speed + Gear Well
    const float CoreY=PodTop+58;
    Label(FString::FromInt(FMath::RoundToInt(Car->Speed)),Mid-56,CoreY-2,42,White,TEXT("Regular"),1.14f);
    Label(TEXT("KM/H"),Mid-56,CoreY+26,9.5f,Mist);
    Rect(Mid+14,PodTop+32,1,52,HudLine);

    // Gear well
    Round(Mid+28,PodTop+30,104,56,9,Flash ? FLinearColor(.65f,.06f,.04f,.92f) : HudWell);
    Rect(Mid+38,PodTop+30,84,1,Flash ? HudRed : HudLine);
    const FString Gear=Data.Gear<0 ? TEXT("R") : Data.Gear==0 ? TEXT("N") :
        (Car->bUltra && !Car->IsGT3()) ? FString::Printf(TEXT("D%d"),Data.Gear) : FString::FromInt(Data.Gear);
    Label(Gear,Mid+80,CoreY-4,Car->bUltra && !Car->IsGT3() ? 34 : 40,White,TEXT("BoldItalic"),1.08f);
    const FString PowerText=Car->IsGT3() ? FString::Printf(TEXT("%.0f kW"),Car->Powertrain.DriveW*.001) :
        (Car->bUltra ? FString::Printf(TEXT("%+.0f kW"),Car->Powertrain.DCWatts*.001) : FString(TEXT("GEAR")));
    Label(PowerText,Mid+80,CoreY+20,10,Mist);

    // Bottom micro-telemetry strip inside pod (concise, scannable — no debug text wall)
    Rect(Mid-140,PodTop+92,280,1,HudLine);
    FString SubLine;
    FLinearColor SubCol=Mist;
    if (Car->IsGT3())
    {
        SubLine=FString::Printf(TEXT("V10 5.2  ·  %.0f RPM"),Data.Rpm);
        if (Data.bLimiterActive) { SubLine+=TEXT("  ·  LIMIT"); SubCol=HudRed; }
        else if (Data.ShiftCut<.5) { SubLine+=TEXT("  ·  CUT"); SubCol=Ice; }
        else if (Data.ShiftBlip>.1) { SubLine+=TEXT("  ·  BLIP"); SubCol=Amber; }
        else if (Data.bOverRevProtected) { SubLine+=TEXT("  ·  OVR-REV"); SubCol=Amber; }
        else if (Data.BrakeFadeMin<.95) { SubLine+=FString::Printf(TEXT("  ·  FADE %.0f%%"),Data.BrakeFadeMin*100.); SubCol=Amber; }
        else SubLine+=TEXT("  ·  6-SEQ");
    }
    else if (Car->bUltra)
    {
        SubLine=FString::Printf(TEXT("EV  ·  %.0f RPM  ·  SOC %.0f%%"),
            FMath::Max(Car->Powertrain.Rpm[1],Car->Powertrain.Rpm[2]),Car->Battery.Soc*100.);
        if (Data.bBrakeWarning) { SubLine+=TEXT("  ·  BRK HOT"); SubCol=HudRed; }
    }
    // Append active dynamic assist tags concisely
    if (Data.bBrakeAbs) { SubLine+=TEXT("  [ABS]"); SubCol=Amber; }
    if (Data.bAssistTc) { SubLine+=TEXT("  [TC]"); SubCol=Amber; }
    if (Data.bAssistEsc) { SubLine+=TEXT("  [ESC]"); SubCol=Amber; }
    if (Data.bWheelLocked) { SubLine+=TEXT("  [LOCK]"); SubCol=HudRed; }
    if (!SubLine.IsEmpty()) Label(SubLine,Mid,PodTop+103,9.5f,SubCol,TEXT("Bold"));

    // Vertical dividers between center core and flanking telemetry bays
    Rect(Mid-154,PodTop+14,1,PodH-28,HudLine);
    Rect(Mid+154,PodTop+14,1,PodH-28,HudLine);

    // Sleek Rounded Pedal Bars (BRK left, THR right)
    auto Pedal=[&](float X,float Amount,FLinearColor Ink,const TCHAR* Name)
    {
        Round(X-6,PodTop+16,12,72,5,HudWell);
        const float FillH=68.f*FMath::Clamp(Amount,0.f,1.f);
        if (FillH>1.f) Round(X-4,PodTop+86-FillH,8,FillH,3,Ink);
        Label(Name,X,PodTop+101,9.5f,Amount>.01f ? Ink : Mist);
    };
    Pedal(Mid-172,Car->BrakeInput,HudRed,TEXT("BRK"));
    Pedal(Mid+172,Car->ThrottleInput,Ice,TEXT("THR"));

    // Left Bay: 4-Wheel Tire Load & Thermal Indicator
    const float TiresX=Mid-242, TiresY=PodTop+52;
    Rect(TiresX-16,TiresY-16,32,1.5f,HudLine);
    Rect(TiresX-16,TiresY+15,32,1.5f,HudLine);
    Rect(TiresX-.75f,TiresY-16,1.5f,32,HudLine);
    for (int32 I=0; I<4; ++I)
    {
        const auto& Tire=Data.Tires[I];
        const float TX=TiresX+(I%2 ? 17 : -17), TTop=TiresY+(I<2 ? -28 : 4);
        const float Fill=20.f*FMath::Clamp(float(Tire.Load*.72),0.f,1.f);
        const FLinearColor TCol=Tire.Heat<.55 ? FMath::Lerp(Ice,White,Tire.Heat/.55)
            : FMath::Lerp(White,HudRed,(Tire.Heat-.55)/.45);
        Round(TX-6,TTop,12,24,4,HudBorder);
        Round(TX-5,TTop+1,10,22,3,HudWell);
        if (Fill>1.f) Round(TX-4,TTop+22-Fill,8,Fill,2.5f,TCol);
    }
    Label(TEXT("TIRES"),TiresX,PodTop+101,9.5f,Mist);

    // Right Bay: Lateral G & Steering Indicator
    const float MeterX=Mid+244, MeterY=PodTop+58;
    Label(FString::Printf(TEXT("%.2f G"),FMath::Abs(Data.LateralG)),MeterX,PodTop+34,15,White,TEXT("Regular"));
    Round(MeterX-46,MeterY,92,6,3,HudWell);
    Rect(MeterX-.5f,MeterY-3,1,12,HudLine);
    const float Side=FMath::Clamp(float(Data.LateralG*28.),-44.f,44.f);
    if (FMath::Abs(Side)>.5f) Round(MeterX+FMath::Min(0.f,Side),MeterY+1,FMath::Abs(Side),4,2,Ice);
    Round(MeterX+FMath::Clamp(Car->SteeringInput,-1.f,1.f)*44.f-2.5f,MeterY-5,5,16,2.5f,Amber);
    Label(TEXT("STEER"),MeterX,PodTop+101,9.5f,Mist);

    // Bottom-Left: Compact Keycap Control Bar (<= 336 px wide -> zero overlap at 16:10 or 720p)
    if (Car->IsManualDrive())
    {
        if (Car->IsGT3())
        {
            GlassCard(28,H-90,224,28,8);
            MiniKey(36,H-76,94,TEXT("SHIFT / CTRL"));
            Label(TEXT("Shift"),152,H-76,10.5f,White,TEXT("Regular"));
            MiniKey(178,H-76,48,TEXT("LB/RB"));
        }
        GlassCard(28,H-56,336,30,8);
        MiniKey(36,H-41,34,TEXT("RMB"));  Label(TEXT("Look"),84,H-41,10,Mist,TEXT("Regular"));
        MiniKey(104,H-41,18,TEXT("C"));   Label(TEXT("Rear"),136,H-41,10,Mist,TEXT("Regular"));
        MiniKey(156,H-41,28,TEXT("Q/E")); Label(TEXT("Side"),198,H-41,10,Mist,TEXT("Regular"));
        MiniKey(218,H-41,18,TEXT("V"));   Label(TEXT("View"),250,H-41,10,Mist,TEXT("Regular"));
        MiniKey(270,H-41,20,TEXT("M"));   Label(TEXT("Menu"),308,H-41,10,Mist,TEXT("Regular"));
    }
    else if (Car->IsInteractiveAutoDrive())
    {
        GlassCard(28,H-56,336,30,8);
        MiniKey(36,H-41,82,TEXT("RMB DRAG")); Label(TEXT("Look"),134,H-41,10,Mist,TEXT("Regular"));
        MiniKey(160,H-41,18,TEXT("V"));       Label(TEXT("View"),194,H-41,10,Mist,TEXT("Regular"));
        MiniKey(224,H-41,20,TEXT("M"));       Label(TEXT("Menu"),264,H-41,10,Mist,TEXT("Regular"));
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
