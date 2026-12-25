#include "TourMenuUI.h"
#include "TourMenuModel.h"
#include "TourMenuStage.h"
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
    auto* Car=Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas || !Canvas->SizeX || !Canvas->SizeY || !GEngine) return;
    const FSurface U(*this,*Canvas);
    const auto& M=Car->Menu;
    const bool Home=Car->MenuPage==EPage::Home, Garage=Car->MenuPage==EPage::Vehicle;
    const bool Snap=GIsAutomationTesting || FParse::Param(FCommandLine::Get(),TEXT("TourMenuCapture"));
    const bool AI=FParse::Param(FCommandLine::Get(),TEXT("TourAI"));
    const float Fade=Snap?0.f:FMath::Clamp(float(1.-(M.Clock-Car->MenuPreviewAt)/.2),0.f,1.f);
    float MX=0,MY=0;
    const bool Pointer=!Snap && PlayerOwner && PlayerOwner->GetMousePosition(MX,MY);
    MX=(MX-U.Left)/U.S;
    MY=(MY-U.Top)/U.S;
    auto Hit=[&](float X,float Y,float W,float H,FName Name)
    {
        AddHitBox({U.Left+X*U.S,U.Top+Y*U.S},{W*U.S,H*U.S},Name,true);
        return Pointer && MX>=X && MX<X+W && MY>=Y && MY<Y+H;
    };
    auto Label=[&](const FString& Str,float X,float Y,float Size,Color C,bool Center=false)
    {
        U.Text(Str,X,Y,Size,C,BoldFace,Center);
    };
    auto Metric=[&](float X,float Y,const FString& Title,const FString& Value)
    {
        Label(Title,X,Y,CaptionSize,Soft);
        U.Text(Value,X,Y+39,SectionSize,Paper,DisplayFace);
    };
    auto Arrow=[&](float X,float Y,int Sign,Color C)
    {
        U.Line(X+Sign*4,Y,X-Sign*3,Y-7,C,2.4f);
        U.Line(X+Sign*4,Y,X-Sign*3,Y+7,C,2.4f);
    };
    auto Preview=[&](float X,float Y,float W,float H)
    {
        const auto* Stage=Car->MenuStage.Get();
        auto* RT=Stage?Stage->GetPreviewTexture():nullptr;
        if (!RT || !RT->GetResource())
        {
            Label(TEXT("Preparing vehicle"),X+W/2,Y+H/2,LabelSize,Soft,true);
            return;
        }
        const float V=.5f*(1.f-H*RT->SizeX/(W*RT->SizeY));
        FCanvasTileItem Tile({U.Left+X*U.S,U.Top+Y*U.S},RT->GetResource(),{W*U.S,H*U.S},
            {0,V},{1,1-V},FLinearColor::White);
        Tile.BlendMode=SE_BLEND_Opaque;
        Canvas->DrawItem(Tile);
        if (Fade>0) U.Box(X,Y,W,H,Color(.004f,.004f,.006f,.65f*Fade));
    };
    auto Rail=[&](float Y)
    {
        MenuMarker=Snap || MenuMarker<0 ? Y : FMath::FInterpTo(MenuMarker,Y,GetWorld()->GetDeltaSeconds(),22.f);
        U.Round(68,MenuMarker-19,4,38,2,Accent);
    };

    DrawRect(Garage?Ink:Color(.003f,.0035f,.005f,.16f),0,0,Canvas->SizeX,Canvas->SizeY);
    for (int I=0;I<32;++I)
    {
        const float A=1-I/32.f;
        U.Box(-U.Left/U.S,-U.Top/U.S+I*(U.Top/U.S+195)/32,Canvas->SizeX/U.S,
            (U.Top/U.S+195)/32+.1f,Color(.004f,.004f,.006f,A*.85f));
    }
    U.Brand();
    U.Text(Home?TEXT("MAIN MENU"):Garage?TEXT("VEHICLE"):TEXT("CIRCUIT"),60,104,TitleSize,Paper,DisplayFace);
    U.Pill(1320,75,220,42,Ink);
    U.Pill(1340,91,10,10,Accent);
    Label(AI?TEXT("AUTO DRIVE"):TEXT("MANUAL DRIVE"),1442,96,CaptionSize,Paper,true);
    if (GetVehicle(M).Paints.IsEmpty() || GetTrack(M).Variations.IsEmpty())
    {
        Label(TEXT("No vehicle or circuit available"),800,450,SectionSize,Warning,true);
        U.Hint(1284,98,TEXT("ESC  /  B"),TEXT("Quit"));
        Hit(1272,830,235,58,HitQuit);
        return;
    }
    const auto& Vehicle=GetVehicle(M);
    const auto& Track=GetTrack(M);
    const auto& Paint=GetPaint(M);
    const auto& Layout=GetVariation(M);
    const FString Distance=FString::Printf(TEXT("%.3f km"),Track.LengthM/1000.);
    const FString Top=FString::Printf(TEXT("%.0f km/h"),Vehicle.TopSpeedKph);
    const FString Power=FString::Printf(TEXT("%.0f kW"),Vehicle.PeakPowerKw);
    const FString Sprint=FString::Printf(TEXT("%.2f s"),Vehicle.ZeroTo100S);
    if (Home)
    {
        U.Card(60,162,392,628);
        auto Selector=[&](EFocus Focus,float Y,const TCHAR* Title,const FString& Value,
                          FName Prev,FName Next,FName Center)
        {
            const bool Active=M.Focus==int32(Focus);
            const bool LeftOver=Hit(76,Y,45,66,Prev);
            const bool CenterOver=Hit(121,Y,270,66,Center);
            const bool RightOver=Hit(391,Y,45,66,Next);
            const bool Over=LeftOver || CenterOver || RightOver;
            U.Round(76,Y,360,66,9,Active?Paper:Over?Hover:Raised);
            if (Active) Rail(Y+33);
            Label(Title,256,Y+17,13,Active?Ink:Soft,true);
            Label(Value,256,Y+44,LabelSize,Active?Ink:Paper,true);
            Arrow(99,Y+33,-1,Active?Ink:Accent);
            Arrow(413,Y+33,1,Active?Ink:Accent);
        };
        Selector(EFocus::Vehicle,178,TEXT("VEHICLE"),Vehicle.Name,HitVehiclePrev,HitVehicleNext,TEXT("OpenVehicle"));
        const bool PaintFocus=M.Focus==int32(EFocus::Paint);
        if (PaintFocus) Rail(278);
        Label(TEXT("PAINT"),88,277,CaptionSize,PaintFocus?Accent:Soft);
        const float Swatch=258.f/FMath::Max(1,Vehicle.Paints.Num());
        for (int I=0;I<Vehicle.Paints.Num();++I)
        {
            const float X=178+Swatch*I;
            const bool Over=Hit(X,253,Swatch,49,HitPaint(I));
            U.Round(X,256,Swatch-5,42,8,I==M.Paint?Accent:Over?Paper:Rule);
            U.Round(X+3,259,Swatch-11,36,6,Vehicle.Paints[I].Color);
        }
        Selector(EFocus::Track,312,TEXT("CIRCUIT"),Track.Name,HitTrackPrev,HitTrackNext,TEXT("OpenTrack"));
        Selector(EFocus::Variation,386,TEXT("LAYOUT"),Layout.Name,HitVariationPrev,HitVariationNext,TEXT("CycleLayout"));
        Selector(EFocus::MapView,460,TEXT("MAP VIEW"),MapViewLabel(M.MapView),HitMapViewPrev,HitMapViewNext,TEXT("CycleView"));
        U.Box(82,545,348,1,Rule);
        auto Action=[&](EFocus Focus,float Y,FName Name,const TCHAR* Title)
        {
            const bool Active=M.Focus==int32(Focus), Primary=Focus==EFocus::Start;
            const bool Over=Hit(76,Y,360,62,Name);
            U.Round(76,Y,360,62,9,Active?Paper:Over?Hover:Primary?Selected:Raised);
            if (Active) Rail(Y+31);
            const Color Fore=Active?Ink:Primary?Accent:Paper;
            U.Text(Title,100,Y+31,Primary?21:17,Fore,Primary?DisplayFace:BoldFace);
            if (Primary)
                for (int J=0;J<3;++J) Arrow(383+J*12,Y+31,1,Active?Ink:Accent);
            else Label(Focus==EFocus::Settings?TEXT("F1"):TEXT("ESC"),395,Y+31,14,Active?Ink:Soft,true);
        };
        Action(EFocus::Start,565,HitStart,TEXT("START DRIVE"));
        Action(EFocus::Settings,639,HitSettings,TEXT("Settings"));
        Action(EFocus::Quit,713,HitQuit,TEXT("Quit"));

        // The diorama stays live between the two edge panels.
        U.Card(1148,162,392,366);
        Preview(1160,174,368,224);
        U.Text(Vehicle.Name,1174,438,SectionSize,Paper,DisplayFace);
        U.Pill(1175,475,18,18,Paint.Color);
        Label(Paint.Name,1206,484,BodySize,Soft);
        if (Hit(1148,162,392,366,TEXT("GarageCard"))) U.Box(1166,524,356,2,Accent);
        U.Card(1148,544,392,246);
        Label(TEXT("CIRCUIT"),1174,580,CaptionSize,Accent);
        U.Text(Track.Name,1174,619,SectionSize,Paper,DisplayFace);
        U.Paragraph(Layout.Name,1174,656,340,BodySize,Soft,1);
        U.Box(1174,685,340,1,Rule);
        Metric(1174,714,TEXT("DISTANCE"),Distance);
        Metric(1380,714,TEXT("TURNS"),FString::FromInt(Track.CornerCount));
        if (Hit(1148,544,392,246,TEXT("TrackCard"))) U.Box(1166,786,356,2,Accent);
    }
    else
    {
        U.Card(60,162,430,628);
        const bool Detail=Car->bMenuDetails;
        Label(Garage?TEXT("SHOWROOM"):TEXT("TRACK GUIDE"),86,200,CaptionSize,Accent);
        U.Text(Garage?Vehicle.Name:Track.Name,86,240,SectionSize,Paper,DisplayFace);
        U.Box(86,275,378,1,Rule);
        if (!Detail)
        {
            Label(Garage?TEXT("BODY COLOUR"):TEXT("CAMERA"),86,310,CaptionSize,Soft);
            const int Count=Garage?Vehicle.Paints.Num():MapViewNames().Num();
            const int Current=Garage?M.Paint:int(M.MapView);
            const int Saved=Garage?Car->MenuBeforeEdit.Paint:int(Car->MenuBeforeEdit.MapView);
            const float Step=FMath::Min(67.f,288.f/FMath::Max(1,Count));
            for (int I=0;I<Count;++I)
            {
                const float Y=340+I*Step;
                const float Mid=Y+(Step-4)*.5f;
                const bool Active=Current==I;
                const FName Name=Garage?HitPaint(I):FName(*FString::Printf(TEXT("View%d"),I));
                const bool Over=Hit(78,Y,394,Step-4,Name);
                U.Round(78,Y,394,Step-4,9,Active?Paper:Over?Hover:Raised);
                if (Active) Rail(Mid);
                Label(FString::Printf(TEXT("%02d"),I+1),96,Mid,CaptionSize,Active?Ink:Soft);
                if (Garage)
                {
                    U.Pill(137,Mid-15,30,30,Rule);
                    U.Pill(139,Mid-13,26,26,Vehicle.Paints[I].Color);
                }
                Label(Garage?Vehicle.Paints[I].Name:MapViewNames()[I],Garage?182:141,Mid,LabelSize,Active?Ink:Paper);
                if (Garage && !Active && Saved==I && M.Vehicle==Car->MenuBeforeEdit.Vehicle)
                    Label(TEXT("SAVED"),425,Mid,CaptionSize,Soft,true);
                if (Garage ? Active : Saved==I)
                {
                    U.Line(428,Mid,435,Mid+7,Active?Ink:Accent,3);
                    U.Line(435,Mid+7,449,Mid-8,Active?Ink:Accent,3);
                }
            }
            if (!Garage)
            {
                U.Paragraph(MapViewDescription(M.MapView),88,567,375,BodySize,Soft,1);
                Label(FString::Printf(TEXT("Road width    %.1f - %.1f m"),Track.MinWidthM,Track.MaxWidthM),
                    88,605,CaptionSize,Paper);
            }
        }
        else if (Garage)
        {
            if (Vehicle.bCombustion)
            {
                const FString Values[]={Vehicle.Drivetrain,
                    FString::Printf(TEXT("%.1f kW"),Vehicle.PeakPowerKw),
                    FString::Printf(TEXT("%.0f Nm"),Vehicle.TorqueNm),
                    FString::Printf(TEXT("%.0f kg"),Vehicle.MassKg),
                    FString::Printf(TEXT("%.2f x %.2f x %.2f m"),Vehicle.LengthM,Vehicle.WidthM,Vehicle.HeightM),
                    FString::Printf(TEXT("%.2f m"),Vehicle.WheelbaseM),
                    Paint.Name};
                const TCHAR* Names[]={TEXT("Drivetrain"),TEXT("Peak power"),TEXT("Peak torque"),
                    TEXT("Mass"),TEXT("Dimensions"),TEXT("Wheelbase"),TEXT("Finish")};
                for (int I=0;I<UE_ARRAY_COUNT(Names);++I)
                {
                    U.Text(Names[I],86,315+I*42,BodySize,Soft);
                    Label(Values[I],232,315+I*42,BodySize,Paper);
                }
            }
            else
            {
                const FString Values[]={Vehicle.Drivetrain,FString::Printf(TEXT("%.0f kW"),Vehicle.RatedPowerKw),
                    FString::Printf(TEXT("%.0f kW"),Vehicle.MotorPowerKw),FString::Printf(TEXT("%.0f Nm"),Vehicle.TorqueNm),
                    FString::Printf(TEXT("%.0f kg"),Vehicle.MassKg),FString::Printf(TEXT("%.0f kWh"),Vehicle.BatteryKwh),
                    FString::Printf(TEXT("%.0f%%"),Vehicle.InitialSoc*100)};
                const TCHAR* Names[]={TEXT("Drivetrain"),TEXT("Rated power"),TEXT("Motor power"),TEXT("Torque"),
                    TEXT("Mass with driver"),TEXT("Usable battery"),TEXT("Starting charge")};
                for (int I=0;I<UE_ARRAY_COUNT(Names);++I)
                {
                    U.Text(Names[I],86,315+I*44,BodySize,Soft);
                    Label(Values[I],282,315+I*44,BodySize,Paper);
                }
            }
        }
        else
        {
            for (int I=0;I<Track.BendLabels.Num() && I<18;++I)
            {
                const float X=86+(I/9)*193,Y=310+(I%9)*35;
                Label(FString::Printf(TEXT("%02d"),I+1),X,Y,CaptionSize,Accent);
                U.Text(Track.BendLabels[I],X+37,Y,BodySize,Paper);
            }
        }
        const bool OverDetails=Hit(78,630,394,62,TEXT("Details"));
        U.Round(78,630,394,62,9,OverDetails?Hover:Raised);
        Label(Detail?TEXT("Show options"):Garage?TEXT("Technical data"):TEXT("Corner guide"),98,661,LabelSize,Paper);
        Label(TEXT("TAB"),430,661,CaptionSize,Soft,true);
        const bool OverConfirm=Hit(78,706,394,65,TEXT("Confirm"));
        U.Round(78,706,394,65,9,OverConfirm?Paper:Accent);
        Label(Garage?TEXT("Confirm vehicle"):TEXT("Confirm circuit"),275,738,LabelSize,Ink,true);
        if (Garage)
        {
            U.Card(506,162,1034,470);
            Preview(518,174,1010,446);
        }
        U.Card(506,644,1034,146);
        U.Text(Garage?Paint.Name:Layout.Name,534,688,SectionSize,Paper,DisplayFace);
        if (!Garage && !Track.Direction.IsEmpty())
            Label(Track.Direction.ToUpper(),534,728,CaptionSize,Accent);
        U.Paragraph(Garage?TEXT("Simulation estimates"):Track.Region,534,Garage?743:759,375,BodySize,Soft,1);
        Metric(927,693,Garage?TEXT("PEAK POWER"):TEXT("DISTANCE"),Garage?Power:Distance);
        Metric(1126,693,Garage?TEXT("0-100 KM/H"):TEXT("TURNS"),Garage?Sprint:FString::FromInt(Track.CornerCount));
        Metric(1327,693,Garage?TEXT("TOP SPEED"):TEXT("SECTORS"),Garage?Top:FString::FromInt(Track.SectorCount));
    }
    if (HasStatus(M)) U.Paragraph(M.Status,520,100,760,BodySize,Accent,2);
    DrawRect(Ink,0,U.Top+818*U.S,Canvas->SizeX,Canvas->SizeY);
    U.Hint(60,Home?96:118,Home?TEXT("TAB"):TEXT("TAB  /  X"),Home?TEXT("Switch panel"):TEXT("Details"));
    U.Hint(378,136,TEXT("W S  /  D-PAD"),TEXT("Select"));
    U.Hint(671,Home?136:96,Home?TEXT("A D  /  D-PAD"):TEXT("G  /  F1"),Home?TEXT("Adjust"):TEXT("Settings"));
    U.Hint(987,112,TEXT("ENTER  /  A"),Home?TEXT("Activate"):TEXT("Confirm"));
    if (!Home && Hit(1272,830,235,58,TEXT("PageBack"))) U.Round(1272,830,235,58,9,Hover);
    U.Hint(1284,98,TEXT("ESC  /  B"),Home?TEXT("Quit"):TEXT("Back"));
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
    if (BoxName==TEXT("OpenVehicle") || BoxName==TEXT("GarageCard"))
    {
        Car->MenuSetFocus(EFocus::Vehicle);
        Car->OpenMenuPage(EPage::Vehicle);
        return true;
    }
    if (BoxName==TEXT("OpenTrack") || BoxName==TEXT("TrackCard"))
    {
        Car->MenuSetFocus(EFocus::Track);
        Car->OpenMenuPage(EPage::Track);
        return true;
    }
    if (BoxName==TEXT("CycleLayout")) { Select(EFocus::Variation,1); return true; }
    if (BoxName==TEXT("CycleView")) { Select(EFocus::MapView,1); return true; }
    if (BoxName==TEXT("Details")) { Car->bMenuDetails=!Car->bMenuDetails; return true; }
    if (BoxName==TEXT("Confirm")) { Car->FinishMenuPage(true); return true; }
    if (BoxName==TEXT("PageBack")) { Car->FinishMenuPage(false); return true; }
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
