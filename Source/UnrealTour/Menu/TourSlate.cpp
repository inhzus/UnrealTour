#include "../TourDisplay.h"
#include "../TourMode.h"
#include "TourMenuStage.h"
#include "TourCircuitDiagram.h"
#include "Engine/Canvas.h"
#include "Engine/GameViewportClient.h"
#include "Framework/Application/SlateApplication.h"
#include "Fonts/FontMeasure.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Widgets/Layout/SBackgroundBlur.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SOverlay.h"
#include "Animation/CurveSequence.h"
#include "Styling/CoreStyle.h"

namespace TourUI
{
using namespace TourMenu;
using C=FLinearColor;
using V=FVector2D;
C RGB(uint32 Hex,float A=1.f)
{
    C Out=C::FromSRGBColor(FColor(Hex>>16,Hex>>8,Hex));
    Out.A=A;
    return Out;
}
const C Paper=RGB(0xffffff), Lime=RGB(0xdcff39), Ink=RGB(0x10161d), Mist=RGB(0xd1d9e2);
const C Glass=RGB(0x0b121c,.84f), Rule=RGB(0xffffff,.22f), Edge=RGB(0xffffff,.16f), Amber=RGB(0xff9846);

FString CleanValue(FString Text)
{
    return Text.Replace(TEXT(" (Default)"),TEXT(""));
}

const TCHAR* PersonalityTag(TourDrive::EAIPersonality P)
{
    return P==TourDrive::EAIPersonality::ApexHunter?TEXT("APEX")
        :P==TourDrive::EAIPersonality::PrecisionPace?TEXT("PRECISION"):TEXT("BALANCED");
}

FString GridRoleTag(ERaceMode Mode,int32 AiCount)
{
    if (Mode==ERaceMode::Spectate) return FString::Printf(TEXT("AI ONLY  ·  %d CARS"),AiCount);
    if (Mode==ERaceMode::Race) return FString::Printf(TEXT("YOU + %d AI"),AiCount);
    return TEXT("YOU ONLY  ·  1 CAR");
}

FString FormatLiveUpscaling(const TourSettings::FUpscalingApplyResult& R)
{
    using TourSettings::EUpscaler;
    static const TCHAR* ModeNames[]={
        TEXT("TSR Native"),TEXT("TSR Quality"),TEXT("TSR Balanced"),
        TEXT("DLSS Quality"),TEXT("DLSS Balanced"),TEXT("DLSS Perf")
    };
    const int32 Idx=FMath::Clamp(int32(R.AppliedMode),0,int32(UE_ARRAY_COUNT(ModeNames))-1);
    FString Out=FString::Printf(TEXT("ACTIVE: %s"),ModeNames[Idx]);
    if (!R.bDlssActive)
        Out+=FString::Printf(TEXT(" (%.0f%%)"),R.AppliedScreenPercentage>0.f?R.AppliedScreenPercentage:100.f);
    if (R.bRayReconstructionActive) Out+=TEXT(" · RR");
    if (R.bReflexActive) Out+=TEXT(" · Reflex");
    if (R.AppliedFrameGeneration>=2) Out+=FString::Printf(TEXT(" · FG %dx"),R.AppliedFrameGeneration);
    return Out;
}

struct FArea
{
    float X,Y,W,H;
    bool Contains(V P) const { return P.X>=X && P.X<X+W && P.Y>=Y && P.Y<Y+H; }
};
constexpr FArea Dock{60,729,1136,94}, Header{60,25,1480,66}, Drawer{60,130,1480,680};
constexpr FArea ApplyBtn{1150,166,206,40};
constexpr FArea UpscaleTiles[4]={
    {1026,554,220,78},
    {1254,554,220,78},
    {1026,642,220,78},
    {1254,642,220,78}
};
constexpr TourSettings::ESettingId UpscaleIds[4]={
    TourSettings::ESettingId::Upscaler,
    TourSettings::ESettingId::Reflex,
    TourSettings::ESettingId::RayReconstruction,
    TourSettings::ESettingId::FrameGeneration
};
constexpr float Tabs[]={540,690,840,990};
constexpr float Categories[]={175,365,605,825,1005,1195,1395};
int FirstRow(const TourSettings::FTourSettingsMenu& M)
{
    return FMath::Clamp(M.Selection-4,0,FMath::Max(0,M.RowCount()-8));
}

// Hit regions and paint use the same 1600 x 900 safe frame. The viewport
// retains ownership of pointer capture, keyboard repeat and controller input.

struct FPanel
{
    const FGeometry& Geo;
    FSlateWindowElementList& List;
    int32 Z;
    const TSharedRef<FSlateFontMeasure> Measure=FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
    FPaintGeometry At(float X,float Y,float W,float H) const
    {
        return Geo.ToPaintGeometry(FVector2f(W,H),FSlateLayoutTransform(FVector2f(X,Y)));
    }
    void Box(float X,float Y,float W,float H,C Color,int Radius=0,int Depth=0) const
    {
        static TMap<int,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Radius);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Radius));
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,Color);
    }
    void GlassBox(float X,float Y,float W,float H,C Fill,int Radius,C Border=Edge,int Depth=0) const
    {
        const uint64 Key=(uint64(Radius)<<32)^uint64(Border.ToFColor(true).DWColor());
        static TMap<uint64,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Radius),Border,1.f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,Fill);
    }
    void Text(float X,float Y,const FString& Value,int Size,C Color,float MaxW,bool Center=false,FName Face="Bold") const
    {
        if (Value.IsEmpty()) return;
        FSlateFontInfo Font=FCoreStyle::GetDefaultFontStyle(Face,Size);
        FString Shown=Value;
        auto Extent=Measure->Measure(Shown,Font);
        if (Extent.X>MaxW)
        {
            Font.Size=FMath::Max(7.f,FMath::FloorToFloat(Size*MaxW/Extent.X));
            Extent=Measure->Measure(Shown,Font);
            while (Extent.X>MaxW && Font.Size>7.f)
            {
                Font.Size=FMath::Max(7.f,Font.Size-1.f);
                Extent=Measure->Measure(Shown,Font);
            }
            if (Extent.X>MaxW)
            {
                while (Shown.Len()>4 && Measure->Measure(Shown+TEXT("…"),Font).X>MaxW)
                    Shown.LeftChopInline(1,EAllowShrinking::No);
                Shown+=TEXT("…");
                Extent=Measure->Measure(Shown,Font);
            }
        }
        FSlateDrawElement::MakeText(List,Z+1,At(X-(Center?Extent.X*.5f:0.f),Y-Extent.Y*.5f,Extent.X,Extent.Y),
            Shown,Font,ESlateDrawEffect::None,Color);
    }
    void Path(TArray<V> Points,C Color,float Width) const
    {
        FSlateDrawElement::MakeLines(List,Z,Geo.ToPaintGeometry(),MoveTemp(Points),ESlateDrawEffect::None,Color,true,Width);
    }
    void Arrow(float X,float Y,int Dir,C Color=Paper) const
    {
        Path({{X-4*Dir,Y-7},{X+3*Dir,Y},{X-4*Dir,Y+7}},Color,2);
    }
    void Map(float X,float Y,float W,double Progress=0.,const TArray<double>* Others=nullptr) const
    {
        TArray<V> Line;
        const auto& P=DiagramPoints();
        if (P.IsEmpty()) return;
        for (V Q:P) Line.Add(V(X,Y)+Q*W);
        Line.Add(V(Line[0]));
        const int32 Split1=FMath::Clamp(int32(FMath::RoundToInt(double(FTourTelemetry::SplitOne)/FTourTelemetry::Bins*P.Num())),2,P.Num()-1);
        const V Dot=Line[FMath::Clamp(int32(Progress*P.Num()),0,P.Num()-1)];
        const float Stroke=W>150?3.f:1.8f;
        TArray<V> Sec1;
        Sec1.Reserve(Split1+1);
        for (int32 I=0;I<=Split1;++I) Sec1.Add(Line[I]);
        Path(MoveTemp(Line),Paper,Stroke);
        Path(MoveTemp(Sec1),Lime,Stroke+0.4f);
        if (Others)
        {
            for (double Op:*Others)
            {
                const V OpDot=V(X,Y)+P[FMath::Clamp(int32(Op*P.Num()),0,P.Num()-1)]*W;
                Box(OpDot.X-4,OpDot.Y-4,8,8,Ink,4,1);
                Box(OpDot.X-2.5f,OpDot.Y-2.5f,5,5,Mist,2,2);
            }
        }
        Box(Dot.X-6,Dot.Y-6,12,12,Ink,6,2);
        Box(Dot.X-4,Dot.Y-4,8,8,Lime,4,3);
    }
    void HeaderBar(int Selected) const;
    void Menu(const ATourDriver& Car) const;
    void Settings(const ATourDriver& Car) const;
    void Broadcast(const ATourDriver& Car) const;
};

void FPanel::HeaderBar(int Selected) const
{
    GlassBox(60,25,1480,66,RGB(0x080f19,.74f),15);
    for (int I=0;I<3;++I) Path({{86.+I*13,69},{98.+I*13,46}},Lime,8);
    Text(139,58,TEXT("UNREALTOUR"),17,Paper,178,false,"BoldItalic");
    const TCHAR* Names[]={TEXT("HOME"),TEXT("GARAGE"),TEXT("CIRCUIT"),TEXT("SETTINGS")};
    for (int I=0;I<4;++I)
    {
        Text(Tabs[I],58,Names[I],13,I==Selected?Lime:Paper,134,true);
        if (I==Selected) Box(Tabs[I]-34,87,68,4,Lime,2);
    }
    Box(1331,54,8,8,Lime,4);
    Text(1354,58,TEXT("LOCAL DRIVER   /   01"),11,Paper,160);
}

void FPanel::Menu(const ATourDriver& Car) const
{
    const auto& M=Car.Menu;
    const auto& Vehicle=GetVehicle(M);
    const bool Home=Car.MenuPage==EPage::Home, Garage=Car.MenuPage==EPage::Vehicle;
    const auto Focus=EFocus(M.Focus);
    HeaderBar(int(Car.MenuPage));
    const bool Track=Car.MenuPage==EPage::Track;
    const bool GT=Vehicle.bCombustion;
    GlassBox(60,119,493,Home?177:Track?146:126,RGB(0x07101a,.68f),17);
    Text(84,147,Track?TEXT("GREAT BRITAIN     /     GRAND PRIX"):GT?TEXT("LAMBORGHINI     /     GT3"):TEXT("XIAOMI     /     ELECTRIC"),13,Lime,412);
    Text(84,194,Track?GetTrack(M).Name:GT?FString(TEXT("Huracán GT3")):FString(TEXT("SU7 Ultra")),40,Paper,379,false,"BoldItalic");
    if (Track && Car.MenuStage)
        Text(84,239,Car.MenuStage->GetCircuitCameraCaption(),11,Mist,446);
    if (Home)
    {
        Arrow(482,185,-1); Arrow(519,185,1);
        if (Focus==EFocus::Vehicle) Box(83,226,375,2,Lime);
    }
    if (!Track)
    {
        GlassBox(1252,125,288,50,Glass,25);
        Text(1396,150,FString::Printf(TEXT("%.0f kW     /     %.0f km/h"),Vehicle.PeakPowerKw,Vehicle.TopSpeedKph),16,Paper,258,true);
        const int N=Vehicle.Paints.Num();
        if (Garage)
        {
            GlassBox(60,729,551,94,Glass,16);
            for (int I=0;I<Vehicles().Num();++I)
            {
                const float X=70+I*269;
                const bool On=I==M.Vehicle;
                const bool CardGT=Vehicles()[I].bCombustion;
                if (On) Box(X,739,261,74,Paper,10);
                Text(X+18,757,CardGT?TEXT("LAMBORGHINI"):TEXT("XIAOMI"),10,On?RGB(0x475569):Lime,220);
                Text(X+18,787,CardGT?FString(TEXT("Huracán GT3")):FString(TEXT("SU7 Ultra")),19,On?Ink:Paper,228,false,"BoldItalic");
            }
            GlassBox(625,729,571,94,Glass,44);
            Text(655,758,FString::Printf(TEXT("PAINT   %02d / %02d"),M.Paint+1,N),11,Lime,148);
            Text(655,789,GetPaint(M).Name,15,Paper,148);
        }
        for (int I=0;I<N;++I)
        {
            const float X=Garage?840+I*49:95+I*45, Y=Garage?776:269;
            if (I==M.Paint)
            {
                Box(X-20,Y-20,40,40,Focus==EFocus::Paint?Lime:Paper,20);
                Box(X-17,Y-17,34,34,Ink,17,1);
            }
            else
            {
                Box(X-15,Y-15,30,30,RGB(0xffffff,.34f),15,1);
            }
            Box(X-14,Y-14,28,28,Vehicle.Paints[I].Color,14,2);
            Box(X-8,Y-9,13,3,Rule,2,3);
        }
        if (Home) Text(418,269,GetPaint(M).Name,12,Paper,118);
    }
    else
    {
        GlassBox(1190,123,350,305,Glass,18);
        Map(1365,251,278);
        Box(1216,372,298,1,Rule);
        Text(1365,399,TEXT("5.891 KM     /     18 TURNS     /     3 SECTORS"),12,Paper,306,true);
        GlassBox(60,658,602,51,Glass,25);
        for (int I=0;I<3;++I)
            Text(147+I*120,684,MapViewLabel(EMapView(I)),13,int(M.MapView)==I?Lime:Paper,112,true);
        Text(550,684,TEXT("TAB   /   GUIDE"),12,Paper,148,true);
    }
    if (!Garage)
    {
        GlassBox(60,729,1136,94,Glass,16);
        const bool Solo=M.RaceMode==ERaceMode::Solo;
        const FString DiffText=Solo?FString(TEXT("—")):CleanValue(TourSettings::ValueText(Car.Settings,TourSettings::ESettingId::AiDifficulty));
        if (Home)
        {
            Map(132,776,96);
            Text(208,757,GetTrack(M).Name,20,Focus==EFocus::Track?Lime:Paper,300);
            Arrow(526,757,-1); Arrow(568,757,1);
            for (int I=0;I<2;++I)
            {
                const int X=206+I*202;
                Arrow(X,796,-1); Arrow(X+176,796,1);
                Text(X+87,796,I?MapViewLabel(M.MapView):GetVariation(M).Name,12,
                    Focus==(I?EFocus::MapView:EFocus::Variation)?Lime:Mist,143,true);
            }
            Box(604,747,1,58,Rule);
            Text(714,750,TEXT("SESSION   /   R"),10,Lime,190,true);
            Text(714,777,RaceModeLabel(M.RaceMode),16,Paper,142,true);
            Arrow(626,777,-1); Arrow(802,777,1);
            Text(714,803,GridRoleTag(M.RaceMode,EffectiveAICount(M)),10,Mist,186,true);
            Text(908,759,M.RaceMode==ERaceMode::Spectate?TEXT("AI CARS   /   N"):TEXT("OPPONENTS   /   N"),11,Mist,160,true);
            Text(908,791,FString::Printf(TEXT("%02d"),EffectiveAICount(M)),18,Solo?Mist:Paper,65,true);
            if (!Solo) { Arrow(851,791,-1); Arrow(965,791,1); }
            Text(1092,759,TEXT("DIFFICULTY   /   H"),11,Mist,164,true);
            Text(1092,791,DiffText,17,Solo?Mist:Paper,126,true);
            if (!Solo) { Arrow(1022,791,-1); Arrow(1162,791,1); }
        }
        else
        {
            const TCHAR* Modes[]={TEXT("Solo"),TEXT("Race vs AI"),TEXT("AI Spectator")};
            const TCHAR* Sub[]={TEXT("You only"),TEXT("You + AI"),TEXT("Watch AI only")};
            for (int I=0;I<3;++I)
            {
                const bool On=I==int(M.RaceMode);
                if (On) Box(72+I*174,741,170,70,Paper,10);
                Text(157+I*174,767,Modes[I],15,On?Ink:Paper,156,true);
                Text(157+I*174,791,Sub[I],10,On?RGB(0x475569):Mist,156,true);
            }
            Box(612,747,1,58,Rule);
            Text(806,759,M.RaceMode==ERaceMode::Spectate?TEXT("AI CARS   /   N"):TEXT("OPPONENTS   /   N"),11,Lime,210,true);
            Text(806,791,FString::Printf(TEXT("%02d"),EffectiveAICount(M)),20,Solo?Mist:Paper,90,true);
            if (!Solo) { Arrow(722,791,-1); Arrow(890,791,1); }
            Box(988,747,1,58,Rule);
            Text(1092,759,TEXT("DIFFICULTY   /   H"),11,Lime,168,true);
            Text(1092,791,DiffText,18,Solo?Mist:Paper,136,true);
            if (!Solo) { Arrow(1018,791,-1); Arrow(1166,791,1); }
        }
    }
    const bool Hot=!Home || Focus==EFocus::Start;
    Box(1216,729,324,94,Hot?Lime:Paper,16);
    Text(1244,776,Home?(M.RaceMode==ERaceMode::Spectate?TEXT("SPECTATE"):M.RaceMode==ERaceMode::Race?TEXT("START RACE"):TEXT("START DRIVE")):TEXT("CONFIRM"),21,Ink,223,false,"BoldItalic");
    Path({{1471,776},{1504,776}},Ink,3); Arrow(1502,776,1,Ink);
    GlassBox(60,840,1480,42,Glass,18);
    Text(84,861,Garage?TEXT("Q E  /  LB RB    Car         A D  /  D-PAD    Paint         TAB  /  X    Technical data"):
        TEXT("R / Y   Mode       N / LT RT   Grid       H / RS   Difficulty       G / F1   Settings (DLSS & Display)"),12,Focus==EFocus::Settings?Lime:Paper,880);
    Text(1398,861,Home?TEXT("ESC  /  B     Quit"):TEXT("ESC  /  B     Back"),12,Focus==EFocus::Quit?Lime:Paper,130);
    if (HasStatus(M)) Text(954,861,M.Status,12,Lime,400);
    if (Car.bMenuDetails)
    {
        GlassBox(60,318,500,225,Glass,18);
        Text(85,356,Garage?TEXT("TECHNICAL DATA"):TEXT("CIRCUIT GUIDE"),14,Lime,438);
        Text(85,405,Garage?Vehicle.Drivetrain:GetVariation(M).Name,22,Paper,440);
        Text(85,452,Garage?FString::Printf(TEXT("%.0f Nm   /   %.0f kg   /   0–100   %.2f s"),Vehicle.TorqueNm,Vehicle.MassKg,Vehicle.ZeroTo100S):MapViewDescription(M.MapView),15,Mist,445);
        Text(85,503,Garage?Vehicle.CreditLine:GetVariation(M).Description,12,Mist,445);
    }
}


void FPanel::Settings(const ATourDriver& Car) const
{
    using namespace TourSettings;
    const auto& M=Car.SettingsMenu;
    const auto& Caps=Car.CachedUpscalingCaps;
    HeaderBar(3);
    GlassBox(60,130,1480,680,RGB(0x09111c,.76f),22);
    Text(100,187,TEXT("Settings"),38,Paper,430,false,"BoldItalic");
    if (M.bDirty)
    {
        Box(ApplyBtn.X,ApplyBtn.Y,ApplyBtn.W,ApplyBtn.H,Lime,10);
        Text(ApplyBtn.X+ApplyBtn.W*.5f,ApplyBtn.Y+ApplyBtn.H*.5f,TEXT("APPLY & SAVE   (F)"),13,Ink,ApplyBtn.W-16,true);
    }
    else
    {
        Text(1185,186,TEXT("CURRENT PROFILE"),12,Mist,195);
    }
    Text(1445,186,FString::Printf(TEXT("%02d  /  07"),M.Category+1),14,Lime,90,true);
    for (int I=0;I<7;++I)
    {
        Text(Categories[I],258,FString::Printf(TEXT("%02d   %s"),I+1,*FString(CategoryName(ECategory(I))).ToUpper()),13,I==M.Category?Lime:Paper,I==2?246:165,true);
        if (I==M.Category) Box(Categories[I]-70,286,140,3,Lime);
    }
    Box(100,289,1400,1,Rule);
    if (M.Category==int(ECategory::Credits))
    {
#include "TourCredits.inl"
        for (int I=0;I<5;++I)
        {
            const auto& Row=Entries[I];
            const int Y=307+96*I;
            GlassBox(96,Y,1408,88,RGB(0x050c15,.60f),11,RGB(0xffffff,.12f));
            Text(116,Y+25,Row.Tag,12,Lime,173);
            Text(116,Y+59,Row.License,12,Mist,173);
            Text(305,Y+25,Row.Title,16,Paper,478);
            Text(305,Y+59,Row.Author,12,Mist,485);
            Text(812,Y+25,Row.Source,12,Paper,666);
            Text(812,Y+59,Row.Note,12,Mist,666,false,"Regular");
        }
    }
    else
    {
        const bool IsCamDisplay=M.Category==int(ECategory::CameraDisplay);
        auto RowAvailable=[&](ESettingId Id,FString* OutReason=nullptr) -> bool
        {
            if (Id==ESettingId::Upscaler)
            {
                if (OutReason && !Caps.bDlssAvailable) *OutReason=Caps.DlssUnavailableReason;
                return true;
            }
            return IsSettingAvailable(Id,M.Draft,Caps,OutReason);
        };
        const int First=FirstRow(M);
        if (M.RowCount()>8)
        {
            Box(951,320,3,457,Rule);
            Box(951,320+457.f*First/M.RowCount(),3,457.f*8/M.RowCount(),Lime);
        }
        const C MutedText=RGB(0x64748b);
        for (int I=First;I<FMath::Min(First+8,M.RowCount());++I)
        {
            const auto Id=M.RowId(I);
            const auto* D=FindOption(Id);
            if (!D) continue;
            const float Y=344+(I-First)*58;
            const bool On=I==M.Selection;
            FString RowReason;
            const bool Avail=RowAvailable(Id,&RowReason);
            if (On && Avail) Box(96,Y-26,840,52,Paper,10);
            else if (On && !Avail)
            {
                GlassBox(96,Y-26,840,52,RGB(0x182334,.94f),10,RGB(0xff9846,.45f));
                Box(96,Y-26,4,52,Amber,2,1);
            }
            else Box(112,Y+28,809,1,Rule);
            const C LabelCol=!Avail?(On?Mist:MutedText):(On?Ink:Paper);
            Text(122,Y,D->Label,16,LabelCol,425);
            if (!Avail)
            {
                GlassBox(666,Y-14,168,28,RGB(0x0b121c,.75f),14,On?RGB(0xff9846,.55f):RGB(0xffffff,.10f));
                Text(750,Y,TEXT("UNAVAILABLE"),11,On?Amber:MutedText,148,true);
            }
            else if (D->Kind!=EOptionKind::Action)
            {
                Arrow(599,Y,-1,On?Ink:Paper); Arrow(900,Y,1,On?Ink:Paper);
                Text(750,Y,CleanValue(ValueText(M.Draft,Id)),15,On?Ink:Paper,251,true);
            }
            else Arrow(900,Y,1,On?Ink:Paper);
        }
        Box(980,323,1,445,Rule);
        if (const auto* D=FindOption(M.SelectedId()))
        {
            FString SelReason;
            const bool SelAvail=RowAvailable(D->Id,&SelReason);
            Text(1012,340,FString::Printf(TEXT("OPTION   %02d   /   %02d"),M.Selection+1,M.RowCount()),12,Lime,450);
            Text(1012,378,D->Label,22,Paper,468);
            TArray<FString> Words;
            FString(D->Description).ParseIntoArrayWS(Words);
            FString Line;
            int Y=416;
            const int MaxLines=IsCamDisplay?3:5;
            int Drawn=0;
            for (const auto& Word:Words)
            {
                if (Line.Len()+Word.Len()>48)
                {
                    if (Drawn<MaxLines) { Text(1012,Y,Line,13,Mist,470,false,"Regular"); Y+=22; ++Drawn; }
                    Line.Reset();
                }
                Line+=Word+TEXT(" ");
            }
            if (!Line.IsEmpty() && Drawn<MaxLines) { Text(1012,Y,Line,13,Mist,470,false,"Regular"); Y+=22; }
            if (!SelAvail && !SelReason.IsEmpty())
            {
                const float BannerY=IsCamDisplay?462.f:float(Y+12);
                GlassBox(1012,BannerY,476,34,RGB(0x2a180d,.88f),9,RGB(0xff9846,.55f));
                Text(1026,BannerY+17,FString::Printf(TEXT("LOCKED  ·  %s"),*SelReason),11,Amber,448);
            }
            else if (D->Id==ESettingId::Upscaler && !Caps.bDlssAvailable && !SelReason.IsEmpty())
            {
                GlassBox(1012,462,476,34,RGB(0x1e2430,.85f),9,RGB(0xffffff,.16f));
                Text(1026,479,FString::Printf(TEXT("DLSS INFO  ·  %s"),*SelReason),11,Mist,448);
            }
        }
        if (IsCamDisplay)
        {
            GlassBox(1012,504,476,236,RGB(0x050c15,.68f),14,RGB(0xffffff,.16f));
            Text(1028,526,TEXT("DLSS 4.5  ·  UPSCALING"),11,Lime,190);
            const FString LiveStatus=FormatLiveUpscaling(Car.LastUpscalingApply);
            const bool DlssLive=Car.LastUpscalingApply.bDlssActive;
            GlassBox(1216,513,258,26,RGB(0x0d1826,.92f),13,DlssLive?RGB(0xdcff39,.50f):RGB(0xffffff,.14f));
            Box(1228,523,6,6,DlssLive?Lime:Mist,3,1);
            Text(1242,526,LiveStatus,10,DlssLive?Paper:Mist,222);

            const TCHAR* TileTitles[4]={TEXT("UPSCALER"),TEXT("NVIDIA REFLEX"),TEXT("RAY RECONSTRUCTION"),TEXT("FRAME GENERATION")};
            for (int T=0;T<4;++T)
            {
                const ESettingId Tid=UpscaleIds[T];
                const FArea& BoxR=UpscaleTiles[T];
                FString TReason;
                const bool TAvail=RowAvailable(Tid,&TReason);
                const bool TSelected=M.SelectedId()==Tid;
                const bool TActive=(Tid==ESettingId::Upscaler && IsDlssUpscaler(M.Draft.Upscaler)) ||
                    (Tid==ESettingId::Reflex && M.Draft.bReflex) ||
                    (Tid==ESettingId::RayReconstruction && M.Draft.bRayReconstruction) ||
                    (Tid==ESettingId::FrameGeneration && M.Draft.FrameGeneration>=2);
                const C TileFill=!TAvail?RGB(0x070d16,.55f):TActive?RGB(0x132018,.86f):RGB(0x0c1522,.82f);
                const C TileEdge=TSelected?Lime:(!TAvail?RGB(0xffffff,.08f):TActive?RGB(0xdcff39,.48f):RGB(0xffffff,.16f));
                GlassBox(BoxR.X,BoxR.Y,BoxR.W,BoxR.H,TileFill,10,TileEdge);
                Text(BoxR.X+14,BoxR.Y+18,TileTitles[T],10,!TAvail?MutedText:(TActive?Lime:Mist),BoxR.W-28);
                const FString ValText=!TAvail?FString(TEXT("UNAVAILABLE")):CleanValue(ValueText(M.Draft,Tid));
                Text(BoxR.X+14,BoxR.Y+42,ValText,14,!TAvail?MutedText:Paper,BoxR.W-28);
                FString SubText;
                if (!TAvail) SubText=TReason;
                else if (Tid==ESettingId::Upscaler) SubText=Caps.bDlssAvailable?TEXT("Click to cycle · Live"):TEXT("TSR modes · Click to cycle");
                else if (Tid==ESettingId::Reflex) SubText=TEXT("Low-latency · Click to toggle");
                else if (Tid==ESettingId::RayReconstruction) SubText=TEXT("DLSS-RR denoiser · Live");
                else SubText=TEXT("2x/3x/4x · Auto-enables Reflex");
                Text(BoxR.X+14,BoxR.Y+64,SubText,9,!TAvail?Amber:Mist,BoxR.W-26,false,"Regular");
            }
        }
        const bool StatusWarn=Car.SettingsStatus.StartsWith(TEXT("Save failed")) || Car.SettingsStatus.Contains(TEXT("Unavailable")) ||
            Car.SettingsStatus.Contains(TEXT("Requires")) || Car.SettingsStatus.Contains(TEXT("Disabled"));
        const C StatusCol=Car.SettingsStatus.IsEmpty()?Mist:(StatusWarn?Amber:Lime);
        const FString DefaultHint=IsCamDisplay?TEXT("Click any upscaling tile to apply live, or press F to Apply & Save.")
            :TEXT("Press F / Y or click Apply & Save (or 06 System) to persist.");
        Text(1012,768,Car.SettingsStatus.IsEmpty()?DefaultHint:Car.SettingsStatus,12,StatusCol,476);
    }
    GlassBox(60,840,1480,42,Glass,18);
    Text(88,861,TEXT("Q E / LB RB   Category       W S   Select       A D   Adjust       ENTER / A   Activate       F / Y   Apply & Save"),12,Paper,1160);
    Text(1380,861,TEXT("ESC  /  B    Back"),12,Paper,142);
}

FString Clock(double Seconds)
{
    const int Ms=FMath::RoundToInt(Seconds*1000.);
    return FString::Printf(TEXT("%d:%02d.%03d"),Ms/60000,Ms/1000%60,Ms%1000);
}
void FPanel::Broadcast(const ATourDriver& Car) const
{
    const auto* View=Car.GetFocusedCar();
    if (!View) View=&Car;
    const auto& Lap=View->Lap;
    const auto& Data=View->Instruments;
    const auto& Rows=Car.GetStandings();
    const bool Spectate=Car.IsSpectatorSession();
    const bool Multi=Car.IsMultiCarSession();
    const bool Bad=!Lap.bValid && Lap.Elapsed>0.;
    GlassBox(48,39,348,58,Glass,29);
    Box(61,50,110,36,Lime,18);
    Text(116,68,Spectate?TEXT("LIVE"):Car.bAutoDrive?TEXT("AUTO"):TEXT("DRIVE"),14,Ink,96,true);
    Text(192,68,FString::Printf(TEXT("LAP   %02d"),Lap.Count+1),17,Paper,115);
    Text(324,68,Multi?TEXT("GAP"):FString::Printf(TEXT("S%d"),Data.Sector),12,Mist,62);
    int32 FocusRank=1;
    if (Multi)
    {
        for (int I=0;I<Rows.Num();++I)
        {
            const auto& R=Rows[I];
            const bool On=R.CarIndex==Car.GetFocusCarIndex();
            if (On) FocusRank=R.Rank;
            const float Y=128+I*43;
            if (On) Box(48,Y-20,348,40,Lime,8);
            else GlassBox(48,Y-20,348,40,Glass,8,RGB(0xffffff,.12f));
            Text(69,Y,FString::FromInt(R.Rank),16,On?Ink:Paper,32);
            Text(109,Y,R.Identity.Role==TourRace::ECarRole::Human?FString(TEXT("PLAYER")):R.Identity.ShortCode,15,On?Ink:Paper,79);
            if (R.Identity.Role!=TourRace::ECarRole::Human)
                Text(177,Y,PersonalityTag(R.Identity.Personality),10,On?Ink:Mist,91);
            const FString Gap=R.Rank==1?FString(TEXT("LEADER")):R.LapsBehind>0?
                FString::Printf(TEXT("+%d LAP%s"),R.LapsBehind,R.LapsBehind==1?TEXT(""):TEXT("S")):FString::Printf(TEXT("+%.3f"),R.GapToLeaderS);
            Text(333,Y,Gap,13,On?Ink:Paper,106,true);
        }
    }
    if (Car.bAutoDrive)
    {
        const int Y=Multi?121+43*Rows.Num():111;
        GlassBox(48,Y,190,40,Glass,20);
        Text(143,Y+20,Spectate?TEXT("EXIT SPECTATE"):TEXT("EXIT AI"),12,Paper,160,true);
    }
    GlassBox(1190,39,362,109,Glass,17);
    Text(1213,77,TEXT("LAP TIME"),12,Lime,99);
    Text(1418,76,Clock(Lap.Elapsed),28,Bad?Amber:Paper,210,true,"BoldItalic");
    Text(1213,122,TEXT("BEST"),11,Mist,56);
    Text(1270,122,Lap.Best>0?Clock(Lap.Best):FString(TEXT("--:--.---")),13,Paper,106);
    Text(1390,122,Data.Delta?FString::Printf(TEXT("%+.3f"),Data.Delta.GetValue()):TEXT("SPLIT  —"),13,Data.Delta.Get(0.)>0?Amber:Lime,140);
    if (Bad || View->bWrongWay || View->bRecovering)
    {
        Box(670,47,260,44,Amber,22);
        Text(800,69,View->bWrongWay?TEXT("WRONG WAY"):Bad?TEXT("LAP INVALID"):TEXT("RECOVERY"),16,Ink,238,true);
    }
    if (!Spectate && !Car.bStraight)
    {
        GlassBox(48,596,226,169,Glass,16);
        TArray<double> Others;
        if (Multi && Car.Route.Length>0.)
        {
            for (int32 I=0;I<Car.GetRaceCarCount();++I)
            {
                const ATourDriver* Other=Car.GetRaceCar(I);
                if (Other && Other!=View) Others.Add(Other->Lap.Previous/Car.Route.Length);
            }
        }
        Map(161,680,180,Lap.Previous/Car.Route.Length,Others.Num()?&Others:nullptr);
    }
    if (Spectate)
    {
        GlassBox(48,774,615,84,Glass,42);
        Arrow(80,816,-1); Arrow(631,816,1);
        Text(101,816,TEXT("Prev"),14,Paper,65);
        Box(162,792,1,48,Rule);
        Text(178,799,FString::Printf(TEXT("SPECTATING  /  P%02d"),FocusRank),10,Lime,136);
        Text(178,831,View->GetDriverIdentity().ShortCode,20,Paper,120,false,"BoldItalic");
        GlassBox(332,789,174,26,RGB(0xffffff,.08f),13,RGB(0xffffff,.18f));
        Text(419,802,PersonalityTag(View->GetDriverIdentity().Personality),11,Paper,154,true);
        Text(419,834,TEXT("TAB  [ ]  1–8  LB/RB"),11,Mist,184,true);
        Text(529,816,TEXT("Next car"),14,Paper,88);
    }
    else
    {
        GlassBox(48,798,523,60,Glass,16);
        Text(73,828,Car.IsManualDrive()?TEXT("M   Menu     V   View     RMB   Look     F1   Settings"):TEXT("M   Menu     V   View     RMB   Look"),13,Paper,474);
    }
    const auto& Cue=Car.Cue;
    if (Car.bShowCue && Cue.Turn && !Car.bWrongWay && Car.IsManualDrive())
    {
        GlassBox(600,794,418,64,Cue.bBrake?RGB(0xff5427,.92f):Glass,17);
        Text(809,826,FString::Printf(TEXT("%s   T%d %s     %.0f km/h     %.0f m"),Cue.bBrake?TEXT("BRAKE"):TEXT("NEXT"),Cue.Turn,Cue.bRight?TEXT("R"):TEXT("L"),double(Cue.TargetKph),double(Cue.MarginM)),16,Paper,389,true);
    }
    GlassBox(1140,734,412,124,Glass,18);
    const float Rev=FMath::Clamp(float(Data.Rpm/FMath::Max(1.,Data.DisplayRedline)),0.f,1.f);
    for (int I=0;I<26;++I) Box(1163+14*I,751,11,8,I<Rev*26?(I>=23?Amber:Lime):Rule,2);
    Text(1163,803,FString::FromInt(FMath::RoundToInt(View->Speed)),47,Paper,128,false,"BoldItalic");
    Text(1299,816,TEXT("KM/H"),13,Mist,65);
    Box(1371,781,1,54,Rule);
    Text(1391,816,TEXT("GEAR"),12,Mist,55);
    Text(1490,804,Data.Gear<0?FString(TEXT("R")):Data.Gear==0?FString(TEXT("N")):FString::FromInt(Data.Gear),45,Lime,72,true,"BoldItalic");
    Box(1163,839,175,4,Rule); Box(1350,839,175,4,Rule);
    Box(1163,839,175*View->ThrottleInput,4,Lime); Box(1350,839,175*View->BrakeInput,4,Amber);
    FString Aids=FString::Printf(TEXT("%s%s%s%s%s%s"),Data.bBrakeWarning?TEXT("BRAKE TEMP   "):TEXT(""),Data.bWheelLocked?TEXT("LOCK   "):TEXT(""),
        Data.bBrakeAbs?TEXT("ABS   "):TEXT(""),Data.bAssistTc?TEXT("TC   "):TEXT(""),Data.bAssistEsc?TEXT("ESC   "):TEXT(""),Data.bAssistLaunch?TEXT("LAUNCH"):TEXT(""));
    if (View->IsGT3())
    {
        if (Data.bLimiterActive) Aids+=TEXT(" LIMIT");
        else if (Data.ShiftCut<.5) Aids+=TEXT(" CUT");
        else if (Data.ShiftBlip>.1) Aids+=TEXT(" BLIP");
        else if (Data.bOverRevProtected) Aids+=TEXT(" OVR-REV");
        if (Data.BrakeFadeMin<.95) Aids+=TEXT(" FADE");
    }
    const bool HasAids=!Aids.IsEmpty();
    const float EngY=HasAids?646.f:694.f;
    const FString Engine=View->IsGT3()?FString::Printf(TEXT("%.0f RPM    /    %.0f kW"),Data.Rpm,View->Powertrain.DriveW*.001):
        FString::Printf(TEXT("%.0f%% SOC    /    %+.0f kW"),View->Battery.Soc*100.,View->Powertrain.DCWatts*.001);
    GlassBox(1140,EngY,412,34,Glass,14);
    Text(1160,EngY+17,Engine,12,Mist,214);
    Text(1386,EngY+17,FString::Printf(TEXT("%.2f G"),FMath::Abs(Data.LateralG)),12,Paper,74);
    for (int I=0;I<4;++I)
    {
        const auto& Tire=Data.Tires[I];
        Box(1485+(I%2)*18,EngY+4+(I/2)*14,10,11,Tire.Heat>.85?Amber:Tire.Load>.1?Lime:Rule,3);
    }
    if (HasAids) { GlassBox(1140,686,412,42,Glass,16); Text(1346,707,Aids,14,Amber,390,true); }
}
}


class STourRoot final : public SCompoundWidget
{
public:
    SLATE_BEGIN_ARGS(STourRoot) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&)
    {
        SetCanTick(false);
        Reveal=Sequence.AddCurve(0.f,.19f,ECurveEaseFunction::QuadOut);
    }

    void Hover(TourUI::FArea Area)
    {
        Hovered=Area;
    }

    void Present(ATourDriver& Driver)
    {
        Owner=&Driver;
        Hovered={};
        const int Next=Driver.IsSettingsOpen()?3:Driver.IsInMenu()?int(Driver.MenuPage):4;
        if (Page!=Next)
        {
            Page=Next;
            auto Panels=SNew(SOverlay);
            static FSlateRoundedBoxBrush Fallback(TourUI::RGB(0x09111c,.92f),16.f);
            auto Blur=[&](TourUI::FArea R,int Radius,float Strength,int32 Kernel)
            {
                Panels->AddSlot().Padding(FMargin(R.X,R.Y,1600-R.X-R.W,900-R.Y-R.H))
                [SNew(SBackgroundBlur).BlurStrength(Strength).BlurRadius(TOptional<int32>(Kernel))
                    .CornerRadius(FVector4(Radius,Radius,Radius,Radius))
                    .LowQualityFallbackBrush(&Fallback)];
            };
            if (Page==3)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::Drawer,22,28.f,96);
            }
            else if (Page==1)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::FArea{60,729,551,94},16,10.f,33);
                Blur(TourUI::FArea{625,729,571,94},44,10.f,33);
            }
            else if (Page<3)
            {
                Blur(TourUI::Header,15,10.f,33);
                Blur(TourUI::Dock,16,10.f,33);
            }
            ChildSlot[Panels];
            if (Page!=4) Sequence.Play(AsShared());
        }
        Invalidate(EInvalidateWidgetReason::Paint);
    }
    virtual int32 OnPaint(const FPaintArgs& Args,const FGeometry& Geo,const FSlateRect& Clip,
        FSlateWindowElementList& List,int32 Z,const FWidgetStyle& Style,bool Enabled) const override
    {
        Z=SCompoundWidget::OnPaint(Args,Geo,Clip,List,Z,Style,Enabled)+1;
        const auto* Car=Owner.Get();
        if (!Car) return Z;
        const TourUI::FPanel P{Geo,List,Z};
        if (Page==4) P.Broadcast(*Car);
        else if (Page==3) P.Settings(*Car);
        else P.Menu(*Car);
        if (Hovered.W>0)
            P.Box(Hovered.X,Hovered.Y+Hovered.H-3,Hovered.W,3,TourUI::Lime,1,3);
        if (Page<4 && Sequence.IsPlaying())
            FSlateDrawElement::MakeBox(List,Z+4,Geo.ToPaintGeometry(),FCoreStyle::Get().GetBrush("WhiteBrush"),
                ESlateDrawEffect::None,TourUI::RGB(0x050c16,.35f*(1.f-Reveal.GetLerp())));
        return Z+4;
    }
private:
    TourUI::FArea Hovered{};
    TWeakObjectPtr<ATourDriver> Owner;
    int Page=-1;
    FCurveSequence Sequence;
    FCurveHandle Reveal;
};

void ATourDisplay::EndPlay(const EEndPlayReason::Type Reason)
{
    if (Layer && GetWorld() && GetWorld()->GetGameViewport())
        GetWorld()->GetGameViewport()->RemoveViewportWidgetContent(Layer.ToSharedRef());
    Layer.Reset();
    Root.Reset();
    Super::EndPlay(Reason);
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    using namespace TourUI;
    auto* Car=Cast<ATourDriver>(GetOwningPawn());
    auto* Viewport=GetWorld()->GetGameViewport();
    if (!Canvas || !Viewport || !FSlateApplication::IsInitialized()) return;
    if (!Car || (!Car->IsSettingsOpen() && (Car->IsInMenu()?Car->bMenuOverlay:
        !Car->Settings.bHud || Car->bInspect || Car->Route.Length<=0.)))
    {
        if (Layer) Layer->SetVisibility(EVisibility::Collapsed);
        return;
    }
    if (!Root)
    {
        Layer=SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
            [SNew(SBox).WidthOverride(1600).HeightOverride(900)[SAssignNew(Root,STourRoot)]];
        Viewport->AddViewportWidgetContent(Layer.ToSharedRef(),10);
    }
    Layer->SetVisibility(EVisibility::HitTestInvisible);
    Root->Present(*Car);
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    const V Offset((Canvas->SizeX-1600*S)/2,(Canvas->SizeY-900*S)/2);
    float MX=0, MY=0;
    const bool Pointer=S>0 && PlayerOwner && PlayerOwner->bShowMouseCursor && PlayerOwner->GetMousePosition(MX,MY);
    if (Car->IsSettingsOpen())
    {
        if (Pointer)
        {
            const V P=(V(MX,MY)-Offset)/S;
            if (Car->SettingsMenu.bDirty && ApplyBtn.Contains(P)) Root->Hover(ApplyBtn);
            else if (Car->SettingsMenu.Category==int(TourSettings::ECategory::CameraDisplay))
            {
                for (const FArea& Tile:UpscaleTiles)
                    if (Tile.Contains(P)) { Root->Hover(Tile); break; }
            }
        }
        return;
    }
    auto Hit=[&](FName Id,float X,float Y,float W,float H)
    {
        const FArea Bounds{X,Y,W,H};
        if (Pointer && Bounds.Contains((V(MX,MY)-Offset)/S)) Root->Hover(Bounds);
        AddHitBox(Offset+V(X,Y)*S,V(W,H)*S,Id,true);
    };
    if (!Car->IsInMenu())
    {
        if (Car->IsSpectatorSession())
        {
            int I=0;
            for (const auto& Row:Car->GetStandings())
                Hit(FName(*FString::Printf(TEXT("SpectateCar%d"),Row.CarIndex)),48,108+43*I++,348,40);
            Hit("PrevCar",48,774,120,84); Hit("NextCar",518,774,145,84);
        }
        if (Car->bAutoDrive) Hit("ExitAutoDrive",48,Car->IsMultiCarSession()?121+43*Car->GetStandings().Num():111,190,40);
        return;
    }
    const bool Home=Car->MenuPage==EPage::Home, Garage=Car->MenuPage==EPage::Vehicle;
    Hit("Home",470,25,140,66); Hit("OpenVehicle",620,25,140,66);
    Hit("OpenTrack",770,25,140,66); Hit("MenuSettings",920,25,140,66);
    Hit(Home?"MenuStart":"Confirm",1216,729,324,94);
    Hit(Home?"MenuQuit":"PageBack",1370,840,170,42);
    if (Home)
    {
        Hit("Mode",612,729,209,94);
        Hit("LessAI",822,729,81,94); Hit("MoreAI",904,729,91,94); Hit("Difficulty",996,729,200,94);
    }
    else if (!Garage)
    {
        Hit("LessAI",620,729,180,94); Hit("MoreAI",801,729,187,94); Hit("Difficulty",996,729,200,94);
    }
    if (Home || Garage)
    {
        for (int I=0;I<GetVehicle(Car->Menu).Paints.Num();++I)
            Hit(FName(*FString::Printf(TEXT("MenuPaint%d"),I)),Garage?820+I*49:75+I*45,Garage?756:249,40,40);
    }
    if (Home)
    {
        Hit("MenuVehiclePrev",461,161,38,48); Hit("MenuVehicleNext",500,161,42,48);
        Hit("GarageCard",60,119,400,124); Hit("TrackCard",60,729,428,47);
        Hit("MenuTrackPrev",505,735,41,40); Hit("MenuTrackNext",547,735,42,40);
        Hit("MenuVariationPrev",184,777,110,42); Hit("MenuVariationNext",295,777,108,42);
        Hit("MenuMapViewPrev",404,777,97,42); Hit("MenuMapViewNext",502,777,102,42);
    }
    else if (Garage)
    {
        for (int I=0;I<Vehicles().Num();++I)
            Hit(FName(*FString::Printf(TEXT("VehicleCard%d"),I)),70+269*I,739,261,74);
        Hit("Details",470,840,277,42);
    }
    else
    {
        for (int I=0;I<3;++I)
        {
            Hit(FName(*FString::Printf(TEXT("View%d"),I)),88+120*I,658,118,51);
            Hit(FName(*FString::Printf(TEXT("RaceMode%d"),I)),72+174*I,741,170,70);
        }
        Hit("Details",462,658,200,51);
    }
}

bool ATourDisplay::HandleSettingsClick(ATourDriver& Car,APlayerController* PC)
{
    using namespace TourUI;
    using namespace TourSettings;
    float X,Y;
    int W,H;
    PC->GetViewportSize(W,H);
    if (!PC->GetMousePosition(X,Y) || !W || !H) return false;
    const float S=FMath::Min(W/1600.f,H/900.f);
    X=(X-W*.5f)/S+800;
    Y=(Y-H*.5f)/S+450;
    auto& M=Car.SettingsMenu;
    if (X>=1370 && Y>=840 && Y<=882) { Car.CloseSettings(); return false; }
    if (M.bDirty && ApplyBtn.Contains(V(X,Y))) { Car.SaveAndApplySettings(); return false; }
    if (Y>=25 && Y<=91 && Car.IsInMenu())
    {
        if (X>=470 && X<610) { Car.CloseSettings(); Car.FinishMenuPage(true); return false; }
        if (X>=620 && X<760) { Car.CloseSettings(); Car.FinishMenuPage(true); Car.OpenMenuPage(EPage::Vehicle); return false; }
        if (X>=770 && X<910) { Car.CloseSettings(); Car.FinishMenuPage(true); Car.OpenMenuPage(EPage::Track); return false; }
    }
    if (Y>=226 && Y<291)
    {
        for (int I=0;I<7;++I)
            if (FMath::Abs(X-Categories[I])<(I==2?120:90)) M.MoveCategory(I-M.Category);
        return false;
    }
    if (M.Category==int(ECategory::CameraDisplay))
    {
        for (int T=0;T<4;++T)
        {
            if (UpscaleTiles[T].Contains(V(X,Y)))
            {
                Car.ApplyUpscalingQuickControl(UpscaleIds[T],1);
                return false;
            }
        }
    }
    if (X<96 || X>936 || Y<315 || Y>=779) return false;
    const int Row=FirstRow(M)+int((Y-315)/58);
    if (Row>=M.RowCount()) return false;
    M.MoveSelection(Row-M.Selection);
    const auto* Def=FindOption(M.SelectedId());
    if (!Def) return false;
    if (Def->Kind==EOptionKind::Choice || Def->Kind==EOptionKind::Slider)
    {
        Car.AdjustSettingsDraft(Def->Id,X<750?-1:1);
        return false;
    }
    return true;
}
