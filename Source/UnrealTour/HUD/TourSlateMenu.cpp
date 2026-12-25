#include "TourDisplayInternal.h"
#include "../Menu/TourMenuStage.h"

namespace TourUI
{
using namespace TourMenu;
FString GridRoleTag(ERaceMode Mode,int32 AiCount)
{
    if (Mode==ERaceMode::Spectate) return FString::Printf(TEXT("AI ONLY  ·  %d CARS"),AiCount);
    if (Mode==ERaceMode::Race) return FString::Printf(TEXT("YOU + %d AI"),AiCount);
    return TEXT("YOU ONLY  ·  1 CAR");
}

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
    const auto& TrackEntry=GetTrack(M);
    const double TrackSec1Frac=TourTrackRegistry::ById(TrackEntry.CircuitId).SectorFractions[0];
    const FString TrackBanner=FString::Printf(TEXT("%s     /     %s"),*TrackEntry.CountryTag,*TrackEntry.LayoutTag);
    GlassBox(60,119,493,Home?177:Track?146:126,RGB(0x07101a,.68f),17);
    Text(84,147,Track?TrackBanner:GT?FString(TEXT("LAMBORGHINI     /     GT3")):FString(TEXT("XIAOMI     /     ELECTRIC")),13,Lime,412);
    Text(84,194,Track?TrackEntry.Name:GT?FString(TEXT("Huracán GT3")):FString(TEXT("SU7 Ultra")),40,Paper,379,false,"BoldItalic");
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
        Map(1365,251,278,0.,nullptr,TrackEntry.CircuitId,TrackSec1Frac);
        Box(1216,372,298,1,Rule);
        const FString StatsLine = TrackEntry.ElevationGainM >= 1.0
            ? FString::Printf(TEXT("%.3f KM     /     %d TURNS     /     %.0f M ELEV"),TrackEntry.LengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM)
            : FString::Printf(TEXT("%.3f KM     /     %d TURNS     /     %d SECTORS"),TrackEntry.LengthM*0.001,TrackEntry.CornerCount,TrackEntry.SectorCount);
        Text(1365,399,StatsLine,12,Paper,306,true);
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
            Map(132,776,96,0.,nullptr,TrackEntry.CircuitId,TrackSec1Frac);
            Text(208,757,TrackEntry.Name,20,Focus==EFocus::Track?Lime:Paper,300);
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
        Text(85,452,Garage?FString::Printf(TEXT("%.0f Nm   /   %.0f kg   /   0–100   %.2f s"),Vehicle.TorqueNm,Vehicle.MassKg,Vehicle.ZeroTo100S):MapViewDescription(M.MapView,&TrackEntry),15,Mist,445);
        Text(85,503,Garage?Vehicle.CreditLine:GetVariation(M).Description,12,Mist,445);
    }
}
}
