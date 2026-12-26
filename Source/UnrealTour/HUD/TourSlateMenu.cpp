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

void FPanel::HeaderBar(int Selected,bool bInMenu) const
{
    GlassBox(60,25,1480,66,RGB(0x080f19,.74f),15);
    for (int I=0;I<3;++I) Path({{86.+I*13,69},{98.+I*13,46}},Lime,8);
    Text(139,58,TEXT("UNREALTOUR"),17,Paper,178,false,"BoldItalic");
    if (bInMenu)
    {
        GlassBox(414,45,40,26,RGB(0xffffff,.08f),7,Edge);
        Text(434,58,TEXT("L1"),11,Mist,32,true);
        const TCHAR* Names[]={TEXT("HOME"),TEXT("GARAGE"),TEXT("CIRCUIT"),TEXT("SETTINGS")};
        for (int I=0;I<4;++I)
        {
            Text(Tabs[I],58,Names[I],13,I==Selected?Lime:Paper,134,true);
            if (I==Selected) Box(Tabs[I]-34,87,68,4,Lime,2);
        }
        GlassBox(1076,45,40,26,RGB(0xffffff,.08f),7,Edge);
        Text(1096,58,TEXT("R1"),11,Mist,32,true);
    }
    else
    {
        Text(800,58,TEXT("IN-SESSION   ·   SETTINGS"),13,Lime,320,true);
        Box(730,87,140,4,Lime,2);
    }
    Box(1331,54,8,8,Lime,4);
    Text(1354,58,TEXT("LOCAL DRIVER   /   01"),11,Paper,160);
}

void FPanel::Menu(const ATourDriver& Car) const
{
    const auto& M=Car.Menu;
    const auto& Vehicle=GetVehicle(M);
    const auto& TrackEntry=GetTrack(M);
    const bool Home=Car.MenuPage==EPage::Home, Garage=Car.MenuPage==EPage::Vehicle;
    const auto Focus=EFocus(M.Focus);
    HeaderBar(int(Car.MenuPage),true);
    const bool Track=Car.MenuPage==EPage::Track;
    const double TrackSec1Frac=TourTrackRegistry::ById(TrackEntry.CircuitId).SectorFractions[0];
    const FString TrackBanner=FString::Printf(TEXT("%s     /     %s"),*TrackEntry.CountryTag,*TrackEntry.LayoutTag);
    const FString VehicleBanner=FString::Printf(TEXT("%s     /     %s"),*Vehicle.Brand,*Vehicle.BannerTag);
    const C MutedText=RGB(0x64748b);
    GlassBox(60,119,493,Home?177:Track?176:126,RGB(0x07101a,.68f),17);
    Text(84,147,Track?TrackBanner:VehicleBanner,13,Lime,365);
    if (Track && Tracks().Num()>1)
        Text(506,147,FString::Printf(TEXT("%02d / %02d"),WrapIndex(M.Track,Tracks().Num())+1,Tracks().Num()),11,Mist,64,true);
    Text(84,194,Track?TrackEntry.Name:Vehicle.HeroTitle,40,Paper,368,false,"BoldItalic");
    if (Track)
    {
        if (Tracks().Num()>1) { Arrow(482,190,-1); Arrow(519,190,1); }
        Text(84,236,FString::Printf(TEXT("%.3f KM   ·   %d TURNS   ·   %.1f M ELEV   ·   %s"),
            TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM,*TrackEntry.Direction.ToUpper()),11,Mist,446);
        Text(84,268,TrackEntry.CharacterSummary,11,Paper,446);
    }
    if (Home)
    {
        if (Vehicles().Num()>1) { Arrow(482,185,-1); Arrow(519,185,1); }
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
            const int32 NumVeh=Vehicles().Num();
            for (int32 I=0;I<NumVeh;++I)
            {
                const FGarageCardRect Card=ComputeGarageCardLayout(NumVeh,M.Vehicle,I);
                if (!Card.bVisible) continue;
                const bool On=I==M.Vehicle;
                const auto& CardVeh=Vehicles()[I];
                const float PadX=Card.W<200.f?12.f:18.f;
                const float TextW=FMath::Max(60.f,Card.W-2.f*PadX);
                const int32 TitlePt=Card.W<200.f?15:19;
                if (On) Box(Card.X,Card.Y,Card.W,Card.H,Paper,10);
                Text(Card.X+PadX,757,CardVeh.Brand,10,On?RGB(0x475569):Lime,TextW);
                Text(Card.X+PadX,787,CardVeh.HeroTitle,TitlePt,On?Ink:Paper,TextW,false,"BoldItalic");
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
            ? FString::Printf(TEXT("%.3f KM   /   %d TURNS   /   %.1f M ELEV"),TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM)
            : FString::Printf(TEXT("%.3f KM   /   %d TURNS   /   %d SECTORS"),TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.SectorCount);
        Text(1365,399,StatsLine,12,Paper,306,true);

        // Circuit-only 3-view showcase camera selector (aligned beneath the 2D diagram card).
        GlassBox(1190,442,350,98,Glass,16);
        Text(1206,460,TEXT("CAMERA VIEW"),10,Lime,180);
        GlassBox(1474,450,52,20,RGB(0xffffff,.08f),6,Edge);
        Text(1500,460,TEXT("Y / V"),9,Mist,46,true);
        for (int I=0;I<int(EMapView::Count);++I)
        {
            const float PillX=1202.f+I*111.f;
            const bool Active=I==int(M.MapView);
            if (Active) Box(PillX,478,104,30,Paper,8);
            else GlassBox(PillX,478,104,30,RGB(0xffffff,.06f),8,Edge);
            Text(PillX+52.f,493,MapViewShortLabel(EMapView(I)),11,Active?Ink:Paper,94,true);
        }
        Text(1365,524,MapViewLocationCaption(M.MapView,&TrackEntry),10,Mist,326,true);
    }
    if (!Garage)
    {
        GlassBox(60,729,1136,94,Glass,16);
        const bool Solo=M.RaceMode==ERaceMode::Solo;
        const FString DiffText=Solo?FString(TEXT("—")):CleanValue(TourSettings::ValueText(Car.Settings,TourSettings::ESettingId::AiDifficulty));
        if (Home)
        {
            Map(132,776,96,0.,nullptr,TrackEntry.CircuitId,TrackSec1Frac);
            Text(206,758,TrackEntry.Name,20,Focus==EFocus::Track?Lime:Paper,296);
            if (Tracks().Num()>1) { Arrow(526,758,-1); Arrow(568,758,1); }
            if (TrackEntry.Variations.Num()>1)
            {
                Arrow(206,795,-1); Arrow(382,795,1);
                Text(293,795,GetVariation(M).Name,12,Focus==EFocus::Variation?Lime:Mist,143,true);
            }
            else
            {
                Text(206,795,FString::Printf(TEXT("%s   ·   %.3f km   ·   %d Turns   ·   %.1f m"),
                    *TrackEntry.CountryTag,TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM),12,Mist,366);
            }
            Box(592,747,1,58,Rule);
            Text(708,750,TEXT("SESSION   /   R"),10,Lime,190,true);
            Text(708,777,RaceModeLabel(M.RaceMode),16,Paper,142,true);
            Arrow(620,777,-1); Arrow(796,777,1);
            Text(708,803,GridRoleTag(M.RaceMode,EffectiveAICount(M)),10,Mist,186,true);
            Text(906,759,M.RaceMode==ERaceMode::Spectate?TEXT("AI CARS   /   N"):TEXT("OPPONENTS   /   N"),11,Solo?MutedText:Lime,160,true);
            Text(906,791,Solo?FString(TEXT("—")):FString::Printf(TEXT("%02d"),EffectiveAICount(M)),18,Solo?MutedText:Paper,65,true);
            if (!Solo) { Arrow(850,791,-1); Arrow(962,791,1); }
            Text(1092,759,TEXT("DIFFICULTY   /   H"),11,Solo?MutedText:Lime,164,true);
            Text(1092,791,DiffText,17,Solo?MutedText:Paper,126,true);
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
            Text(806,759,M.RaceMode==ERaceMode::Spectate?TEXT("AI CARS   /   N"):TEXT("OPPONENTS   /   N"),11,Solo?MutedText:Lime,210,true);
            Text(806,791,Solo?FString(TEXT("—")):FString::Printf(TEXT("%02d"),EffectiveAICount(M)),20,Solo?MutedText:Paper,90,true);
            if (!Solo) { Arrow(722,791,-1); Arrow(890,791,1); }
            Box(988,747,1,58,Rule);
            Text(1092,759,TEXT("DIFFICULTY   /   H"),11,Solo?MutedText:Lime,168,true);
            Text(1092,791,DiffText,18,Solo?MutedText:Paper,136,true);
            if (!Solo) { Arrow(1018,791,-1); Arrow(1166,791,1); }
        }
    }
    const bool Hot=!Home || Focus==EFocus::Start;
    Box(1216,729,324,94,Hot?Lime:Paper,16);
    Text(1244,776,Home?(M.RaceMode==ERaceMode::Spectate?TEXT("SPECTATE"):M.RaceMode==ERaceMode::Race?TEXT("START RACE"):TEXT("START DRIVE")):TEXT("CONFIRM"),21,Ink,223,false,"BoldItalic");
    Path({{1471,776},{1504,776}},Ink,3); Arrow(1502,776,1,Ink);
    GlassBox(60,840,1480,42,Glass,18);
    if (Home)
    {
        Text(84,861,TEXT("L1 R1  Tabs     LS / D-PAD  Navigate     A  Select     Y / R  Mode     LT RT / N  Grid     H  Diff"),12,Focus==EFocus::Settings?Lime:Paper,848);
    }
    else if (Garage)
    {
        Text(84,861,TEXT("L1 R1  Tabs     LT RT / Q E  Car     LS / D-PAD  Paint"),12,Paper,432);
        GlassBox(530,846,190,30,Car.bMenuDetails?RGB(0x162216,.92f):RGB(0xffffff,.06f),15,Car.bMenuDetails?Lime:Edge);
        Text(625,861,TEXT("TAB / X   Specs"),12,Car.bMenuDetails?Lime:Paper,170,true);
        Text(740,861,TEXT("A  Confirm"),12,Mist,110);
    }
    else
    {
        Text(84,861,Tracks().Num()>1
            ? TEXT("L1 R1  Tabs     LT RT / Q E  Circuit     LS / D-PAD  Mode/Grid")
            : TEXT("L1 R1  Tabs     LS / D-PAD  Mode/Grid     H  Diff"),12,Paper,432);
        GlassBox(530,846,210,30,Car.bMenuDetails?RGB(0x162216,.92f):RGB(0xffffff,.06f),15,Car.bMenuDetails?Lime:Edge);
        Text(635,861,TEXT("TAB / X   Circuit Guide"),12,Car.bMenuDetails?Lime:Paper,190,true);
        GlassBox(752,846,136,30,RGB(0xffffff,.06f),15,Edge);
        Text(820,861,TEXT("Y / V   View"),12,Paper,120,true);
        Text(904,861,TEXT("A  Confirm"),12,Mist,96);
    }
    if (Home && Car.bMenuQuitConfirm)
    {
        GlassBox(1342,846,188,30,RGB(0x2a180d,.92f),15,Amber);
        Text(1436,861,TEXT("A  Quit  ·  B  Cancel"),11,Amber,172,true);
    }
    else
    {
        Text(1390,861,Home?TEXT("ESC  /  B    Quit"):TEXT("ESC  /  B    Back"),12,Focus==EFocus::Quit?Lime:Paper,138);
    }
    if (HasStatus(M)) Text(Track?1012:944,861,M.Status,12,Car.bMenuQuitConfirm?Amber:Lime,Track?356:386);
    if (Car.bMenuDetails)
    {
        if (Garage)
        {
            GlassBox(60,318,500,225,Glass,18);
            Text(85,356,TEXT("TECHNICAL DATA"),14,Lime,438);
            Text(85,405,Vehicle.Drivetrain,22,Paper,440);
            Text(85,452,FString::Printf(TEXT("%.0f Nm   /   %.0f kg   /   0–100   %.2f s"),Vehicle.TorqueNm,Vehicle.MassKg,Vehicle.ZeroTo100S),15,Mist,445);
            Text(85,503,Vehicle.CreditLine,12,Mist,445);
        }
        else
        {
            GlassBox(60,314,520,392,RGB(0x07101a,.90f),18);
            Text(85,342,TEXT("CIRCUIT GUIDE"),13,Lime,210);
            Text(555-76,342,FString::Printf(TEXT("%s  ·  %.3f KM"),*TrackEntry.CountryTag,TrackEntry.FiaLengthM*0.001),11,Mist,152,true);
            Text(85,374,GetVariation(M).Name,20,Paper,468);
            Text(85,406,FString::Printf(TEXT("%d turns   ·   %.1f m relief   ·   %.1f–%.1f m width   ·   %s"),
                TrackEntry.CornerCount,TrackEntry.ElevationGainM,TrackEntry.MinWidthM,TrackEntry.MaxWidthM,*TrackEntry.Direction),12,Mist,470);
            Text(85,436,TrackEntry.CharacterSummary,11,Paper,470);
            Box(85,458,470,1,Rule);
            Text(85,478,TEXT("KEY CORNERS & SECTORS"),11,Lime,260);
            const int32 MaxRows = FMath::Min(TrackEntry.Highlights.Num(), 6);
            for (int32 I=0; I<MaxRows; ++I)
            {
                const float RowY = 505.f + I * 32.f;
                const FCornerHighlight& Hl = TrackEntry.Highlights[I];
                Text(85,RowY,Hl.Code,10,Lime,58);
                Text(148,RowY,Hl.Name,11,Paper,148);
                Text(300,RowY,Hl.Note,10,Mist,256);
            }
        }
    }
}
}
