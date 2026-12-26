#include "TourDisplayInternal.h"
#include "../Menu/TourMenuStage.h"

namespace TourUI
{
using namespace TourMenu;
FString GridRoleTag(ERaceMode Mode,int32 AiCount)
{
    if (Mode==ERaceMode::Spectate)
    {
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7EAF AI  \u00B7  %d \u8F86\u8F66"),AiCount)
            : FString::Printf(TEXT("AI ONLY  \u00B7  %d CARS"),AiCount);
    }
    if (Mode==ERaceMode::Race)
    {
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u73A9\u5BB6 + %d \u8F86 AI"),AiCount)
            : FString::Printf(TEXT("YOU + %d AI"),AiCount);
    }
    return TourLoc::Pick(TEXT("YOU ONLY  \u00B7  1 CAR"),TEXT("\u5355\u4EBA  \u00B7  1 \u8F86\u8F66"));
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
        const TCHAR* Names[]={
            TourLoc::Pick(TEXT("HOME"),TEXT("\u4E3B\u9875")),
            TourLoc::Pick(TEXT("GARAGE"),TEXT("\u8F66\u5E93")),
            TourLoc::Pick(TEXT("CIRCUIT"),TEXT("\u8D5B\u9053")),
            TourLoc::Pick(TEXT("SETTINGS"),TEXT("\u8BBE\u7F6E"))
        };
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
        Text(800,58,TourLoc::Pick(TEXT("IN-SESSION   \u00B7   SETTINGS"),TEXT("\u8D5B\u4E8B\u4E2D   \u00B7   \u8BBE\u7F6E")),13,Lime,320,true);
        Box(730,87,140,4,Lime,2);
    }
    Box(1331,54,8,8,Lime,4);
    Text(1354,58,TourLoc::Pick(TEXT("LOCAL DRIVER   /   01"),TEXT("\u672C\u5730\u8F66\u624B   /   01")),11,Paper,160);
}

void FPanel::Menu(const ATourDriver& Car) const
{
    const auto& M=Car.Menu;
    const auto& Vehicle=GetVehicle(M);
    const auto& TrackEntry=GetTrack(M);
    const bool Home=Car.MenuPage==EPage::Home, Garage=Car.MenuPage==EPage::Vehicle;
    const auto Focus=EFocus(M.Focus);
    const bool bZh=TourLoc::IsChinese();
    HeaderBar(int(Car.MenuPage),true);
    if (Home && Focus==EFocus::Settings)
    {
        GlassBox(Tabs[3]-66,36,132,44,RGB(0xdcff39,.12f),10,Lime);
        Text(Tabs[3],58,TourLoc::Pick(TEXT("SETTINGS"),TEXT("\u8BBE\u7F6E")),13,Lime,134,true);
    }
    const bool Track=Car.MenuPage==EPage::Track;
    const double TrackSec1Frac=TourTrackRegistry::ById(TrackEntry.CircuitId).SectorFractions[0];
    const FString TrackNameText=LocalizedTrackName(TrackEntry);
    const FString TrackCountryText=LocalizedTrackCountry(TrackEntry);
    const FString TrackLayoutTagText=LocalizedTrackLayoutTag(TrackEntry);
    const FString TrackDirText=LocalizedTrackDirection(TrackEntry);
    const FString TrackSummaryText=LocalizedTrackSummary(TrackEntry);
    const FString TrackBanner=FString::Printf(TEXT("%s     /     %s"),*TrackCountryText,*TrackLayoutTagText);
    const FString VehicleBanner=FString::Printf(TEXT("%s     /     %s"),*Vehicle.Brand,*LocalizedVehicleBannerTag(Vehicle));
    const C MutedText=RGB(0x64748b);
    const bool HeroCardFocused = (Home && Focus==EFocus::Vehicle) || (Track && Focus==EFocus::Track);
    GlassBox(60,119,493,Home?177:Track?176:126,RGB(0x07101a,.68f),17,HeroCardFocused?Lime:Edge);
    Text(84,147,Track?TrackBanner:VehicleBanner,13,Lime,365);
    if (Track && Tracks().Num()>1)
        Text(506,147,FString::Printf(TEXT("%02d / %02d"),WrapIndex(M.Track,Tracks().Num())+1,Tracks().Num()),11,Mist,64,true);
    Text(84,194,Track?TrackNameText:Vehicle.HeroTitle,40,Paper,368,false,(Track && bZh)?"Bold":"BoldItalic");
    if (Track)
    {
        if (Tracks().Num()>1) { Arrow(482,190,-1,Focus==EFocus::Track?Lime:Paper); Arrow(519,190,1,Focus==EFocus::Track?Lime:Paper); }
        const FString TrackStats = bZh
            ? FString::Printf(TEXT("%.3f km   \u00B7   %d \u5F2F   \u00B7   %.1f m \u843D\u5DEE   \u00B7   %s"),
                TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM,*TrackDirText)
            : FString::Printf(TEXT("%.3f KM   \u00B7   %d TURNS   \u00B7   %.1f M ELEV   \u00B7   %s"),
                TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM,*TrackEntry.Direction.ToUpper());
        Text(84,236,TrackStats,11,Mist,446);
        Text(84,268,TrackSummaryText,11,Paper,446);
    }
    if (Home)
    {
        if (Vehicles().Num()>1) { Arrow(482,185,-1,Focus==EFocus::Vehicle?Lime:Paper); Arrow(519,185,1,Focus==EFocus::Vehicle?Lime:Paper); }
        if (Focus==EFocus::Vehicle) Box(83,226,375,2,Lime);
    }
    if (!Track)
    {
        GlassBox(1252,125,288,50,Glass,25);
        Text(1396,150,FString::Printf(TEXT("%.0f kW     /     %.0f km/h"),Vehicle.PeakPowerKw,Vehicle.TopSpeedKph),16,Paper,258,true);
        const int N=Vehicle.Paints.Num();
        const FString ActivePaintName=LocalizedPaintName(GetPaint(M));
        if (Garage)
        {
            const bool VehFocused = Focus==EFocus::Vehicle;
            const bool PaintFocused = Focus==EFocus::Paint;
            GlassBox(60,729,551,94,Glass,16,VehFocused?Lime:Edge);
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
                if (On)
                {
                    Box(Card.X,Card.Y,Card.W,Card.H,Paper,10);
                    if (VehFocused) Box(Card.X+10.f,Card.Y,Card.W-20.f,4.f,Lime,2,1);
                }
                Text(Card.X+PadX,757,CardVeh.Brand,10,On?RGB(0x475569):Lime,TextW);
                Text(Card.X+PadX,787,CardVeh.HeroTitle,TitlePt,On?Ink:Paper,TextW,false,"BoldItalic");
            }
            GlassBox(625,729,571,94,Glass,44,PaintFocused?Lime:Edge);
            Text(655,758,bZh
                ? FString::Printf(TEXT("\u8F66\u6F06   %02d / %02d"),M.Paint+1,N)
                : FString::Printf(TEXT("PAINT   %02d / %02d"),M.Paint+1,N),11,Lime,148);
            Text(655,789,ActivePaintName,15,PaintFocused?Lime:Paper,148);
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
        if (Home) Text(418,269,ActivePaintName,12,Focus==EFocus::Paint?Lime:Paper,118);
    }
    else
    {
        GlassBox(1190,123,350,305,Glass,18);
        Map(1365,251,278,0.,nullptr,TrackEntry.CircuitId,TrackSec1Frac);
        Box(1216,372,298,1,Rule);
        const FString StatsLine = TrackEntry.ElevationGainM >= 1.0
            ? (bZh
                ? FString::Printf(TEXT("%.3f km   /   %d \u5F2F   /   %.1f m \u843D\u5DEE"),TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM)
                : FString::Printf(TEXT("%.3f KM   /   %d TURNS   /   %.1f M ELEV"),TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM))
            : (bZh
                ? FString::Printf(TEXT("%.3f km   /   %d \u5F2F   /   %d \u8BA1\u65F6\u6BB5"),TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.SectorCount)
                : FString::Printf(TEXT("%.3f KM   /   %d TURNS   /   %d SECTORS"),TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.SectorCount));
        Text(1365,399,StatsLine,12,Paper,306,true);

        // Circuit-only 3-view showcase camera selector (aligned beneath the 2D diagram card).
        const bool ViewFocused = Focus==EFocus::MapView;
        GlassBox(1190,442,350,98,Glass,16,ViewFocused?Lime:Edge);
        Text(1206,460,TourLoc::Pick(TEXT("CAMERA VIEW"),TEXT("\u8D5B\u9053\u89C6\u89D2")),10,Lime,180);
        GlassBox(1474,450,52,20,RGB(0xffffff,.08f),6,ViewFocused?Lime:Edge);
        Text(1500,460,TEXT("Y / V"),9,ViewFocused?Lime:Mist,46,true);
        for (int I=0;I<int(EMapView::Count);++I)
        {
            const float PillX=1202.f+I*111.f;
            const bool Active=I==int(M.MapView);
            if (Active) Box(PillX,478,104,30,ViewFocused?Lime:Paper,8);
            else GlassBox(PillX,478,104,30,RGB(0xffffff,.06f),8,Edge);
            Text(PillX+52.f,493,MapViewShortLabel(EMapView(I)),11,Active?Ink:Paper,94,true);
        }
        Text(1365,524,MapViewLocationCaption(M.MapView,&TrackEntry),10,Mist,326,true);
    }
    if (!Garage)
    {
        GlassBox(60,729,1136,94,Glass,16);
        const bool Solo=M.RaceMode==ERaceMode::Solo;
        const FString DiffText=Solo?FString(TEXT("\u2014")):CleanValue(TourSettings::ValueText(Car.Settings,TourSettings::ESettingId::AiDifficulty));
        if (Home)
        {
            if (Focus==EFocus::Track || Focus==EFocus::Variation)
                GlassBox(64,733,524,86,RGB(0xdcff39,.08f),12,Lime);
            if (Focus==EFocus::RaceMode)
                GlassBox(598,733,220,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::AICount && !Solo)
                GlassBox(822,733,168,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::Difficulty && !Solo)
                GlassBox(994,733,196,86,RGB(0xdcff39,.10f),12,Lime);

            Map(132,776,96,0.,nullptr,TrackEntry.CircuitId,TrackSec1Frac);
            Text(206,758,TrackNameText,20,Focus==EFocus::Track?Lime:Paper,296);
            if (Tracks().Num()>1) { Arrow(526,758,-1,Focus==EFocus::Track?Lime:Paper); Arrow(568,758,1,Focus==EFocus::Track?Lime:Paper); }
            if (TrackEntry.Variations.Num()>1)
            {
                Arrow(206,795,-1,Focus==EFocus::Variation?Lime:Paper); Arrow(382,795,1,Focus==EFocus::Variation?Lime:Paper);
                Text(293,795,LocalizedTrackVariationName(GetVariation(M)),12,Focus==EFocus::Variation?Lime:Mist,143,true);
            }
            else
            {
                const FString SubTrackLine = bZh
                    ? FString::Printf(TEXT("%s   \u00B7   %.3f km   \u00B7   %d \u5F2F   \u00B7   %.1f m"),
                        *TrackCountryText,TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM)
                    : FString::Printf(TEXT("%s   \u00B7   %.3f km   \u00B7   %d Turns   \u00B7   %.1f m"),
                        *TrackCountryText,TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount,TrackEntry.ElevationGainM);
                Text(206,795,SubTrackLine,12,Mist,366);
            }
            Box(592,747,1,58,Rule);
            Text(708,750,TourLoc::Pick(TEXT("SESSION   /   Y"),TEXT("\u6A21\u5F0F   /   Y")),10,Lime,190,true);
            Text(708,777,RaceModeLabel(M.RaceMode),16,Focus==EFocus::RaceMode?Lime:Paper,142,true);
            Arrow(620,777,-1,Focus==EFocus::RaceMode?Lime:Paper); Arrow(796,777,1,Focus==EFocus::RaceMode?Lime:Paper);
            Text(708,803,GridRoleTag(M.RaceMode,EffectiveAICount(M)),10,Mist,186,true);
            Text(906,759,M.RaceMode==ERaceMode::Spectate
                ? TourLoc::Pick(TEXT("AI CARS"),TEXT("AI \u8F66\u8F86"))
                : TourLoc::Pick(TEXT("OPPONENTS"),TEXT("AI \u8F66\u624B")),11,Solo?MutedText:Lime,160,true);
            Text(906,791,Solo?FString(TEXT("\u2014")):FString::Printf(TEXT("%02d"),EffectiveAICount(M)),18,Solo?MutedText:(Focus==EFocus::AICount?Lime:Paper),65,true);
            if (!Solo) { Arrow(850,791,-1,Focus==EFocus::AICount?Lime:Paper); Arrow(962,791,1,Focus==EFocus::AICount?Lime:Paper); }
            Text(1092,759,TourLoc::Pick(TEXT("DIFFICULTY"),TEXT("AI \u96BE\u5EA6")),11,Solo?MutedText:Lime,164,true);
            Text(1092,791,DiffText,17,Solo?MutedText:(Focus==EFocus::Difficulty?Lime:Paper),126,true);
            if (!Solo) { Arrow(1022,791,-1,Focus==EFocus::Difficulty?Lime:Paper); Arrow(1162,791,1,Focus==EFocus::Difficulty?Lime:Paper); }
        }
        else
        {
            if (Focus==EFocus::RaceMode)
                GlassBox(66,735,538,82,RGB(0xdcff39,.08f),12,Lime);
            if (Focus==EFocus::AICount && !Solo)
                GlassBox(616,733,368,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::Difficulty && !Solo)
                GlassBox(992,733,198,86,RGB(0xdcff39,.10f),12,Lime);

            const TCHAR* Modes[]={
                TourLoc::Pick(TEXT("Solo"),TEXT("\u5355\u4EBA\u7EC3\u4E60")),
                TourLoc::Pick(TEXT("Race vs AI"),TEXT("AI \u6BD4\u8D5B")),
                TourLoc::Pick(TEXT("AI Spectator"),TEXT("\u89C2\u6218"))
            };
            const TCHAR* Sub[]={
                TourLoc::Pick(TEXT("You only"),TEXT("\u4EC5\u73A9\u5BB6")),
                TourLoc::Pick(TEXT("You + AI"),TEXT("\u73A9\u5BB6 + AI")),
                TourLoc::Pick(TEXT("Watch AI only"),TEXT("\u4EC5\u89C2\u6218 AI"))
            };
            for (int I=0;I<3;++I)
            {
                const bool On=I==int(M.RaceMode);
                if (On)
                {
                    Box(72+I*174,741,170,70,Paper,10);
                    if (Focus==EFocus::RaceMode) Box(82+I*174,741,150,4,Lime,2,1);
                }
                Text(157+I*174,767,Modes[I],15,On?Ink:Paper,156,true);
                Text(157+I*174,791,Sub[I],10,On?RGB(0x475569):Mist,156,true);
            }
            Box(612,747,1,58,Rule);
            Text(806,759,M.RaceMode==ERaceMode::Spectate
                ? TourLoc::Pick(TEXT("AI CARS"),TEXT("AI \u8F66\u8F86"))
                : TourLoc::Pick(TEXT("OPPONENTS"),TEXT("AI \u8F66\u624B")),11,Solo?MutedText:Lime,210,true);
            Text(806,791,Solo?FString(TEXT("\u2014")):FString::Printf(TEXT("%02d"),EffectiveAICount(M)),20,Solo?MutedText:(Focus==EFocus::AICount?Lime:Paper),90,true);
            if (!Solo) { Arrow(722,791,-1,Focus==EFocus::AICount?Lime:Paper); Arrow(890,791,1,Focus==EFocus::AICount?Lime:Paper); }
            Box(988,747,1,58,Rule);
            Text(1092,759,TourLoc::Pick(TEXT("DIFFICULTY"),TEXT("AI \u96BE\u5EA6")),11,Solo?MutedText:Lime,168,true);
            Text(1092,791,DiffText,18,Solo?MutedText:(Focus==EFocus::Difficulty?Lime:Paper),136,true);
            if (!Solo) { Arrow(1018,791,-1,Focus==EFocus::Difficulty?Lime:Paper); Arrow(1166,791,1,Focus==EFocus::Difficulty?Lime:Paper); }
        }
    }
    const bool Hot = (Focus==EFocus::Start);
    Box(1216,729,324,94,Hot?Lime:Paper,16);
    const TCHAR* ActionLabel = (Home || Focus==EFocus::Start)
        ? (M.RaceMode==ERaceMode::Spectate
            ? TourLoc::Pick(TEXT("SPECTATE"),TEXT("\u8FDB\u5165\u89C2\u6218"))
            : M.RaceMode==ERaceMode::Race
                ? TourLoc::Pick(TEXT("START RACE"),TEXT("\u5F00\u59CB\u6BD4\u8D5B"))
                : TourLoc::Pick(TEXT("START DRIVE"),TEXT("\u5F00\u59CB\u9A7E\u9A76")))
        : TourLoc::Pick(TEXT("CONFIRM"),TEXT("\u786E\u8BA4"));
    Text(1244,776,ActionLabel,21,Ink,223,false,bZh?"Bold":"BoldItalic");
    Path({{1471,776},{1504,776}},Ink,3); Arrow(1502,776,1,Ink);
    GlassBox(60,840,1480,42,Glass,18);
    if (Home)
    {
        Text(84,861,TourLoc::Pick(
            TEXT("L1 R1  Tabs     LS / D-PAD  Navigate & Adjust     A  Select     Y  Mode     LT RT  Grid     RS  Orbit     START  Drive"),
            TEXT("L1/R1 \u5207\u9875    LS/\u65B9\u5411\u952E \u5BFC\u822A\u4E0E\u8C03\u8282    A \u786E\u8BA4    Y \u5207\u6A21\u5F0F    LT/RT \u8F66\u624B\u6570    RS \u65CB\u8F6C    START \u53D1\u8F66")),12,Paper,1160);
    }
    else if (Garage)
    {
        Text(84,861,TourLoc::Pick(
            TEXT("L1 R1  Tabs     LS / D-PAD  Car & Paint     LT RT  Car     RS  Orbit"),
            TEXT("L1/R1 \u5207\u9875    LS/\u65B9\u5411\u952E \u9009\u8F66\u4E0E\u8F66\u6F06    LT/RT \u5207\u8F66    RS \u65CB\u8F6C")),12,Paper,436);
        GlassBox(530,846,190,30,Car.bMenuDetails?RGB(0x162216,.92f):RGB(0xffffff,.06f),15,Car.bMenuDetails?Lime:Edge);
        Text(625,861,TourLoc::Pick(TEXT("TAB / X   Specs"),TEXT("TAB / X   \u53C2\u6570")),12,Car.bMenuDetails?Lime:Paper,170,true);
        Text(736,861,TourLoc::Pick(TEXT("A  Confirm     START  Drive"),TEXT("A \u786E\u8BA4    START \u53D1\u8F66")),12,Mist,240);
    }
    else
    {
        Text(84,861,Tracks().Num()>1
            ? TourLoc::Pick(
                TEXT("L1 R1  Tabs     LS / D-PAD  Navigate     LT RT  Circuit"),
                TEXT("L1/R1 \u5207\u9875    LS/\u65B9\u5411\u952E \u5BFC\u822A    LT/RT \u5207\u8D5B\u9053"))
            : TourLoc::Pick(
                TEXT("L1 R1  Tabs     LS / D-PAD  Navigate"),
                TEXT("L1/R1 \u5207\u9875    LS/\u65B9\u5411\u952E \u5BFC\u822A")),12,Paper,436);
        GlassBox(530,846,210,30,Car.bMenuDetails?RGB(0x162216,.92f):RGB(0xffffff,.06f),15,Car.bMenuDetails?Lime:Edge);
        Text(635,861,TourLoc::Pick(TEXT("TAB / X   Circuit Guide"),TEXT("TAB / X   \u8D5B\u9053\u6307\u5357")),12,Car.bMenuDetails?Lime:Paper,190,true);
        GlassBox(752,846,136,30,RGB(0xffffff,.06f),15,Edge);
        Text(820,861,TourLoc::Pick(TEXT("Y / V   View"),TEXT("Y / V   \u89C6\u89D2")),12,Paper,120,true);
        Text(902,861,TourLoc::Pick(TEXT("A  Confirm   START  Drive"),TEXT("A \u786E\u8BA4   START \u53D1\u8F66")),12,Mist,210);
    }
    if (Home && Car.bMenuQuitConfirm)
    {
        GlassBox(1342,846,188,30,RGB(0x2a180d,.92f),15,Amber);
        Text(1436,861,TourLoc::Pick(TEXT("A  Confirm  \u00B7  B  Cancel"),TEXT("A \u786E\u8BA4 \u00B7 B \u53D6\u6D88")),11,Amber,172,true);
    }
    else
    {
        if (Home && Focus==EFocus::Quit)
            GlassBox(1370,846,164,30,RGB(0xdcff39,.12f),15,Lime);
        Text(1390,861,Home
            ? TourLoc::Pick(TEXT("ESC  /  B    Quit"),TEXT("ESC / B  \u9000\u51FA"))
            : TourLoc::Pick(TEXT("ESC  /  B    Back"),TEXT("ESC / B  \u8FD4\u56DE")),12,Focus==EFocus::Quit?Lime:Paper,138);
    }
    if (HasStatus(M) && !Car.bMenuQuitConfirm) Text(Track?1118:986,861,M.Status,12,Lime,Track?248:360);
    if (Car.bMenuDetails)
    {
        if (Garage)
        {
            GlassBox(60,318,500,225,Glass,18);
            Text(85,356,TourLoc::Pick(TEXT("TECHNICAL DATA"),TEXT("\u8F66\u8F86\u53C2\u6570")),14,Lime,438);
            Text(85,405,LocalizedVehicleDrivetrain(Vehicle),22,Paper,440);
            Text(85,452,FString::Printf(TEXT("%.0f Nm   /   %.0f kg   /   0\u2013100   %.2f s"),Vehicle.TorqueNm,Vehicle.MassKg,Vehicle.ZeroTo100S),15,Mist,445);
            Text(85,503,Vehicle.CreditLine,12,Mist,445);
        }
        else
        {
            GlassBox(60,314,520,392,RGB(0x07101a,.90f),18);
            Text(85,342,TourLoc::Pick(TEXT("CIRCUIT GUIDE"),TEXT("\u8D5B\u9053\u6307\u5357")),13,Lime,210);
            Text(555-76,342,FString::Printf(TEXT("%s  \u00B7  %.3f km"),*TrackCountryText,TrackEntry.FiaLengthM*0.001),11,Mist,152,true);
            Text(85,374,LocalizedTrackVariationName(GetVariation(M)),20,Paper,468);
            const FString GuideMetaLine = bZh
                ? FString::Printf(TEXT("%d \u5F2F   \u00B7   %.1f m \u843D\u5DEE   \u00B7   %.1f\u2013%.1f m \u5BBD   \u00B7   %s"),
                    TrackEntry.CornerCount,TrackEntry.ElevationGainM,TrackEntry.MinWidthM,TrackEntry.MaxWidthM,*TrackDirText)
                : FString::Printf(TEXT("%d turns   \u00B7   %.1f m relief   \u00B7   %.1f\u2013%.1f m width   \u00B7   %s"),
                    TrackEntry.CornerCount,TrackEntry.ElevationGainM,TrackEntry.MinWidthM,TrackEntry.MaxWidthM,*TrackDirText);
            Text(85,406,GuideMetaLine,12,Mist,470);
            Text(85,436,TrackSummaryText,11,Paper,470);
            Box(85,458,470,1,Rule);
            Text(85,478,TourLoc::Pick(TEXT("KEY CORNERS & SECTORS"),TEXT("\u5173\u952E\u5F2F\u89D2\u4E0E\u8DEF\u6BB5")),11,Lime,260);
            const int32 MaxRows = FMath::Min(TrackEntry.Highlights.Num(), 6);
            for (int32 I=0; I<MaxRows; ++I)
            {
                const float RowY = 505.f + I * 32.f;
                const FCornerHighlight& Hl = TrackEntry.Highlights[I];
                Text(85,RowY,Hl.Code,10,Lime,58);
                Text(148,RowY,Hl.Name,11,Paper,148);
                Text(300,RowY,LocalizedCornerNote(TrackEntry,I),10,Mist,256);
            }
        }
    }
    if (Home && Car.bMenuQuitConfirm)
    {
        // Modal Quit Confirmation overlay (zero SBackgroundBlur; strictly preserves Wave B-1 <= 2 blur passes).
        Box(0,0,1600,900,RGB(0x050a12,.64f),0,8);
        GlassBox(540,320,520,256,RGB(0x09111c,.96f),18,RGB(0xffffff,.22f),9);
        Box(576,348,32,3,Amber,2,10);
        const FPanel Modal{Geo,List,Z+10};
        Modal.Text(576,380,TourLoc::Pick(TEXT("QUIT UNREALTOUR?"),TEXT("\u9000\u51FA UNREALTOUR\uFF1F")),26,Paper,448,false,bZh?"Bold":"BoldItalic");
        Modal.Text(576,418,TourLoc::Pick(
            TEXT("Exit to desktop? Your menu selections are saved automatically."),
            TEXT("\u786E\u5B9A\u9000\u51FA\u5230\u684C\u9762\uFF1F\u4F60\u7684\u83DC\u5355\u9009\u62E9\u5DF2\u81EA\u52A8\u4FDD\u5B58\u3002")),13,Mist,448,false,"Regular");
        Modal.Box(576,448,448,1,Rule);
        const bool bQuitSel = Car.bMenuQuitConfirmSelectQuit;
        const TCHAR* CancelLbl = TourLoc::Pick(TEXT("CANCEL"),TEXT("\u53D6\u6D88"));
        const TCHAR* QuitLbl = TourLoc::Pick(TEXT("QUIT GAME"),TEXT("\u9000\u51FA\u6E38\u620F"));
        if (!bQuitSel)
        {
            Modal.Box(576,476,210,54,Lime,12,0);
            Modal.Text(681,503,CancelLbl,16,Ink,190,true);
        }
        else
        {
            Modal.GlassBox(576,476,210,54,RGB(0xffffff,.06f),12,Edge,0);
            Modal.Text(681,503,CancelLbl,16,Paper,190,true);
        }
        if (bQuitSel)
        {
            Modal.Box(814,476,210,54,RGB(0xe84c52),12,0);
            Modal.Text(919,503,QuitLbl,16,Paper,190,true);
        }
        else
        {
            Modal.GlassBox(814,476,210,54,RGB(0xffffff,.06f),12,Edge,0);
            Modal.Text(919,503,QuitLbl,16,Mist,190,true);
        }
        Modal.Text(800,554,TourLoc::Pick(
            TEXT("LS / D-PAD  Choose     \u00B7     A / ENTER  Confirm     \u00B7     B / ESC  Cancel"),
            TEXT("LS / \u65B9\u5411\u952E \u9009\u62E9   \u00B7   A / Enter \u786E\u8BA4   \u00B7   B / Esc \u53D6\u6D88")),11,Mist,464,true);
    }
    if (Car.IsMenuStartTransitionPending())
    {
        // P2: 1-frame dark-glass transition banner (zero SBackgroundBlur; preserves Wave B-1 <= 2 blur passes).
        Box(0,0,1600,900,RGB(0x050a12,.68f),0,12);
        GlassBox(530,382,540,136,RGB(0x09111c,.96f),18,Lime,13);
        Box(566,408,42,3,Lime,2,14);
        const FPanel Banner{Geo,List,Z+14};
        Banner.Text(800,438,TourLoc::Pick(TEXT("PREPARING GRID..."),TEXT("\u6B63\u5728\u51C6\u5907\u53D1\u8F66\u683C...")),28,Paper,480,true,bZh?"Bold":"BoldItalic");
        const FString GridSub = FString::Printf(TEXT("%s   \u00B7   %s"),
            *TrackNameText.ToUpper(),
            *GridRoleTag(M.RaceMode, EffectiveAICount(M)));
        Banner.Text(800,482,GridSub,13,Mist,480,true);
    }
}
}
