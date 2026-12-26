#include "TourDisplayInternal.h"

namespace TourUI
{
int32 FPanel::DrawRaceOrder(const ATourDriver& Car,const ATourDriver* View) const
{
    const auto& Lap=View->Lap;
    const auto& Data=View->Instruments;
    const auto& Rows=Car.GetStandings();
    const bool Spectate=Car.IsSpectatorSession();
    const bool Multi=Car.IsMultiCarSession();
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
    return FocusRank;
}

void FPanel::DrawControlBar(const ATourDriver& Car,const ATourDriver* View,int32 FocusRank) const
{
    const bool Spectate=Car.IsSpectatorSession();
    if (Spectate)
    {
        // HUD V3: Spectate control bar shifted (+444, -106) to (492, 668, 615, 84) cleanly above the tri-panel strip.
        constexpr float DX=TourHudLayout::SpectateBarX-48.f;
        constexpr float DY=TourHudLayout::SpectateBarY-774.f;
        GlassBox(TourHudLayout::SpectateBarX,TourHudLayout::SpectateBarY,TourHudLayout::SpectateBarW,TourHudLayout::SpectateBarH,Glass,42);
        Arrow(80.f+DX,816.f+DY,-1); Arrow(631.f+DX,816.f+DY,1);
        Text(101.f+DX,816.f+DY,TEXT("Prev"),14,Paper,65);
        Box(162.f+DX,792.f+DY,1,48,Rule);
        Text(178.f+DX,799.f+DY,FString::Printf(TEXT("SPECTATING  /  P%02d"),FocusRank),10,Lime,136);
        Text(178.f+DX,831.f+DY,View->GetDriverIdentity().ShortCode,20,Paper,120,false,"BoldItalic");
        GlassBox(332.f+DX,789.f+DY,174,26,RGB(0xffffff,.08f),13,RGB(0xffffff,.18f));
        Text(419.f+DX,802.f+DY,PersonalityTag(View->GetDriverIdentity().Personality),11,Paper,154,true);
        Text(419.f+DX,834.f+DY,TEXT("TAB  [ ]  1–8  LB/RB"),11,Mist,184,true);
        Text(529.f+DX,816.f+DY,TEXT("Next car"),14,Paper,88);
    }
    else
    {
        // HUD V3: Drive control bar compacted to (48, 774, 408, 84) with 24px gap to the bottom-center tri-panel strip.
        GlassBox(TourHudLayout::DriveBarX,TourHudLayout::DriveBarY,TourHudLayout::DriveBarW,TourHudLayout::DriveBarH,Glass,16);
        Text(70.f,800.f,TEXT("M  Menu     V  View     RMB  Look"),13,Paper,364.f);
        Text(70.f,832.f,Car.IsManualDrive()?TEXT("F1  Settings     F3  Perf"):TEXT("F3  Perf"),13,Paper,364.f);
    }
}
}
