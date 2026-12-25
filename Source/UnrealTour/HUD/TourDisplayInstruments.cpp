#include "TourDisplayInternal.h"

namespace TourUI
{
FString Clock(double Seconds)
{
    const int Ms=FMath::RoundToInt(Seconds*1000.);
    return FString::Printf(TEXT("%d:%02d.%03d"),Ms/60000,Ms/1000%60,Ms%1000);
}

void FPanel::DrawLapTimerAndAlerts(const ATourDriver* View) const
{
    const auto& Lap=View->Lap;
    const auto& Data=View->Instruments;
    const bool Bad=!Lap.bValid && Lap.Elapsed>0.;
    GlassBox(1190,39,362,109,Glass,17);
    Text(1213,77,TEXT("LAP TIME"),12,Lime,99);
    Text(1418,76,Clock(Lap.Elapsed),28,Bad?Amber:Paper,210,true,"BoldItalic");
    Text(1213,122,TEXT("BEST"),11,Mist,56);
    Text(1270,122,Lap.Best>0?Clock(Lap.Best):FString(TEXT("--:--.---")),13,Paper,106);
    Text(1390,122,Data.Delta?FString::Printf(TEXT("%+.3f"),Data.Delta.GetValue()):TEXT("SPLIT  —"),13,Data.Delta.Get(0.)>0?Amber:Lime,140);
    if (Bad || View->bWrongWay || View->bRecovering)
    {
        Box(TourHudLayout::AlertBannerX,TourHudLayout::AlertBannerY,TourHudLayout::AlertBannerW,TourHudLayout::AlertBannerH,Amber,22);
        Text(TourHudLayout::AlertBannerX+TourHudLayout::AlertBannerW*.5f,TourHudLayout::AlertBannerY+TourHudLayout::AlertBannerH*.5f,
            View->bWrongWay?TEXT("WRONG WAY"):Bad?TEXT("LAP INVALID"):TEXT("RECOVERY"),16,Ink,TourHudLayout::AlertBannerW-22.f,true);
    }
}

void FPanel::DrawInstrumentCluster(const ATourDriver& Car,const ATourDriver* View) const
{
    const auto& Data=View->Instruments;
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
