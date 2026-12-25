#include "TourDisplayInternal.h"
#include "../Menu/TourMenuStage.h"

namespace TourUI
{
using namespace TourMenu;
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
#include "../Menu/TourCredits.inl"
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
}
