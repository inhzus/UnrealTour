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
    const bool IsCredits=M.Category==int(ECategory::Credits);
    const bool bZoneCat = M.FocusZone==ESettingsFocusZone::CategoryBar;
    const bool bZoneOpt = M.FocusZone==ESettingsFocusZone::Options;
    const bool bZoneAct = M.FocusZone==ESettingsFocusZone::Actions;
    HeaderBar(3,Car.IsInMenu());
    GlassBox(60,130,1480,680,RGB(0x09111c,.76f),22);
    Text(100,187,TEXT("Settings"),38,Paper,430,false,"BoldItalic");
    if (!IsCredits)
    {
        const bool bResetFocused = bZoneAct && M.ActionButton==ESettingsActionButton::ResetDefaults;
        const bool bApplyFocused = bZoneAct && M.ActionButton==ESettingsActionButton::ApplyAndSave;
        if (bResetFocused)
        {
            Box(ResetBtn.X,ResetBtn.Y,ResetBtn.W,ResetBtn.H,Lime,10);
            Text(ResetBtn.X+ResetBtn.W*.5f,ResetBtn.Y+ResetBtn.H*.5f,TEXT("RESET DEFAULTS (X/R)"),11,Ink,ResetBtn.W-12,true);
        }
        else
        {
            GlassBox(ResetBtn.X,ResetBtn.Y,ResetBtn.W,ResetBtn.H,RGB(0x0d1724,.82f),10,Edge);
            Text(ResetBtn.X+ResetBtn.W*.5f,ResetBtn.Y+ResetBtn.H*.5f,TEXT("RESET DEFAULTS (X/R)"),11,Mist,ResetBtn.W-12,true);
        }
        if (M.bDirty)
        {
            if (bApplyFocused)
            {
                Box(ApplyBtn.X-3,ApplyBtn.Y-3,ApplyBtn.W+6,ApplyBtn.H+6,Lime,12);
                Box(ApplyBtn.X,ApplyBtn.Y,ApplyBtn.W,ApplyBtn.H,Paper,10,1);
            }
            else
            {
                Box(ApplyBtn.X,ApplyBtn.Y,ApplyBtn.W,ApplyBtn.H,Lime,10);
            }
            Text(ApplyBtn.X+ApplyBtn.W*.5f,ApplyBtn.Y+ApplyBtn.H*.5f,TEXT("APPLY & SAVE (Y/F)"),13,Ink,ApplyBtn.W-12,true);
        }
        else
        {
            GlassBox(ApplyBtn.X,ApplyBtn.Y,ApplyBtn.W,ApplyBtn.H,RGB(0x0b131e,.55f),10,RGB(0xffffff,.08f));
            Text(ApplyBtn.X+ApplyBtn.W*.5f,ApplyBtn.Y+ApplyBtn.H*.5f,TEXT("SAVED"),12,RGB(0x64748b),ApplyBtn.W-16,true);
        }
    }
    Text(1445,186,FString::Printf(TEXT("%02d  /  %02d"),M.Category+1,CategoryCount),14,Lime,90,true);
    GlassBox(70,246,32,24,RGB(0xffffff,.08f),6,bZoneCat?Lime:Edge);
    Text(86,258,TEXT("LT"),10,bZoneCat?Lime:Mist,26,true);
    for (int I=0;I<CategoryCount;++I)
    {
        if (I==M.Category && bZoneCat)
            GlassBox(Categories[I]-106,232,212,50,RGB(0xdcff39,.12f),10,Lime);
        Text(Categories[I],258,FString::Printf(TEXT("%02d   %s"),I+1,*FString(CategoryName(ECategory(I))).ToUpper()),13,I==M.Category?Lime:Paper,212,true);
        if (I==M.Category) Box(Categories[I]-76,286,152,3,Lime);
    }
    GlassBox(1498,246,32,24,RGB(0xffffff,.08f),6,bZoneCat?Lime:Edge);
    Text(1514,258,TEXT("RT"),10,bZoneCat?Lime:Mist,26,true);
    Box(100,289,1400,1,Rule);
    if (IsCredits)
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
        const bool IsDisplayDlss=M.Category==int(ECategory::CameraDisplay);
        const bool bIsGT3=Car.IsGT3();
        auto RowAvailable=[&](ESettingId Id,FString* OutReason=nullptr) -> bool
        {
            if (Id==ESettingId::Upscaler)
            {
                if (OutReason && !Caps.bDlssAvailable) *OutReason=Caps.DlssUnavailableReason;
                return true;
            }
            return IsSettingAvailable(Id,M.Draft,Caps,bIsGT3,OutReason);
        };
        auto RowLabel=[&](const FOptionDef& Def) -> const TCHAR*
        {
            if (Def.Id==ESettingId::TcLevel)
                return bIsGT3 ? TEXT("TC1 Trigger (GT3)") : TEXT("eTCS Traction Control (EV)");
            return Def.Label;
        };
        auto RowValue=[&](ESettingId Id) -> FString
        {
            if (Id==ESettingId::EscLevel && bIsGT3 && !M.Draft.bEscOverridden)
                return TEXT("0% (GT3)");
            return CleanValue(ValueText(M.Draft,Id));
        };
        auto RowUnavailableBadge=[&](ESettingId Id) -> const TCHAR*
        {
            if (Id==ESettingId::VectorLevel && bIsGT3) return TEXT("N/A · GT3");
            if (Id==ESettingId::TcCutLevel && !bIsGT3) return TEXT("N/A · EV");
            return TEXT("UNAVAILABLE");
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
            const bool RowSel=I==M.Selection;
            const bool On=RowSel && bZoneOpt;
            FString RowReason;
            const bool Avail=RowAvailable(Id,&RowReason);
            if (On && Avail)
            {
                Box(96,Y-26,840,52,Paper,10);
                Box(96,Y-26,5,52,Lime,2,1);
            }
            else if (On && !Avail)
            {
                GlassBox(96,Y-26,840,52,RGB(0x182334,.94f),10,RGB(0xff9846,.45f));
                Box(96,Y-26,4,52,Amber,2,1);
            }
            else if (RowSel)
            {
                GlassBox(96,Y-26,840,52,RGB(0xffffff,.05f),10,Edge);
            }
            else Box(112,Y+28,809,1,Rule);
            const C LabelCol=!Avail?(On?Mist:MutedText):(On?Ink:Paper);
            Text(122,Y,RowLabel(*D),16,LabelCol,425);
            if (!Avail)
            {
                GlassBox(666,Y-14,168,28,RGB(0x0b121c,.75f),14,On?RGB(0xff9846,.55f):RGB(0xffffff,.10f));
                Text(750,Y,RowUnavailableBadge(Id),11,On?Amber:MutedText,148,true);
            }
            else
            {
                if (D->Kind==EOptionKind::Slider && D->Max > D->Min)
                {
                    const double Frac = FMath::Clamp((NumericValue(M.Draft,Id) - D->Min) / (D->Max - D->Min), 0.0, 1.0);
                    const float BarX = 636.f, BarY = Y + 14.f, BarW = 228.f, BarH = 3.f;
                    Box(BarX,BarY,BarW,BarH,On?RGB(0x10161d,.20f):RGB(0xffffff,.16f),2,1);
                    if (Frac > 0.001)
                        Box(BarX,BarY,FMath::Max(4.f,float(BarW*Frac)),BarH,On?RGB(0x10161d,.85f):Lime,2,2);
                }
                Arrow(599,Y,-1,On?Ink:Paper); Arrow(900,Y,1,On?Ink:Paper);
                Text(750,D->Kind==EOptionKind::Slider?Y-2.f:Y,RowValue(Id),15,On?Ink:Paper,251,true);
            }
        }
        Box(980,323,1,445,Rule);
        if (const auto* D=FindOption(M.SelectedId()))
        {
            FString SelReason;
            const bool SelAvail=RowAvailable(D->Id,&SelReason);
            Text(1012,340,FString::Printf(TEXT("OPTION   %02d   /   %02d"),M.Selection+1,M.RowCount()),12,Lime,450);
            Text(1012,378,RowLabel(*D),22,Paper,468);
            TArray<FString> Words;
            FString(D->Description).ParseIntoArrayWS(Words);
            FString Line;
            int Y=416;
            const int MaxLines=IsDisplayDlss?3:5;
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
                const float BannerY=IsDisplayDlss?478.f:float(Y+12);
                GlassBox(1012,BannerY,476,34,RGB(0x2a180d,.88f),9,RGB(0xff9846,.55f));
                Text(1026,BannerY+17,FString::Printf(TEXT("LOCKED  ·  %s"),*SelReason),11,Amber,448);
            }
            else if (D->Id==ESettingId::Upscaler && !Caps.bDlssAvailable && !SelReason.IsEmpty())
            {
                GlassBox(1012,478,476,34,RGB(0x1e2430,.85f),9,RGB(0xffffff,.16f));
                Text(1026,495,FString::Printf(TEXT("DLSS INFO  ·  %s"),*SelReason),11,Mist,448);
            }
            else if (D->Id==ESettingId::CountersteerAssist && Car.IsHardwareWheelConnected())
            {
                const float BannerY=float(Y+12);
                GlassBox(1012,BannerY,476,34,RGB(0x1e2430,.85f),9,RGB(0xffffff,.16f));
                Text(1026,BannerY+17,TEXT("WHEEL ACTIVE  ·  Bypassed on DirectInput8 steering wheel"),11,Mist,448);
            }
        }
        if (IsDisplayDlss)
        {
            // Read-only live upscaling telemetry summary (no duplicate buttons; left list is the single source of truth).
            GlassBox(1012,524,476,210,RGB(0x050c15,.62f),14,RGB(0xffffff,.12f));
            Text(1028,546,TEXT("UPSCALING & LATENCY"),11,Lime,185);
            const FString LiveStatus=FormatLiveUpscaling(Car.LastUpscalingApply);
            const bool DlssLive=Car.LastUpscalingApply.bDlssActive;
            GlassBox(1214,533,260,26,RGB(0x0d1826,.92f),13,DlssLive?RGB(0xdcff39,.50f):RGB(0xffffff,.14f));
            Box(1226,543,6,6,DlssLive?Lime:Mist,3,1);
            Text(1240,546,LiveStatus,10,DlssLive?Paper:Mist,224);
            Box(1028,570,444,1,Rule);

            const TCHAR* RowNames[4]={TEXT("Upscaler"),TEXT("NVIDIA Reflex"),TEXT("Ray Reconstruction"),TEXT("Frame Generation")};
            for (int T=0;T<4;++T)
            {
                const ESettingId Tid=UpscaleIds[T];
                const float RY=592.f+T*35.f;
                FString TReason;
                const bool TAvail=RowAvailable(Tid,&TReason);
                const bool TActive=(Tid==ESettingId::Upscaler && IsDlssUpscaler(M.Draft.Upscaler)) ||
                    (Tid==ESettingId::Reflex && M.Draft.bReflex) ||
                    (Tid==ESettingId::RayReconstruction && M.Draft.bRayReconstruction) ||
                    (Tid==ESettingId::FrameGeneration && M.Draft.FrameGeneration>=2);
                Text(1030,RY,RowNames[T],12,TAvail?Mist:MutedText,200);
                const FString ValText=!TAvail?FString(TEXT("Unavailable")):CleanValue(ValueText(M.Draft,Tid));
                Text(1246,RY,ValText,12,!TAvail?Amber:(TActive?Lime:Paper),226);
            }
        }
        const bool StatusWarn=Car.SettingsStatus.StartsWith(TEXT("Save failed")) || Car.SettingsStatus.Contains(TEXT("Unavailable")) ||
            Car.SettingsStatus.Contains(TEXT("Requires")) || Car.SettingsStatus.Contains(TEXT("Disabled"));
        const C StatusCol=Car.SettingsStatus.IsEmpty()?Mist:(StatusWarn?Amber:Lime);
        const FString DefaultHint=M.bDirty
            ?TEXT("Unsaved changes staged — click Apply & Save or press F.")
            :TEXT("Press R to stage factory defaults, or ESC / B to return.");
        Text(1012,768,Car.SettingsStatus.IsEmpty()?DefaultHint:Car.SettingsStatus,12,StatusCol,476);
    }
    GlassBox(60,840,1480,42,Glass,18);
    const TCHAR* FooterHint = IsCredits
        ? (Car.IsInMenu()
            ? TEXT("L1 R1  Tabs       LT RT / LS  Category")
            : TEXT("LT RT / LS  Category"))
        : (Car.IsInMenu()
            ? TEXT("L1 R1  Tabs     LT RT  Category     LS / D-PAD  Navigate & Adjust     A  Select     X / R  Reset     Y / F  Save")
            : TEXT("LT RT  Category     LS / D-PAD  Navigate & Adjust     A  Select     X / R  Reset     Y / F  Save"));
    Text(88,861,FooterHint,12,Paper,1250);
    const bool bBackFocused = bZoneAct && M.ActionButton==ESettingsActionButton::Back;
    if (bBackFocused)
    {
        Box(1366,846,166,30,Lime,15);
        Text(1449,861,TEXT("ESC / B  Back"),12,Ink,148,true);
    }
    else
    {
        Text(1380,861,TEXT("ESC  /  B    Back"),12,Paper,142);
    }
}
}
