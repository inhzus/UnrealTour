#include "TourDisplayInternal.h"
#include "../Menu/TourMenuStage.h"

namespace TourUI
{
using namespace TourMenu;
namespace
{
    bool IsCjkChar(TCHAR Ch)
    {
        const uint32 Cp = static_cast<uint32>(Ch);
        return (Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF) ||
               (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF);
    }

    // Pixel-width-aware line wrapper supporting both space-delimited Latin and
    // character-wrapped CJK descriptions without squishing long Chinese paragraphs.
    TArray<FString> WrapDescriptionLines(const FString& Text, const TSharedRef<FSlateFontMeasure>& Measure,
        const FSlateFontInfo& Font, float MaxWidth, int32 MaxLines)
    {
        TArray<FString> Lines;
        if (Text.IsEmpty() || MaxLines <= 0) return Lines;

        // Tokenize into indivisible runs: ASCII/Latin word tokens, whitespace, and single CJK chars.
        TArray<FString> Tokens;
        const int32 Len = Text.Len();
        int32 I = 0;
        while (I < Len)
        {
            const TCHAR Ch = Text[I];
            if (FChar::IsWhitespace(Ch))
            {
                while (I < Len && FChar::IsWhitespace(Text[I])) ++I;
                Tokens.Add(TEXT(" "));
            }
            else if (IsCjkChar(Ch))
            {
                Tokens.Add(Text.Mid(I, 1));
                ++I;
            }
            else
            {
                const int32 Start = I;
                while (I < Len && !FChar::IsWhitespace(Text[I]) && !IsCjkChar(Text[I])) ++I;
                Tokens.Add(Text.Mid(Start, I - Start));
            }
        }

        FString Cur;
        for (const FString& Tok : Tokens)
        {
            if (Cur.IsEmpty() && Tok == TEXT(" ")) continue;
            const FString Candidate = Cur + Tok;
            if (!Cur.IsEmpty() && float(Measure->Measure(Candidate, Font).X) > MaxWidth)
            {
                Lines.Add(Cur.TrimEnd());
                if (Lines.Num() >= MaxLines) return Lines;
                Cur = (Tok == TEXT(" ")) ? FString() : Tok;
            }
            else
            {
                Cur = Candidate;
            }
        }
        const FString Tail = Cur.TrimEnd();
        if (!Tail.IsEmpty() && Lines.Num() < MaxLines)
        {
            Lines.Add(Tail);
        }
        return Lines;
    }

    const TCHAR* LocalizedCreditTag(const TCHAR* RawTag)
    {
        if (!TourLoc::IsChinese() || !RawTag) return RawTag ? RawTag : TEXT("");
        const FString Tag(RawTag);
        if (Tag == TEXT("CIRCUIT")) return TEXT("\u8D5B\u9053");
        if (Tag.Contains(TEXT("GT3"))) return TEXT("\u8F66\u8F86  \u00B7  GT3");
        if (Tag.Contains(TEXT("EV"))) return TEXT("\u8F66\u8F86  \u00B7  EV");
        if (Tag == TEXT("ENVIRONMENT")) return TEXT("\u573A\u666F\u73AF\u5883");
        if (Tag.Contains(TEXT("AUDIO"))) return TEXT("\u97F3\u9891  \u00B7  V10");
        return RawTag;
    }
}

FString FormatLiveUpscaling(const TourSettings::FUpscalingApplyResult& R)
{
    using TourSettings::EUpscaler;
    static const TCHAR* ModeNamesEn[]={
        TEXT("TSR Native"),TEXT("TSR Quality"),TEXT("TSR Balanced"),
        TEXT("DLSS Quality"),TEXT("DLSS Balanced"),TEXT("DLSS Perf")
    };
    static const TCHAR* ModeNamesZh[]={
        TEXT("TSR \u539F\u751F"),TEXT("TSR \u8D28\u91CF"),TEXT("TSR \u5E73\u8861"),
        TEXT("DLSS \u8D28\u91CF"),TEXT("DLSS \u5E73\u8861"),TEXT("DLSS \u6027\u80FD")
    };
    const int32 Idx=FMath::Clamp(int32(R.AppliedMode),0,int32(UE_ARRAY_COUNT(ModeNamesEn))-1);
    const TCHAR* ModeName = TourLoc::IsChinese() ? ModeNamesZh[Idx] : ModeNamesEn[Idx];
    FString Out=TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u5F53\u524D\u751F\u6548\uFF1A%s"),ModeName)
        : FString::Printf(TEXT("ACTIVE: %s"),ModeName);
    if (!R.bDlssActive)
        Out+=FString::Printf(TEXT(" (%.0f%%)"),R.AppliedScreenPercentage>0.f?R.AppliedScreenPercentage:100.f);
    if (R.bRayReconstructionActive) Out+=TEXT(" \u00B7 RR");
    if (R.bReflexActive) Out+=TEXT(" \u00B7 Reflex");
    if (R.AppliedFrameGeneration>=2) Out+=FString::Printf(TEXT(" \u00B7 FG %dx"),R.AppliedFrameGeneration);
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
    const bool bZh = TourLoc::IsChinese();
    const ETourInputDevice InputDev = TourInput::GetActiveDevice();
    const bool bPad = (InputDev == ETourInputDevice::Gamepad);
    HeaderBar(3,Car.IsInMenu());
    GlassBox(60,130,1480,680,RGB(0x09111c,.76f),22);
    Text(100,187,TourLoc::Pick(TEXT("Settings"),TEXT("\u8BBE\u7F6E")),38,Paper,430,false,bZh?"Bold":"BoldItalic");
    if (!IsCredits)
    {
        const bool bResetFocused = bZoneAct && M.ActionButton==ESettingsActionButton::ResetDefaults;
        const bool bApplyFocused = bZoneAct && M.ActionButton==ESettingsActionButton::ApplyAndSave;
        const TCHAR* ResetText = TourLoc::Pick(TEXT("RESET DEFAULTS"),TEXT("\u6062\u590D\u9ED8\u8BA4"));
        const TCHAR* ApplyText = TourLoc::Pick(TEXT("APPLY & SAVE"),TEXT("\u5E94\u7528\u5E76\u4FDD\u5B58"));
        const TCHAR* SavedText = TourLoc::Pick(TEXT("SAVED"),TEXT("\u5DF2\u4FDD\u5B58"));
        if (bResetFocused)
        {
            Box(ResetBtn.X,ResetBtn.Y,ResetBtn.W,ResetBtn.H,Lime,10);
        }
        else
        {
            GlassBox(ResetBtn.X,ResetBtn.Y,ResetBtn.W,ResetBtn.H,RGB(0x0d1724,.82f),10,Edge);
        }
        const TourInput::FPromptItem ResetItem{
            bPad ? ETourGlyph::PadX : ETourGlyph::KeyR,
            ETourGlyph::Count,
            ResetText,
            false
        };
        TourInput::DrawPromptStripSlate(
            *this, MakeArrayView(&ResetItem, 1),
            ResetBtn.X + 8.f, ResetBtn.Y + ResetBtn.H * 0.5f, ResetBtn.W - 16.f,
            bResetFocused ? Ink : Mist, 11.f, 0.84f, 0.f, true, bResetFocused, 2);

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
            const ETourGlyph ApplyGlyph = bApplyFocused
                ? (bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter)
                : (bPad ? ETourGlyph::PadY : ETourGlyph::KeyF);
            const TourInput::FPromptItem ApplyItem{ApplyGlyph, ETourGlyph::Count, ApplyText, false};
            TourInput::DrawPromptStripSlate(
                *this, MakeArrayView(&ApplyItem, 1),
                ApplyBtn.X + 8.f, ApplyBtn.Y + ApplyBtn.H * 0.5f, ApplyBtn.W - 16.f,
                Ink, 12.f, 0.88f, 0.f, true, true, 2);
        }
        else
        {
            GlassBox(ApplyBtn.X,ApplyBtn.Y,ApplyBtn.W,ApplyBtn.H,RGB(0x0b131e,.55f),10,RGB(0xffffff,.08f));
            Text(ApplyBtn.X+ApplyBtn.W*.5f,ApplyBtn.Y+ApplyBtn.H*.5f,SavedText,12,RGB(0x64748b),ApplyBtn.W-16,true);
        }
    }
    Text(1445,186,FString::Printf(TEXT("%02d  /  %02d"),M.Category+1,CategoryCount),14,Lime,90,true);
    TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadLT : ETourGlyph::KeyQ, 86.f, 258.f, 0.96f, false, bZoneCat, 2);
    for (int I=0;I<CategoryCount;++I)
    {
        if (I==M.Category && bZoneCat)
            GlassBox(Categories[I]-106,232,212,50,RGB(0xdcff39,.12f),10,Lime);
        const FString CatLbl = bZh ? FString(CategoryName(ECategory(I))) : FString(CategoryName(ECategory(I))).ToUpper();
        Text(Categories[I],258,FString::Printf(TEXT("%02d   %s"),I+1,*CatLbl),13,I==M.Category?Lime:Paper,212,true);
        if (I==M.Category) Box(Categories[I]-76,286,152,3,Lime);
    }
    TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadRT : ETourGlyph::KeyE, 1514.f, 258.f, 0.96f, false, bZoneCat, 2);
    Box(100,289,1400,1,Rule);
    if (IsCredits)
    {
#include "../Menu/TourCredits.inl"
        for (int I=0;I<5;++I)
        {
            const auto& Row=Entries[I];
            const int Y=307+96*I;
            GlassBox(96,Y,1408,88,RGB(0x050c15,.60f),11,RGB(0xffffff,.12f));
            Text(116,Y+25,LocalizedCreditTag(Row.Tag),12,Lime,173);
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
        const bool bIsGT3=M.Context.bIsGT3;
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
            return OptionLabel(Def.Id);
        };
        auto RowValue=[&](ESettingId Id) -> FString
        {
            if (Id==ESettingId::EscLevel && bIsGT3 && !M.Draft.bEscOverridden)
                return FString(TourLoc::Pick(TEXT("OFF"),TEXT("\u5173")));
            return CleanValue(ValueText(M.Draft,Id));
        };
        auto RowUnavailableBadge=[&](ESettingId /*Id*/) -> const TCHAR*
        {
            return TourLoc::Pick(TEXT("UNAVAILABLE"),TEXT("\u4E0D\u53EF\u7528"));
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
            Text(1012,340,bZh
                ? FString::Printf(TEXT("\u9009\u9879   %02d   /   %02d"),M.Selection+1,M.RowCount())
                : FString::Printf(TEXT("OPTION   %02d   /   %02d"),M.Selection+1,M.RowCount()),12,Lime,450);
            Text(1012,378,RowLabel(*D),22,Paper,468);
            const FSlateFontInfo DescFont = TourLoc::MakeSlateFont(13.f, FName(TEXT("Regular")));
            const int32 MaxLines = IsDisplayDlss ? 3 : 5;
            const TArray<FString> DescLines = WrapDescriptionLines(OptionDescription(D->Id), Measure, DescFont, 468.f, MaxLines);
            int Y = 416;
            for (const FString& Line : DescLines)
            {
                Text(1012,Y,Line,13,Mist,470,false,"Regular");
                Y += 22;
            }
            if (!SelAvail && !SelReason.IsEmpty())
            {
                const float BannerY=IsDisplayDlss?478.f:float(Y+12);
                GlassBox(1012,BannerY,476,34,RGB(0x2a180d,.88f),9,RGB(0xff9846,.55f));
                const FString LockedText = bZh
                    ? FString::Printf(TEXT("\u5DF2\u9501\u5B9A  \u00B7  %s"),*SelReason)
                    : FString::Printf(TEXT("LOCKED  \u00B7  %s"),*SelReason);
                Text(1026,BannerY+17,LockedText,11,Amber,448);
            }
            else if (D->Id==ESettingId::Upscaler && !Caps.bDlssAvailable && !SelReason.IsEmpty())
            {
                GlassBox(1012,478,476,34,RGB(0x1e2430,.85f),9,RGB(0xffffff,.16f));
                const FString DlssInfoText = bZh
                    ? FString::Printf(TEXT("DLSS \u63D0\u793A  \u00B7  %s"),*SelReason)
                    : FString::Printf(TEXT("DLSS INFO  \u00B7  %s"),*SelReason);
                Text(1026,495,DlssInfoText,11,Mist,448);
            }
        }
        if (IsDisplayDlss)
        {
            // Read-only live upscaling telemetry summary (no duplicate buttons; left list is the single source of truth).
            GlassBox(1012,524,476,210,RGB(0x050c15,.62f),14,RGB(0xffffff,.12f));
            Text(1028,546,TourLoc::Pick(TEXT("UPSCALING & LATENCY"),TEXT("\u8D85\u5206\u4E0E\u4F4E\u5EF6\u8FDF")),11,Lime,185);
            const FString LiveStatus=FormatLiveUpscaling(Car.LastUpscalingApply);
            const bool DlssLive=Car.LastUpscalingApply.bDlssActive;
            GlassBox(1214,533,260,26,RGB(0x0d1826,.92f),13,DlssLive?RGB(0xdcff39,.50f):RGB(0xffffff,.14f));
            Box(1226,543,6,6,DlssLive?Lime:Mist,3,1);
            Text(1240,546,LiveStatus,10,DlssLive?Paper:Mist,224);
            Box(1028,570,444,1,Rule);

            const TCHAR* RowNames[4]={
                TourLoc::Pick(TEXT("Upscaler"),TEXT("\u8D85\u5206\u6A21\u5F0F")),
                TourLoc::Pick(TEXT("NVIDIA Reflex"),TEXT("NVIDIA Reflex \u4F4E\u5EF6\u8FDF")),
                TourLoc::Pick(TEXT("Ray Reconstruction"),TEXT("DLSS \u5149\u7EBF\u91CD\u5EFA (RR)")),
                TourLoc::Pick(TEXT("Frame Generation"),TEXT("DLSS \u5E27\u751F\u6210 (FG)"))
            };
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
                const FString ValText=!TAvail
                    ? FString(TourLoc::Pick(TEXT("Unavailable"),TEXT("\u4E0D\u53EF\u7528")))
                    : CleanValue(ValueText(M.Draft,Tid));
                Text(1246,RY,ValText,12,!TAvail?Amber:(TActive?Lime:Paper),226);
            }
        }
        const bool StatusWarn=Car.SettingsStatus.StartsWith(TEXT("Save failed")) || Car.SettingsStatus.Contains(TEXT("Unavailable")) ||
            Car.SettingsStatus.Contains(TEXT("Requires")) || Car.SettingsStatus.Contains(TEXT("Disabled")) ||
            Car.SettingsStatus.StartsWith(TEXT("\u4FDD\u5B58\u5931\u8D25")) || Car.SettingsStatus.Contains(TEXT("\u4E0D\u53EF\u7528")) ||
            Car.SettingsStatus.Contains(TEXT("\u4E0D\u652F\u6301")) || Car.SettingsStatus.Contains(TEXT("\u4E0D\u9002\u7528")) ||
            Car.SettingsStatus.Contains(TEXT("\u9700\u8981"));
        const C StatusCol=Car.SettingsStatus.IsEmpty()?Mist:(StatusWarn?Amber:Lime);
        const FString DefaultHint = TourInput::SettingsDefaultHint(M.bDirty, InputDev);
        Text(1012,768,Car.SettingsStatus.IsEmpty()?DefaultHint:Car.SettingsStatus,12,StatusCol,476);
    }
    GlassBox(60,840,1480,42,Glass,18);
    const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildSettingsFooterItems(Car.IsInMenu(), IsCredits, InputDev);
    TourInput::DrawPromptStripSlate(*this, FooterItems, 84.f, 861.f, 1260.f, Paper, 11.f, 0.86f, 16.f, false, false, 2);
    const bool bBackFocused = bZoneAct && M.ActionButton==ESettingsActionButton::Back;
    if (bBackFocused)
    {
        Box(1366,846,166,30,Lime,15);
    }
    const TourInput::FPromptItem BackItem{
        bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc,
        ETourGlyph::Count,
        TourLoc::Pick(TEXT("Back"),TEXT("\u8FD4\u56DE")),
        false
    };
    TourInput::DrawPromptStripSlate(
        *this, MakeArrayView(&BackItem, 1),
        1372.f, 861.f, 154.f,
        bBackFocused ? Ink : Paper, 11.5f, 0.86f, 0.f, true, bBackFocused, 2);
}
}
