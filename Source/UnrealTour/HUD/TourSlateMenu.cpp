#include "TourDisplayInternal.h"
#include "TourSlateAIGrid.h"
#include "../Menu/TourBrandAssets.h"
#include "../Menu/TourMenuSafeFrame.h"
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
    if (Mode==ERaceMode::Race || AiCount>0)
    {
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u73A9\u5BB6 + %d \u8F86 AI"),AiCount)
            : FString::Printf(TEXT("YOU + %d AI"),AiCount);
    }
    return TourLoc::Pick(TEXT("SOLO  \u00B7  1 CAR"),TEXT("\u5355\u4EBA  \u00B7  1 \u8F86\u8F66"));
}

void FPanel::HeaderBar(int Selected,bool bInMenu) const
{
    GlassBox(60,25,1480,66,RGB(0x080f19,.74f),15);
    if (const FSlateBrush* LockupBrush = TourBrand::GetLockupDarkBrush())
    {
        FSlateDrawElement::MakeBox(
            List, Z + 1,
            At(TourBrand::HeaderLockupX, TourBrand::HeaderLockupY, TourBrand::HeaderLockupW, TourBrand::HeaderLockupH),
            LockupBrush, ESlateDrawEffect::None, FLinearColor::White);
    }
    else
    {
        // Graceful fallback when running headless (-nullrhi) or if brand texture is unavailable.
        for (int I=0;I<3;++I) Path({{86.+I*13,69},{98.+I*13,46}},Lime,8);
        Text(139,58,TEXT("UNREALTOUR"),17,Paper,178,false,"BoldItalic");
    }
    if (bInMenu)
    {
        const bool bPad = TourInput::IsGamepad();
        if (bPad)
        {
            TourInput::DrawGlyphSlate(*this, ETourGlyph::PadLB, 434.f, 58.f, 1.0f, false, false, 2);
        }
        else if (Selected == 0)
        {
            TourInput::DrawGlyphSlate(*this, ETourGlyph::KeyQ, 434.f, 58.f, 0.96f, false, false, 2);
        }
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
        if (bPad)
        {
            TourInput::DrawGlyphSlate(*this, ETourGlyph::PadRB, 1096.f, 58.f, 1.0f, false, false, 2);
        }
        else if (Selected == 0)
        {
            TourInput::DrawGlyphSlate(*this, ETourGlyph::KeyE, 1096.f, 58.f, 0.96f, false, false, 2);
        }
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
    const ETourInputDevice InputDev = TourInput::GetActiveDevice();
    const bool bPad = (InputDev == ETourInputDevice::Gamepad);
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
    GlassBox(TourMenuSafeFrame::HeroTitleCard.X, TourMenuSafeFrame::HeroTitleCard.Y,
        TourMenuSafeFrame::HeroTitleCard.W, Home?177:Track?TourMenuSafeFrame::HeroTitleCard.H:126,
        RGB(0x07101a,.68f),17,HeroCardFocused?Lime:Edge);
    Text(84,147,Track?TrackBanner:VehicleBanner,13,Lime,365);
    if (Track && Tracks().Num()>1)
        Text(506,147,FString::Printf(TEXT("%02d / %02d"),WrapIndex(M.Track,Tracks().Num())+1,Tracks().Num()),11,Mist,64,true);
    Text(84,194,Track?TrackNameText:Vehicle.HeroTitle,40,Paper,368,false,(Track && bZh)?"Bold":"BoldItalic");
    if (Track)
    {
        if (Tracks().Num()>1)
        {
            TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadLT : ETourGlyph::KeyLeft, 479.f, 190.f, 0.88f, false, Focus==EFocus::Track, 2);
            TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadRT : ETourGlyph::KeyRight, 521.f, 190.f, 0.88f, false, Focus==EFocus::Track, 2);
        }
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
        const FPaintVariant& ActivePaint=GetPaint(M);
        const FString ActivePaintName=LocalizedPaintName(ActivePaint);
        const FString ActiveCategoryTag=LocalizedPaintCategoryTag(ActivePaint);
        const C CategoryColor =
            ActivePaint.Kind == ELiveryKind::RaceLivery ? Lime :
            ActivePaint.Kind == ELiveryKind::MinimalistStripe ? Ice :
            IsMatteOrSatinPaint(ActivePaint) ? Mist : Paper;
        if (Garage)
        {
            const bool VehFocused = Focus==EFocus::Vehicle;
            const bool PaintFocused = Focus==EFocus::Paint;
            // Flanking LT/RT (Gamepad) or [<-]/[->] (KB/M) perched cleanly above the 3-car sliding dock.
            TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadLT : ETourGlyph::KeyLeft, 76.f, 709.f, 0.84f, false, VehFocused, 2);
            const FString SelectVehLabel = bZh
                ? FString::Printf(TEXT("\u5207\u6362\u8F66\u8F86   %02d / %02d"), WrapIndex(M.Vehicle, Vehicles().Num()) + 1, Vehicles().Num())
                : FString::Printf(TEXT("SELECT VEHICLE   %02d / %02d"), WrapIndex(M.Vehicle, Vehicles().Num()) + 1, Vehicles().Num());
            Text(335.f, 709.f, SelectVehLabel, 10, VehFocused ? Lime : Mist, 290.f, true);
            TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadRT : ETourGlyph::KeyRight, 595.f, 709.f, 0.84f, false, VehFocused, 2);

            // Contextual showroom orbit badge (RS on Gamepad, Drag hint on Mouse) perched above CTA.
            GlassBox(1334, 694, 206, 28, RGB(0x09111c, .80f), 14, Edge);
            const TourInput::FPromptItem OrbitItem{
                bPad ? ETourGlyph::PadRS : ETourGlyph::MouseDrag,
                ETourGlyph::Count,
                bPad
                    ? TourLoc::Pick(TEXT("Orbit Camera"), TEXT("\u65CB\u8F6C\u89C6\u89D2"))
                    : TourLoc::Pick(TEXT("Drag to Orbit"), TEXT("\u62D6\u52A8\u65CB\u8F6C")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&OrbitItem, 1), 1342.f, 708.f, 190.f, Mist, 10.5f, 0.80f, 0.f, true, false, 2);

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
            Text(650,756,bZh
                ? FString::Printf(TEXT("\u6D82\u88C5 %02d/%02d"),M.Paint+1,N)
                : FString::Printf(TEXT("LIVERY %02d/%02d"),M.Paint+1,N),10,Lime,96);
            // Crisp bilingual category micro-badge (WORKS / FACTORY / MATTE / STRIPE).
            const float TagPillX = 754.f;
            const float TagPillW = bZh ? 76.f : 72.f;
            StrokeBoxF(TagPillX, 747.f, TagPillW, 18.f, ScaleAlpha(CategoryColor, 0.14f), 9.f, ScaleAlpha(CategoryColor, 0.52f), 1.f, 1);
            Text(TagPillX + TagPillW * 0.5f, 756.f, ActiveCategoryTag, 8.5f, CategoryColor, TagPillW - 8.f, true);
            Text(650,790,ActivePaintName,14,PaintFocused?Lime:Paper,186);
        }
        for (int I=0;I<N;++I)
        {
            const FPaintVariant& Swatch = Vehicle.Paints[I];
            const FVector2D Ctr = ComputePaintSwatchCenter(Garage, I);
            const float X = float(Ctr.X), Y = float(Ctr.Y);
            if (I==M.Paint)
            {
                Box(X-19,Y-19,38,38,Focus==EFocus::Paint?Lime:Paper,19);
                Box(X-16,Y-16,32,32,Ink,16,1);
            }
            else
            {
                Box(X-15,Y-15,30,30,RGB(0xffffff,.34f),15,1);
            }
            // Base swatch disc
            Box(X-14,Y-14,28,28,Swatch.Color,14,2);
            if (Swatch.Kind == ELiveryKind::MinimalistStripe || Swatch.Kind == ELiveryKind::RaceLivery)
            {
                // Crisp 70/30 diagonal two-tone split showing Primary + AccentColor
                DrawCircleDiagonalSplit(X, Y, 13.8f, Swatch.AccentColor, 3);
                Path({{X-7.8f, Y+10.5f}, {X+10.5f, Y-7.8f}}, RGB(0xffffff, .28f), 1.0f, 4);
                if (Swatch.Kind == ELiveryKind::RaceLivery)
                {
                    // Motorsport checkered 2x2 accent notch distinguishing Works RaceLiveries at a glance
                    Box(X+4, Y-14, 10, 10, Ink, 2, 5);
                    Box(X+5, Y-13, 4, 4, Paper, 0, 6);
                    Box(X+9, Y-9, 4, 4, Paper, 0, 6);
                    Box(X+9, Y-13, 4, 4, Lime, 0, 6);
                }
            }
            else if (IsMatteOrSatinPaint(Swatch))
            {
                // Subtle frosted satin-matte sheen cue
                StrokeBoxF(X-11.5f, Y-11.5f, 23.f, 23.f, RGB(0xffffff, .06f), 11.5f, RGB(0xffffff, .22f), 1.f, 3);
                Box(X-6, Y-8, 12, 2, RGB(0xffffff, .18f), 1, 4);
            }
            else
            {
                // Glossy single-tone factory paint highlight arc
                Box(X-8, Y-9, 13, 3, RGB(0xffffff, .36f), 2, 3);
            }
        }
        if (Home)
        {
            Text(382,262,ActiveCategoryTag,8.5f,CategoryColor,156);
            Text(382,277,ActivePaintName,11.5f,Focus==EFocus::Paint?Lime:Paper,156);
        }
    }
    else
    {
        GlassBox(TourMenuSafeFrame::RightDiagramCard.X, TourMenuSafeFrame::RightDiagramCard.Y,
            TourMenuSafeFrame::RightDiagramCard.W, TourMenuSafeFrame::RightDiagramCard.H, Glass, 18);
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
        GlassBox(TourMenuSafeFrame::RightCameraCard.X, TourMenuSafeFrame::RightCameraCard.Y,
            TourMenuSafeFrame::RightCameraCard.W, TourMenuSafeFrame::RightCameraCard.H, Glass, 16, ViewFocused?Lime:Edge);
        Text(1206,460,TourLoc::Pick(TEXT("CAMERA VIEW"),TEXT("\u8D5B\u9053\u89C6\u89D2")),10,Lime,180);
        TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadY : ETourGlyph::KeyV, 1512.f, 460.f, 0.86f, false, ViewFocused, 2);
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
        const bool bNoAi = EffectiveAICount(M) == 0;
        const bool bFiniteLaps = UsesFiniteLaps(M.RaceMode);
        const FString LapsText = bFiniteLaps ? FString::Printf(TEXT("%02d"),EffectiveLapCount(M)) : FString(TEXT("\u2014"));
        const FString AiText = FString::Printf(TEXT("%02d"),EffectiveAICount(M));
        const FString DiffText = bNoAi ? FString(TEXT("\u2014")) : CleanValue(TourSettings::ValueText(Car.Settings,TourSettings::ESettingId::AiDifficulty));
        if (Home)
        {
            if (Focus==EFocus::Track || Focus==EFocus::Variation)
                GlassBox(64,733,382,86,RGB(0xdcff39,.08f),12,Lime);
            if (Focus==EFocus::RaceMode)
                GlassBox(454,733,200,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::LapCount && bFiniteLaps)
                GlassBox(660,733,150,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::AICount)
                GlassBox(816,733,180,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::Difficulty && !bNoAi)
                GlassBox(1002,733,188,86,RGB(0xdcff39,.10f),12,Lime);

            // Col 1: Circuit (64..446, W=382)
            Map(118,776,84,0.,nullptr,TrackEntry.CircuitId,TrackSec1Frac);
            Text(176,758,TrackNameText,19,Focus==EFocus::Track?Lime:Paper,Tracks().Num()>1?200:258);
            if (Tracks().Num()>1) { Arrow(394,758,-1,Focus==EFocus::Track?Lime:Paper); Arrow(428,758,1,Focus==EFocus::Track?Lime:Paper); }
            if (TrackEntry.Variations.Num()>1)
            {
                Arrow(176,795,-1,Focus==EFocus::Variation?Lime:Paper); Arrow(352,795,1,Focus==EFocus::Variation?Lime:Paper);
                Text(264,795,LocalizedTrackVariationName(GetVariation(M)),12,Focus==EFocus::Variation?Lime:Mist,143,true);
            }
            else
            {
                const FString SubTrackLine = bZh
                    ? FString::Printf(TEXT("%s \u00B7 %.3f km \u00B7 %d \u5F2F"),
                        *TrackCountryText,TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount)
                    : FString::Printf(TEXT("%s \u00B7 %.3f km \u00B7 %d Turns"),
                        *TrackCountryText,TrackEntry.FiaLengthM*0.001,TrackEntry.CornerCount);
                Text(176,795,SubTrackLine,11,Mist,262);
            }

            // Col 2: Session Mode (454..654, W=200, center=554)
            Box(450,747,1,58,Rule);
            const TourInput::FPromptItem SessionHdr{
                bPad ? ETourGlyph::PadY : ETourGlyph::KeyR,
                ETourGlyph::Count,
                TourLoc::Pick(TEXT("SESSION"), TEXT("\u6A21\u5F0F")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&SessionHdr, 1), 462.f, 750.f, 184.f, Lime, 10.f, 0.72f, 0.f, true, false, 2);
            Text(554,777,RaceModeLabel(M.RaceMode),16,Focus==EFocus::RaceMode?Lime:Paper,126,true);
            Arrow(474,777,-1,Focus==EFocus::RaceMode?Lime:Paper); Arrow(634,777,1,Focus==EFocus::RaceMode?Lime:Paper);
            Text(554,803,GridRoleTag(M.RaceMode,EffectiveAICount(M)),10,Mist,184,true);

            // Col 3: Laps (660..810, W=150, center=735)
            Box(657,747,1,58,Rule);
            Text(735,759,TourLoc::Pick(TEXT("LAPS"),TEXT("\u5708\u6570")),11,bFiniteLaps?Lime:MutedText,132,true);
            Text(735,791,LapsText,18,!bFiniteLaps?MutedText:(Focus==EFocus::LapCount?Lime:Paper),62,true);
            if (bFiniteLaps) { Arrow(686,791,-1,Focus==EFocus::LapCount?Lime:Paper); Arrow(784,791,1,Focus==EFocus::LapCount?Lime:Paper); }

            // Col 4: Opponents / AI Cars (816..996, W=180, center=906) — always active (Qualifying 00/01, + auto-upgrades to Race 02)
            Box(813,747,1,58,Rule);
            Text(906,759,M.RaceMode==ERaceMode::Spectate
                ? TourLoc::Pick(TEXT("AI CARS"),TEXT("AI \u8F66\u8F86"))
                : TourLoc::Pick(TEXT("OPPONENTS"),TEXT("AI \u8F66\u624B")),11,Lime,160,true);
            Text(906,791,AiText,18,Focus==EFocus::AICount?Lime:Paper,65,true);
            Arrow(848,791,-1,Focus==EFocus::AICount?Lime:Paper); Arrow(964,791,1,Focus==EFocus::AICount?Lime:Paper);

            // Col 5: Difficulty (1002..1190, W=188, center=1096)
            Box(999,747,1,58,Rule);
            Text(1096,759,TourLoc::Pick(TEXT("DIFFICULTY"),TEXT("AI \u96BE\u5EA6")),11,bNoAi?MutedText:Lime,164,true);
            Text(1096,791,DiffText,17,bNoAi?MutedText:(Focus==EFocus::Difficulty?Lime:Paper),114,true);
            if (!bNoAi) { Arrow(1024,791,-1,Focus==EFocus::Difficulty?Lime:Paper); Arrow(1168,791,1,Focus==EFocus::Difficulty?Lime:Paper); }
        }
        else
        {
            // CIRCUIT Bottom Dock (60..1196, W=1136): 3 Mode Pills | Laps | Opponents | Difficulty
            if (Focus==EFocus::RaceMode)
                GlassBox(66,735,494,82,RGB(0xdcff39,.08f),12,Lime);
            if (Focus==EFocus::LapCount && bFiniteLaps)
                GlassBox(568,733,192,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::AICount)
                GlassBox(770,733,208,86,RGB(0xdcff39,.10f),12,Lime);
            if (Focus==EFocus::Difficulty && !bNoAi)
                GlassBox(988,733,202,86,RGB(0xdcff39,.10f),12,Lime);

            // Enum order: Race = 0, Qualifying = 1, Spectate = 2
            const TCHAR* Modes[]={
                TourLoc::Pick(TEXT("Race"),TEXT("\u6B63\u8D5B")),
                TourLoc::Pick(TEXT("Qualifying"),TEXT("\u6392\u4F4D\u8D5B")),
                TourLoc::Pick(TEXT("Spectate"),TEXT("\u89C2\u6218"))
            };
            const TCHAR* Sub[]={
                TourLoc::Pick(TEXT("You + AI"),TEXT("\u73A9\u5BB6 + AI")),
                TourLoc::Pick(TEXT("Solo / 1 AI"),TEXT("\u5355\u4EBA / 1 AI")),
                TourLoc::Pick(TEXT("Watch AI only"),TEXT("\u4EC5\u89C2\u6218 AI"))
            };
            for (int I=0;I<3;++I)
            {
                const float PillX = 72.f + I * 163.f;
                const bool On = (I == int(M.RaceMode));
                if (On)
                {
                    Box(PillX,741,156,70,Paper,10);
                    if (Focus==EFocus::RaceMode) Box(PillX+10.f,741,136,4,Lime,2,1);
                }
                Text(PillX+78.f,767,Modes[I],15,On?Ink:Paper,144,true);
                Text(PillX+78.f,791,Sub[I],10,On?RGB(0x475569):Mist,144,true);
            }

            // Col 2: Laps (568..760, W=192, center=664)
            Box(562,747,1,58,Rule);
            Text(664,759,TourLoc::Pick(TEXT("LAPS"),TEXT("\u5708\u6570")),11,bFiniteLaps?Lime:MutedText,168,true);
            Text(664,791,LapsText,20,!bFiniteLaps?MutedText:(Focus==EFocus::LapCount?Lime:Paper),80,true);
            if (bFiniteLaps) { Arrow(604,791,-1,Focus==EFocus::LapCount?Lime:Paper); Arrow(724,791,1,Focus==EFocus::LapCount?Lime:Paper); }

            // Col 3: Opponents / AI Cars (770..978, W=208, center=874)
            Box(765,747,1,58,Rule);
            Text(874,759,M.RaceMode==ERaceMode::Spectate
                ? TourLoc::Pick(TEXT("AI CARS"),TEXT("AI \u8F66\u8F86"))
                : TourLoc::Pick(TEXT("OPPONENTS"),TEXT("AI \u8F66\u624B")),11,Lime,184,true);
            Text(874,791,AiText,20,Focus==EFocus::AICount?Lime:Paper,84,true);
            Arrow(806,791,-1,Focus==EFocus::AICount?Lime:Paper); Arrow(942,791,1,Focus==EFocus::AICount?Lime:Paper);

            // Col 4: Difficulty (988..1190, W=202, center=1089)
            Box(983,747,1,58,Rule);
            Text(1089,759,TourLoc::Pick(TEXT("DIFFICULTY"),TEXT("AI \u96BE\u5EA6")),11,bNoAi?MutedText:Lime,172,true);
            Text(1089,791,DiffText,18,bNoAi?MutedText:(Focus==EFocus::Difficulty?Lime:Paper),124,true);
            if (!bNoAi) { Arrow(1014,791,-1,Focus==EFocus::Difficulty?Lime:Paper); Arrow(1164,791,1,Focus==EFocus::Difficulty?Lime:Paper); }
        }
        if (!bNoAi)
        {
            TourAIGrid::DrawTriggerChip(*this, Car);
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
    if (bPad)
    {
        TourInput::DrawGlyphSlate(*this, ETourGlyph::PadA, 1248.f, 776.f, 1.15f, true, false, 2);
        Text(1272,776,ActionLabel,21,Ink,190,false,bZh?"Bold":"BoldItalic");
    }
    else
    {
        TourInput::DrawGlyphSlate(*this, ETourGlyph::KeyEnter, 1255.f, 776.f, 0.98f, true, false, 2);
        Text(1290,776,ActionLabel,20,Ink,174,false,bZh?"Bold":"BoldItalic");
    }
    Path({{1474,776},{1504,776}},Ink,3); Arrow(1502,776,1,Ink);
    GlassBox(60,840,1480,42,Glass,18);
    if (Home)
    {
        const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildMenuFooterItems(0, Tracks().Num() > 1, InputDev);
        TourInput::DrawPromptStripSlate(*this, FooterItems, 84.f, 861.f, 1180.f, Paper, 11.f, 0.86f, 16.f, false, false, 2);
    }
    else if (Garage)
    {
        const TArray<TourInput::FPromptItem> LeftItems = TourInput::BuildMenuFooterItems(1, Tracks().Num() > 1, InputDev);
        TourInput::DrawPromptStripSlate(*this, LeftItems, 84.f, 861.f, 434.f, Paper, 11.f, 0.84f, 14.f, false, false, 2);

        GlassBox(530,846,190,30,Car.bMenuDetails?RGB(0x162216,.92f):RGB(0xffffff,.06f),15,Car.bMenuDetails?Lime:Edge);
        const TourInput::FPromptItem SpecsItem{
            bPad ? ETourGlyph::PadX : ETourGlyph::KeyTab,
            ETourGlyph::Count,
            TourLoc::Pick(TEXT("Specs"),TEXT("\u53C2\u6570")),
            Car.bMenuDetails
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(&SpecsItem, 1), 536.f, 861.f, 178.f, Car.bMenuDetails?Lime:Paper, 11.f, 0.82f, 0.f, true, false, 2);

        TArray<TourInput::FPromptItem> RightItems;
        if (bPad)
        {
            RightItems.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
            RightItems.Add({ETourGlyph::PadStart, ETourGlyph::Count, TourLoc::Pick(TEXT("Drive"), TEXT("\u53D1\u8F66"))});
        }
        else
        {
            RightItems.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
        }
        TourInput::DrawPromptStripSlate(*this, RightItems, 736.f, 861.f, 250.f, Mist, 11.f, 0.84f, 14.f, false, false, 2);
    }
    else
    {
        const TArray<TourInput::FPromptItem> LeftItems = TourInput::BuildMenuFooterItems(2, Tracks().Num() > 1, InputDev);
        TourInput::DrawPromptStripSlate(*this, LeftItems, 84.f, 861.f, 434.f, Paper, 11.f, 0.84f, 14.f, false, false, 2);

        GlassBox(530,846,210,30,Car.bMenuDetails?RGB(0x162216,.92f):RGB(0xffffff,.06f),15,Car.bMenuDetails?Lime:Edge);
        const TourInput::FPromptItem GuideItem{
            bPad ? (EffectiveAICount(M) > 0 ? ETourGlyph::PadRS : ETourGlyph::PadX) : ETourGlyph::KeyTab,
            ETourGlyph::Count,
            TourLoc::Pick(TEXT("Circuit Guide"),TEXT("\u8D5B\u9053\u6307\u5357")),
            Car.bMenuDetails
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(&GuideItem, 1), 536.f, 861.f, 198.f, Car.bMenuDetails?Lime:Paper, 11.f, 0.82f, 0.f, true, false, 2);

        GlassBox(752,846,136,30,RGB(0xffffff,.06f),15,Edge);
        const TourInput::FPromptItem ViewItem{
            bPad ? ETourGlyph::PadY : ETourGlyph::KeyV,
            ETourGlyph::Count,
            TourLoc::Pick(TEXT("View"),TEXT("\u89C6\u89D2")),
            false
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(&ViewItem, 1), 758.f, 861.f, 124.f, Paper, 11.f, 0.82f, 0.f, true, false, 2);

        TArray<TourInput::FPromptItem> RightItems;
        if (bPad)
        {
            RightItems.Add({ETourGlyph::PadA, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
            RightItems.Add({ETourGlyph::PadStart, ETourGlyph::Count, TourLoc::Pick(TEXT("Drive"), TEXT("\u53D1\u8F66"))});
        }
        else
        {
            RightItems.Add({ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4"))});
        }
        TourInput::DrawPromptStripSlate(*this, RightItems, 902.f, 861.f, 212.f, Mist, 11.f, 0.84f, 12.f, false, false, 2);
    }
    if (Home && Car.bMenuQuitConfirm)
    {
        GlassBox(1294,846,238,30,RGB(0x2a180d,.92f),15,Amber);
        const TourInput::FPromptItem ConfirmStrip[2] = {
            {bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter, ETourGlyph::Count, TourLoc::Pick(TEXT("Confirm"), TEXT("\u786E\u8BA4")), false},
            {bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc, ETourGlyph::Count, TourLoc::Pick(TEXT("Cancel"), TEXT("\u53D6\u6D88")), false}
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(ConfirmStrip, 2), 1302.f, 861.f, 222.f, Amber, 10.5f, 0.78f, 12.f, true, false, 2);
    }
    else
    {
        if (Home && Focus==EFocus::Quit)
            GlassBox(1370,846,164,30,RGB(0xdcff39,.12f),15,Lime);
        const TourInput::FPromptItem ExitItem{
            bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc,
            ETourGlyph::Count,
            Home ? TourLoc::Pick(TEXT("Quit"),TEXT("\u9000\u51FA")) : TourLoc::Pick(TEXT("Back"),TEXT("\u8FD4\u56DE")),
            Home && Focus==EFocus::Quit
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(&ExitItem, 1), 1374.f, 861.f, 156.f, Focus==EFocus::Quit?Lime:Paper, 11.5f, 0.86f, 0.f, true, false, 2);
    }
    if (HasStatus(M) && !Car.bMenuQuitConfirm && !Car.IsAILineupOpen())
    {
        // Zero-blur floating dark-glass status toast above the session dock (shifts cleanly above AI Cars chip).
        const float ToastY = (!Garage && EffectiveAICount(M) > 0) ? 652.f : 690.f;
        GlassBox(620,ToastY,520,30,RGB(0x09111c,.94f),15,Lime,4);
        Box(636,ToastY+11.f,8,8,Lime,4,5);
        const FPanel ToastPanel{Geo,List,Z+5};
        ToastPanel.Text(886,ToastY+15.f,M.Status,12,Paper,476,true);
    }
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
        }
        else
        {
            Modal.GlassBox(576,476,210,54,RGB(0xffffff,.06f),12,Edge,0);
        }
        const TourInput::FPromptItem CancelBtnItem{
            bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc,
            ETourGlyph::Count,
            CancelLbl,
            false
        };
        TourInput::DrawPromptStripSlate(
            Modal, MakeArrayView(&CancelBtnItem, 1),
            586.f, 503.f, 190.f, !bQuitSel ? Ink : Paper, 15.f, 0.94f, 0.f, true, !bQuitSel, 1);

        if (bQuitSel)
        {
            Modal.Box(814,476,210,54,RGB(0xe84c52),12,0);
        }
        else
        {
            Modal.GlassBox(814,476,210,54,RGB(0xffffff,.06f),12,Edge,0);
        }
        const TourInput::FPromptItem QuitBtnItem{
            bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter,
            ETourGlyph::Count,
            QuitLbl,
            false
        };
        TourInput::DrawPromptStripSlate(
            Modal, MakeArrayView(&QuitBtnItem, 1),
            824.f, 503.f, 190.f, bQuitSel ? Paper : Mist, 15.f, 0.94f, 0.f, true, bQuitSel, 1);

        const TArray<TourInput::FPromptItem> ModalFooterItems = TourInput::BuildQuitConfirmFooterItems(InputDev);
        TourInput::DrawPromptStripSlate(Modal, ModalFooterItems, 560.f, 554.f, 480.f, Mist, 10.5f, 0.80f, 16.f, true, false, 1);
    }
    if (Car.IsAILineupOpen())
    {
        TourAIGrid::DrawOverlay(*this, Car);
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
