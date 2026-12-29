#include "TourDisplayInternal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

namespace TourUI
{
namespace
{
#if WITH_DEV_AUTOMATION_TESTS
    FString GetHudPreviewArg()
    {
        FString Val;
        FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), Val, false);
        return Val;
    }
#endif
}

void FPanel::DrawMfdSlot(const ATourDriver& Car, const ATourDriver* View) const
{
    if (!View) View = &Car;
    const auto& Data = View->Instruments;
    const bool bIsGT3 = View->IsGT3();

    EMfdPage PinnedPage = GetMfdPinnedPage();
    FTourMfdTelemetry MfdData = Data.Mfd;
    FTourTelemetry PreviewData = Data;
    const FTourTelemetry* UseData = &Data;
    TArray<TourRace::FCarStanding> PreviewStandings;
    const TArray<TourRace::FCarStanding>* UseStandings = &Car.GetStandings();
    int32 UseFocusCarIndex = Car.GetFocusCarIndex();
    FContinuousDeltaSnapshot DeltaSnap = GetContinuousDeltaSnapshot(Data);
    int32 DisplayLap = View->Lap.Count + 1;
    int32 TotalLaps = Car.GetActiveLapGoal();
    double BestLapS = View->Lap.Best;
    double LastLapS = View->Lap.Last;
    double TrackLenM = Car.Route.Length * 0.01;

#if WITH_DEV_AUTOMATION_TESTS
    const FString PreviewMode = GetHudPreviewArg();
    if (PreviewMode.Equals(TEXT("mfd_elec"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("mfd_electronics"), ESearchCase::IgnoreCase))
    {
        PinnedPage = EMfdPage::Electronics;
        MfdData.bValid = true;
        MfdData.bVisible = true;
        MfdData.ActiveAlpha = 1.0f;
        MfdData.ActiveRemainS = 3.2f;
        MfdData.SelectedRow = ETourMfdRow::BrakeBias;
        MfdData.bBrakeBiasEditable = bIsGT3;
        MfdData.BrakeBiasBasePct = 61.0f;
        MfdData.BrakeBiasFrontPct = bIsGT3 ? 62.5f : 61.0f;
        MfdData.BrakeBiasDeltaPct = bIsGT3 ? 1.5f : 0.0f;
        MfdData.BrakeBiasMinPct = 55.0f;
        MfdData.BrakeBiasMaxPct = 67.0f;
        MfdData.TcTierIndex = 2;
        MfdData.TcLevel = 0.50f;
        MfdData.Tc2Level = bIsGT3 ? 0.60f : 0.0f;
        MfdData.AbsModeIndex = 3;
    }
    else if (PreviewMode.Equals(TEXT("mfd_tyres"), ESearchCase::IgnoreCase))
    {
        PinnedPage = EMfdPage::TyresBrakes;
        PreviewData.bHasValidSample = true;
        PreviewData.SampleStaleS = 0.016;
        const double Temps[4] = {92.0, 96.0, 84.0, 87.0};
        const double Press[4] = {184.8, 187.5, 181.3, 182.7}; // ~26.8 / 27.2 / 26.3 / 26.5 PSI
        const double Wears[4] = {0.08, 0.11, 0.06, 0.07};
        for (int32 I = 0; I < 4; ++I)
        {
            PreviewData.TireDisplay[I].bThermalValid = true;
            PreviewData.TireDisplay[I].bValid = true;
            PreviewData.TireDisplay[I].DisplayTempC = Temps[I];
            PreviewData.TireDisplay[I].OptimalLowC = 75.0;
            PreviewData.TireDisplay[I].OptimalHighC = 105.0;
            PreviewData.TireDisplay[I].PressureKPa = Press[I];
            PreviewData.TireDisplay[I].Wear = Wears[I];
        }
        PreviewData.BrakeDiscFrontC = 515.0;
        PreviewData.BrakePadFrontC = 372.0;
        PreviewData.BrakeFluidC = 148.0;
        PreviewData.BrakeFadeMin = 0.99;
        PreviewData.bBrakeWarning = false;
        UseData = &PreviewData;
    }
    else if (PreviewMode.Equals(TEXT("mfd_relative"), ESearchCase::IgnoreCase))
    {
        PinnedPage = EMfdPage::Relative;
        TrackLenM = 5891.0;
        UseFocusCarIndex = 0;
        PreviewStandings.SetNum(5);
        auto FillRow = [&](int32 Idx, int32 CarIdx, int32 Rank, int32 LapC, double StM, double GapS,
            ETourVehicleId Veh, const TCHAR* Code)
        {
            auto& R = PreviewStandings[Idx];
            R.CarIndex = CarIdx;
            R.Rank = Rank;
            R.LapCount = LapC;
            R.StationM = StM;
            R.GapToLeaderS = GapS;
            R.SpeedKph = 212.0;
            R.VehicleId = Veh;
            R.Identity.CarIndex = CarIdx;
            R.Identity.Role = (CarIdx == 0) ? TourRace::ECarRole::Human : TourRace::ECarRole::AI;
            R.Identity.ShortCode = Code;
            R.Identity.DisplayName = Code;
        };
        FillRow(0, 1, 1, 2, 1620.0, 0.000, ETourVehicleId::HuracanGt3, TEXT("ROS"));
        FillRow(1, 2, 2, 2, 1515.0, 1.820, ETourVehicleId::Porsche992Gt3R, TEXT("VER"));
        FillRow(2, 0, 3, 2, 1450.0, 2.940, ETourVehicleId::HuracanGt3, TEXT("PLY"));
        FillRow(3, 3, 4, 2, 1410.0, 3.620, ETourVehicleId::Su7Ultra, TEXT("LIN"));
        FillRow(4, 4, 5, 1, 1320.0, 5.150, ETourVehicleId::Porsche992Gt3R, TEXT("KAI"));
        UseStandings = &PreviewStandings;
    }
    else if (PreviewMode.Equals(TEXT("mfd_stint"), ESearchCase::IgnoreCase))
    {
        PinnedPage = EMfdPage::Stint;
        DisplayLap = 2;
        TotalLaps = 3;
        BestLapS = 118.412;
        LastLapS = 119.104;
        DeltaSnap.bHasReference = true;
        DeltaSnap.bDeltaValid = true;
        DeltaSnap.PredictedLapS = 118.068;
        DeltaSnap.BestSectorS[0] = 36.41;
        DeltaSnap.BestSectorS[1] = 48.20;
        DeltaSnap.BestSectorS[2] = 38.49;
    }
#endif

    const FMfdEffectivePageView Eff = EvaluateMfdEffectivePage(
        PinnedPage, MfdData,
        Car.Settings.bHud, Car.IsSpectatorSession(),
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.IsPauseMenuOpen(), Car.IsRaceResultsOpen(), Car.bInspect);
    if (!Eff.bVisible || Eff.Opacity <= 0.01f)
    {
        return;
    }

    const FPanel P = WithOpacityOffset(Eff.Opacity);
    const float PX = Eff.PanelRectDesign.X; // 1584.f
    const float PY = Eff.PanelRectDesign.Y; // 852.f
    const float PW = Eff.PanelRectDesign.W; // 304.f
    const float PH = Eff.PanelRectDesign.H; // 204.f
    const float HH = MfdHud::HeaderDesignH; // 28.f
    const float FH = MfdHud::FooterDesignH; // 24.f
    const float BodyY = PY + HH;            // 880.f
    const float FootY = PY + PH - FH;       // 1032.f

    // Opaque charcoal body (#151517) + header (#232326) + footer (#232326) + 1 px structural frame.
    P.HudBox(PX, PY, PW, PH, RaceHud::Surface, 0);
    P.HudBox(PX, PY, PW, HH, RaceHud::Header, 1);
    P.HudBox(PX, FootY, PW, FH, RaceHud::Header, 1);
    P.HudRuleH(PX, PY, PW, RaceHud::Rule, 2);
    P.HudRuleH(PX, BodyY, PW, RaceHud::Rule, 2);
    P.HudRuleH(PX, FootY, PW, RaceHud::Rule, 2);
    P.HudRuleH(PX, PY + PH - 1.f, PW, RaceHud::Rule, 2);
    P.HudRuleV(PX, PY, PH, RaceHud::Rule, 2);
    P.HudRuleV(PX + PW - 1.f, PY, PH, RaceHud::Rule, 2);
    P.HudBox(PX, PY, 3.f, HH, RaceHud::FocusAmber, 3);

    // Header: Active page title left, 4 compact page tabs right (ELC | TYR | REL | STN).
    P.HudText(PX + 11.f, PY + 19.f, MfdPageTitle(Eff.EffectivePage), 13.f, RaceHud::Primary, -1, "Bold", false, 3, 146.f, 10.f);

    static constexpr EMfdPage TabPages[4] = {
        EMfdPage::Electronics, EMfdPage::TyresBrakes, EMfdPage::Relative, EMfdPage::Stint
    };
    constexpr float TabW = 31.f;
    constexpr float TabGap = 2.f;
    const float TabsStartX = PX + PW - 8.f - (4.f * TabW + 3.f * TabGap);
    for (int32 T = 0; T < 4; ++T)
    {
        const bool bActive = (TabPages[T] == Eff.EffectivePage);
        const float TX = TabsStartX + float(T) * (TabW + TabGap);
        if (bActive)
        {
            P.HudBox(TX, PY + 4.f, TabW, HH - 8.f, RaceHud::FocusAmber, 2);
        }
        else
        {
            P.HudBox(TX, PY + 4.f, TabW, HH - 8.f, RGB(0xffffff, 0.06f), 2);
        }
        P.HudText(TX + TabW * 0.5f, PY + 18.f, MfdPageShortTab(TabPages[T]), 10.f,
            bActive ? RaceHud::Surface : RaceHud::Secondary, 0, "Bold", false, 3, TabW - 2.f, 8.5f);
    }

    FString FooterText;

    // =========================================================================
    // Page 1: ELECTRONICS (Physics 1.7 FTourMfdTelemetry live BB / TC / ABS)
    // =========================================================================
    if (Eff.EffectivePage == EMfdPage::Electronics)
    {
        const FMfdElectronicsView EV = EvaluateMfdElectronicsView(MfdData, *UseData, bIsGT3);
        FooterText = EV.FooterHint;
        constexpr float RowH = 48.f;
        const float RowTop0 = BodyY + 4.f;
        const TourHudLayout::FTourHudV4Palette Pal = TourHudLayout::GetHudV4Palette();
        for (int32 R = 0; R < 3; ++R)
        {
            const FMfdElectronicsRowView& RV = EV.Rows[R];
            const float RY = RowTop0 + float(R) * RowH;
            if (RV.bSelected)
            {
                const float FocusBoost = 0.22f + 0.30f * EV.FocusAlpha;
                P.HudBox(PX + 4.f, RY + 1.f, PW - 8.f, RowH - 3.f,
                    FMath::Lerp(RaceHud::Header, Pal.AbsActiveBg, FocusBoost * 0.55f), 1);
                P.HudBox(PX + 4.f, RY + 1.f, 3.f, RowH - 3.f,
                    RV.bEditable ? RaceHud::FocusAmber : RaceHud::Secondary, 2);
            }
            if (R > 0)
            {
                P.HudRuleH(PX + 10.f, RY, PW - 20.f, RaceHud::RowHairline, 1);
            }

            // Label left, live value + sub badge right
            P.HudText(PX + 14.f, RY + 20.f, RV.Label, 12.f,
                RV.bSelected ? RaceHud::Primary : RaceHud::Secondary, -1, "Bold", false, 3, 134.f, 9.5f);

            const FString ValDecor = (RV.bSelected && RV.bEditable)
                ? FString::Printf(TEXT("< %s >"), *RV.ValueText)
                : RV.ValueText;
            P.HudText(PX + PW - 68.f, RY + 20.f, ValDecor, 14.5f, RV.ValueColor, 1, "Bold", true, 3, 108.f, 10.5f);

            // Right sub-badge (delta / FIXED / TC1/TC2 / ACTIVE)
            const float BadgeX = PX + PW - 62.f;
            const C SubBg = (!RV.bEditable)
                ? RGB(0xffffff, 0.07f)
                : (RV.bSelected && EV.FocusAlpha > 0.05f ? ScaleAlpha(RaceHud::FocusAmber, 0.22f) : RGB(0xffffff, 0.08f));
            P.HudBox(BadgeX, RY + 6.f, 52.f, 18.f, SubBg, 2);
            P.HudText(BadgeX + 26.f, RY + 19.f, RV.SubText, 10.5f,
                RV.bEditable ? RV.ValueColor : RaceHud::Secondary, 0, "Bold", true, 3, 48.f, 8.5f);

            // Compact bottom progress bar inside row
            const float BarX = PX + 14.f;
            const float BarY = RY + 32.f;
            const float BarW = PW - 28.f;
            P.HudBox(BarX, BarY, BarW, 5.f, RaceHud::Socket, 2);
            if (RV.BarFill01 > 0.005f)
            {
                const C BarCol = !RV.bEditable
                    ? RaceHud::NeutralBar
                    : (RV.bSelected ? RaceHud::FocusAmber : RaceHud::Primary);
                P.HudBox(BarX, BarY, FMath::Max(3.f, BarW * RV.BarFill01), 5.f, BarCol, 3);
            }
        }
    }
    // =========================================================================
    // Page 2: TYRES & BRAKES (4-wheel temp / PSI / wear + brake thermal band)
    // =========================================================================
    else if (Eff.EffectivePage == EMfdPage::TyresBrakes)
    {
        const FMfdTyresBrakesView TV = EvaluateMfdTyresBrakesView(*UseData);
        FooterText = TV.FooterHint;
        constexpr float CellW = 140.f;
        constexpr float CellH = 47.f;
        constexpr float GapX = 8.f;
        constexpr float GapY = 6.f;
        const float GridX = PX + 8.f;
        const float GridY = BodyY + 6.f;

        for (int32 I = 0; I < 4; ++I)
        {
            const FMfdTyreCornerView& CV = TV.Corners[I];
            const int32 Col = I % 2;
            const int32 Row = I / 2;
            const float CX = GridX + float(Col) * (CellW + GapX);
            const float CY = GridY + float(Row) * (CellH + GapY);

            P.HudBox(CX, CY, CellW, CellH, RaceHud::Header, 1);
            P.HudBox(CX, CY, 3.f, CellH, CV.bDamaged ? RaceHud::Critical : CV.TempColor, 2);

            P.HudText(CX + 9.f, CY + 16.f, CV.CornerTag, 11.5f, RaceHud::Secondary, -1, "Bold", false, 3, 28.f, 9.5f);
            P.HudText(CX + CellW - 8.f, CY + 17.f, CV.TempText, 14.5f, CV.TempColor, 1, "Bold", true, 3, 78.f, 10.5f);

            P.HudText(CX + 9.f, CY + 33.f, CV.PressureText, 11.f, RaceHud::Primary, -1, "Regular", true, 3, 76.f, 9.f);
            P.HudText(CX + CellW - 8.f, CY + 33.f, CV.LifeText, 11.f,
                CV.LifeFrac01 < 0.35f ? RaceHud::Caution : RaceHud::Secondary, 1, "Bold", true, 3, 44.f, 9.f);

            // 3 px life micro-bar across cell bottom
            const float LifeBarX = CX + 8.f;
            const float LifeBarW = CellW - 16.f;
            P.HudBox(LifeBarX, CY + CellH - 6.f, LifeBarW, 3.f, RaceHud::Socket, 2);
            P.HudBox(LifeBarX, CY + CellH - 6.f, FMath::Max(2.f, LifeBarW * CV.LifeFrac01), 3.f,
                CV.LifeFrac01 < 0.35f ? RaceHud::Caution : RaceHud::Positive, 3);
        }

        // Front Brake Disc / Pad / Fluid thermal footer band (Y = BodyY + 109 .. FootY - 4)
        const float BrkY = GridY + 2.f * CellH + GapY + 4.f;
        const float BrkH = 38.f;
        P.HudBox(GridX, BrkY, PW - 16.f, BrkH, RaceHud::Header, 1);
        P.HudBox(GridX, BrkY, 3.f, BrkH, TV.BrakeStatusColor, 2);
        P.HudText(GridX + 9.f, BrkY + 14.f, TEXT("BRAKES"), 10.5f, RaceHud::Secondary, -1, "Bold", false, 3, 64.f, 9.f);
        P.HudText(GridX + PW - 24.f, BrkY + 14.f, TV.BrakeStatusText, 10.5f, TV.BrakeStatusColor, 1, "Bold", false, 3, 56.f, 9.f);

        P.HudText(GridX + 9.f, BrkY + 31.f, TV.DiscTempText, 11.5f, TV.DiscColor, -1, "Bold", true, 3, 92.f, 9.f);
        P.HudText(GridX + 106.f, BrkY + 31.f, TV.PadTempText, 11.5f, RaceHud::Primary, -1, "Regular", true, 3, 86.f, 9.f);
        P.HudText(GridX + PW - 24.f, BrkY + 31.f, TV.FluidTempText, 11.5f, RaceHud::Secondary, 1, "Regular", true, 3, 82.f, 9.f);
    }
    // =========================================================================
    // Page 3: RELATIVE (2 ahead + Focus + 2 behind live track-relative gap)
    // =========================================================================
    else if (Eff.EffectivePage == EMfdPage::Relative)
    {
        const FMfdRelativeView RV = EvaluateMfdRelativeView(*UseStandings, UseFocusCarIndex, TrackLenM);
        FooterText = RV.FooterHint;
        constexpr float RowH = 29.f;
        const float RowTop0 = BodyY + 3.f;
        for (int32 I = 0; I < RV.RowCount; ++I)
        {
            const FMfdRelativeRowView& Row = RV.Rows[I];
            const float RY = RowTop0 + float(I) * RowH;
            if (Row.bIsFocus)
            {
                P.HudBox(PX + 4.f, RY, PW - 8.f, RowH - 1.f, RaceHud::FocusAmber, 1);
            }
            else if (I > 0)
            {
                P.HudRuleH(PX + 8.f, RY, PW - 16.f, RaceHud::RowHairline, 1);
            }
            const C RowInk = Row.bIsFocus ? RaceHud::Surface : Row.TextColor;
            const C SubInk = Row.bIsFocus ? RaceHud::Surface : RaceHud::Secondary;
            P.HudText(PX + 12.f, RY + 20.f, Row.PosText, 13.f, RowInk, -1, "Bold", true, 3, 34.f, 10.f);
            P.HudText(PX + 52.f, RY + 20.f, Row.VehicleTag, 11.5f, SubInk, -1, "Bold", true, 3, 42.f, 9.5f);
            P.HudText(PX + 98.f, RY + 20.f, Row.DriverCode, 13.5f, RowInk, -1, "Bold", false, 3, 82.f, 10.f);
            P.HudText(PX + PW - 12.f, RY + 20.f, Row.GapText, 13.5f, RowInk, 1, "Regular", true, 3, 90.f, 10.f);
        }
        if (RV.bSoloSession)
        {
            P.HudText(PX + PW * 0.5f, BodyY + 86.f, RV.SoloMessage, 11.5f, RaceHud::Secondary, 0, "Bold", false, 3, PW - 24.f, 9.5f);
        }
    }
    // =========================================================================
    // Page 4: STINT (Lap pace, S1/S2/S3 bests, Damage & Compound/SOC)
    // =========================================================================
    else if (Eff.EffectivePage == EMfdPage::Stint)
    {
        const FMfdStintView SV = EvaluateMfdStintView(
            *UseData, DeltaSnap, DisplayLap, TotalLaps, View->Lap.Elapsed, BestLapS, LastLapS, bIsGT3);
        FooterText = SV.FooterHint;

        const float IX = PX + 10.f;
        const float IW = PW - 20.f;

        // Top 2x2 Lap Pace grid (LAP / BEST / LAST / PRED)
        P.HudBox(IX, BodyY + 6.f, IW, 58.f, RaceHud::Header, 1);
        P.HudText(IX + 8.f, BodyY + 24.f, SV.LapText, 13.5f, RaceHud::FocusAmber, -1, "Bold", true, 3, 128.f, 10.f);
        P.HudText(IX + IW - 8.f, BodyY + 24.f, FString::Printf(TEXT("BEST  %s"), *SV.BestLapText),
            12.5f, RaceHud::Primary, 1, "Bold", true, 3, 148.f, 9.5f);
        P.HudRuleH(IX + 8.f, BodyY + 34.f, IW - 16.f, RaceHud::RowHairline, 2);
        P.HudText(IX + 8.f, BodyY + 54.f, FString::Printf(TEXT("LAST  %s"), *SV.LastLapText),
            12.f, RaceHud::Secondary, -1, "Regular", true, 3, 136.f, 9.5f);
        P.HudText(IX + IW - 8.f, BodyY + 54.f, FString::Printf(TEXT("PRED  %s"), *SV.PredLapText),
            12.f, RaceHud::Positive, 1, "Bold", true, 3, 136.f, 9.5f);

        // Sector Bests 3-column band
        const float SecY = BodyY + 70.f;
        const float SecW = (IW - 8.f) / 3.f;
        for (int32 S = 0; S < 3; ++S)
        {
            const float SX = IX + float(S) * (SecW + 4.f);
            P.HudBox(SX, SecY, SecW, 28.f, RaceHud::Header, 1);
            P.HudText(SX + SecW * 0.5f, SecY + 19.f, SV.SectorTexts[S], 11.5f, RaceHud::Primary, 0, "Bold", true, 3, SecW - 6.f, 9.f);
        }

        // Bottom Condition / Damage / Compound band
        const float CondY = BodyY + 104.f;
        P.HudBox(IX, CondY, IW, 42.f, RaceHud::Header, 1);
        P.HudBox(IX, CondY, 3.f, 42.f, SV.DamageColor, 2);
        P.HudText(IX + 10.f, CondY + 17.f, SV.DamageLabel, 10.5f, RaceHud::Secondary, -1, "Bold", false, 3, 72.f, 9.f);
        P.HudText(IX + IW - 8.f, CondY + 17.f, SV.DamageValue, 11.5f, SV.DamageColor, 1, "Bold", false, 3, 186.f, 9.5f);
        P.HudText(IX + 10.f, CondY + 35.f, SV.ConditionRightText, 11.5f, RaceHud::Primary, -1, "Bold", false, 3, IW - 18.f, 9.5f);
    }

    // Bottom footer hint (100% English)
    P.HudText(PX + PW * 0.5f, FootY + 16.f, FooterText, 10.5f, RaceHud::Secondary, 0, "Bold", false, 3, PW - 16.f, 8.5f);
}

void FPanel::DrawSpectateBroadcast(const ATourDriver& Car, const ATourDriver* View) const
{
    if (!View) View = &Car;
    const auto& Data = View->Instruments;
    const auto& Rows = Car.GetStandings();
    const TourRace::FDriverIdentity& FocusId = View->GetDriverIdentity();
    const bool bGridHold = Car.IsStartHoldActive() && Car.GetRaceElapsedSeconds() <= 0.01;

    int32 FocusRank = 1;
    double FocusGapS = 0.0;
    double FocusIntS = 0.0;
    int32 FocusLapsBehind = 0;
    int32 FocusRowIdx = INDEX_NONE;
    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        if (Rows[I].CarIndex == Car.GetFocusCarIndex())
        {
            FocusRowIdx = I;
            FocusRank = Rows[I].Rank;
            FocusGapS = Rows[I].GapToLeaderS;
            FocusLapsBehind = Rows[I].LapsBehind;
            if (I > 0 && Rows[I].LapsBehind == Rows[I - 1].LapsBehind)
            {
                FocusIntS = FMath::Max(0.0, Rows[I].GapToLeaderS - Rows[I - 1].GapToLeaderS);
            }
            break;
        }
    }

    FBroadcastLowerThirdInput LTIn;
    LTIn.Rank = FocusRank;
    LTIn.TotalCars = FMath::Max(1, Rows.Num());
    LTIn.RacingNumber = (FocusId.Role == TourRace::ECarRole::AI)
        ? TourRace::AiSlotRacingNumber(FMath::Max(0, FocusId.GridSlot > 0 ? FocusId.GridSlot - 1 : FocusId.CarIndex))
        : FMath::Max(1, FocusId.GridSlot > 0 ? FocusId.GridSlot : (FocusId.CarIndex + 1));
    LTIn.DriverNameEn = FocusId.DisplayName;
    LTIn.Archetype = FocusId.Archetype;
    LTIn.bCustomDriverDNA = FocusId.bCustomDriverDNA;
    LTIn.bIsAiDriver = (FocusId.Role == TourRace::ECarRole::AI);
    LTIn.VehicleId = View->Vehicle().Model;
    LTIn.TireCompound = Data.Weather.bValid ? Data.Weather.ActiveCompound : ETourTireCompound::Slick;
    LTIn.bIsGT3 = View->IsGT3();
    LTIn.Gear = Data.Gear;
    LTIn.SpeedKph = Data.SignedSpeedKph;
    LTIn.Rpm = Data.Rpm;
    LTIn.RedlineRpm = Data.DisplayRedline;
    LTIn.BrakeInput = View->BrakeInput;
    LTIn.ThrottleInput = View->ThrottleInput;
    LTIn.CurrentLap = View->Lap.Count + 1;
    LTIn.TotalLaps = Car.GetActiveLapGoal();
    LTIn.BestLapS = View->Lap.Best;
    LTIn.GapToLeaderS = FocusGapS;
    LTIn.IntervalToAheadS = FocusIntS;
    LTIn.LapsBehind = FocusLapsBehind;
    LTIn.bGridHold = bGridHold;
    LTIn.bStale = Data.IsStale();
    LTIn.bTvCameraActive = Car.IsTvBroadcastCameraActive();
    LTIn.bTvAutoBattle = Car.IsTvAutoBattleEnabled();
    LTIn.bTvManualHold = Car.IsTvManualOverrideHoldActive();
    LTIn.CameraTag = TEXT("CHASE");

    TArray<TourRace::FCarStanding> BattleRows = Rows;
    int32 BattleFocusCarIdx = Car.GetFocusCarIndex();
    bool bBattleGridHold = bGridHold;
    bool bPreviewTvBadge = false;

#if WITH_DEV_AUTOMATION_TESTS
    const FString PreviewMode = GetHudPreviewArg();
    if (PreviewMode.Equals(TEXT("broadcast"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase))
    {
        LTIn.Rank = 2;
        LTIn.TotalCars = 8;
        LTIn.RacingNumber = 83;
        LTIn.DriverNameEn = TEXT("Marco Rossi");
        LTIn.Archetype = TourAI::EDriverArchetype::ApexHunter;
        LTIn.bIsAiDriver = true;
        LTIn.VehicleId = ETourVehicleId::HuracanGt3;
        LTIn.TireCompound = ETourTireCompound::Slick;
        LTIn.bIsGT3 = true;
        LTIn.Gear = 4;
        LTIn.SpeedKph = 238.0;
        LTIn.Rpm = 7620.0;
        LTIn.RedlineRpm = 8600.0;
        LTIn.BrakeInput = 0.0f;
        LTIn.ThrottleInput = 0.92f;
        LTIn.CurrentLap = 2;
        LTIn.TotalLaps = 3;
        LTIn.BestLapS = 118.412;
        LTIn.GapToLeaderS = 0.340;
        LTIn.IntervalToAheadS = 0.340;
        LTIn.LapsBehind = 0;
        LTIn.bGridHold = false;
        LTIn.bStale = false;
        LTIn.bTvCameraActive = true;
        LTIn.bTvAutoBattle = true;
        LTIn.bTvManualHold = false;
        bPreviewTvBadge = true;

        if (PreviewMode.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase))
        {
            BattleRows.SetNum(3);
            BattleRows[0].CarIndex = 1; BattleRows[0].Rank = 1; BattleRows[0].GapToLeaderS = 0.000;
            BattleRows[0].VehicleId = ETourVehicleId::Porsche992Gt3R; BattleRows[0].Identity.ShortCode = TEXT("VER");
            BattleRows[0].Identity.Role = TourRace::ECarRole::AI; BattleRows[0].Identity.GridSlot = 1;

            BattleRows[1].CarIndex = 2; BattleRows[1].Rank = 2; BattleRows[1].GapToLeaderS = 0.340;
            BattleRows[1].VehicleId = ETourVehicleId::HuracanGt3; BattleRows[1].Identity.ShortCode = TEXT("ROS");
            BattleRows[1].Identity.Role = TourRace::ECarRole::AI; BattleRows[1].Identity.GridSlot = 2;
            BattleRows[1].RacecraftState = TourRace::ERacecraftState::Overtaking;

            BattleRows[2].CarIndex = 3; BattleRows[2].Rank = 3; BattleRows[2].GapToLeaderS = 1.950;
            BattleRows[2].VehicleId = ETourVehicleId::Su7Ultra; BattleRows[2].Identity.ShortCode = TEXT("LIN");
            BattleRows[2].Identity.Role = TourRace::ECarRole::AI; BattleRows[2].Identity.GridSlot = 3;

            BattleFocusCarIdx = 2;
            bBattleGridHold = false;
        }
    }
#endif

    const FBroadcastLowerThirdView LTV = EvaluateBroadcastLowerThirdView(
        LTIn, Car.Settings.bHud, true,
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.IsPauseMenuOpen(), Car.IsRaceResultsOpen(), Car.bInspect);
    if (!LTV.bVisible)
    {
        return;
    }

    // 1. GTWC Compact BATTLE FOR Px Dual-Car Strip (670, 910, 580 x 46)
    const FBroadcastBattleView BattleV = EvaluateBroadcastBattleView(
        BattleRows, BattleFocusCarIdx, bBattleGridHold, Car.IsTvAutoBattleEnabled());
    if (BattleV.bVisible)
    {
        const float BX = BattleV.RectDesign.X; // 670.f
        const float BY = BattleV.RectDesign.Y; // 910.f
        const float BW = BattleV.RectDesign.W; // 580.f
        const float BH = BattleV.RectDesign.H; // 46.f
        constexpr float TopH = 18.f;

        HudBox(BX, BY, BW, BH, RaceHud::Surface, 0);
        HudBox(BX, BY, BW, TopH, MenuA2::Crimson, 1);
        HudRuleH(BX, BY + BH - 1.f, BW, RaceHud::Rule, 2);
        HudRuleV(BX, BY, BH, RaceHud::Rule, 2);
        HudRuleV(BX + BW - 1.f, BY, BH, RaceHud::Rule, 2);

        const FString BattleTitle = BattleV.bSideBySide
            ? FString::Printf(TEXT("%s  \u00B7  SIDE BY SIDE"), *BattleV.HeaderText)
            : BattleV.HeaderText;
        HudText(BX + BW * 0.5f, BY + 13.f, BattleTitle, 11.5f, RaceHud::Primary, 0, "Bold", false, 3, BW - 24.f, 9.5f);

        // Lower 28 px split: Left Defender | Center Amber Gap | Right Attacker
        const float MidBaseY = BY + TopH + 20.f;
        HudText(BX + 14.f, MidBaseY, BattleV.DefenderPosText, 14.f, RaceHud::FocusAmber, -1, "Bold", true, 3, 34.f, 11.f);
        HudText(BX + 52.f, MidBaseY, BattleV.DefenderNumText, 12.5f, RaceHud::Secondary, -1, "Bold", true, 3, 42.f, 10.f);
        HudText(BX + 98.f, MidBaseY, BattleV.DefenderCode, 15.f, RaceHud::Primary, -1, "Bold", false, 3, 66.f, 11.f);
        HudText(BX + 170.f, MidBaseY, BattleV.DefenderVehicleTag, 12.f, RaceHud::Secondary, -1, "Bold", true, 3, 46.f, 10.f);

        // Center gap pill
        constexpr float GapPillW = 92.f;
        const float GapPillX = BX + (BW - GapPillW) * 0.5f;
        HudBox(GapPillX, BY + TopH + 3.f, GapPillW, BH - TopH - 6.f, RaceHud::FocusAmber, 2);
        HudText(BX + BW * 0.5f, MidBaseY, BattleV.GapText, 14.f, RaceHud::Surface, 0, "Bold", true, 3, GapPillW - 8.f, 10.5f);

        // Right Attacker (mirrored)
        HudText(BX + BW - 14.f, MidBaseY, BattleV.AttackerPosText, 14.f, RaceHud::FocusAmber, 1, "Bold", true, 3, 34.f, 11.f);
        HudText(BX + BW - 52.f, MidBaseY, BattleV.AttackerNumText, 12.5f, RaceHud::Secondary, 1, "Bold", true, 3, 42.f, 10.f);
        HudText(BX + BW - 98.f, MidBaseY, BattleV.AttackerCode, 15.f, RaceHud::Primary, 1, "Bold", false, 3, 66.f, 11.f);
        HudText(BX + BW - 170.f, MidBaseY, BattleV.AttackerVehicleTag, 12.f, RaceHud::Secondary, 1, "Bold", true, 3, 46.f, 10.f);
    }

    // 2. GTWC Bottom Lower-Third Focus Car Graphic (530, 964, 860 x 92)
    {
        const float LX = LTV.RectDesign.X; // 530.f
        const float LY = LTV.RectDesign.Y; // 964.f
        const float LW = LTV.RectDesign.W; // 860.f
        const float LH = LTV.RectDesign.H; // 92.f

        // Matte charcoal shell + 1 px structural border + top 2 px amber/crimson motorsport rule
        HudBox(LX, LY, LW, LH, RaceHud::Surface, 0);
        HudRuleH(LX, LY, LW, RaceHud::Rule, 2);
        HudRuleH(LX, LY + LH - 1.f, LW, RaceHud::Rule, 2);
        HudRuleV(LX, LY, LH, RaceHud::Rule, 2);
        HudRuleV(LX + LW - 1.f, LY, LH, RaceHud::Rule, 2);

        // Zone A: Left Identity Block (LX .. LX + 324)
        constexpr float PosW = 58.f;
        HudBox(LX, LY, PosW, LH, LTV.PositionBgColor, 1);
        HudText(LX + PosW * 0.5f, LY + 57.f, LTV.PositionText, 28.f, LTV.PositionInkColor, 0, "Bold", true, 3, PosW - 6.f, 18.f);

        const float IdX = LX + PosW + 14.f;
        // Racing number pill + Driver English Name
        HudBox(IdX, LY + 13.f, 44.f, 24.f, RaceHud::Header, 1);
        HudRuleH(IdX, LY + 13.f, 44.f, RaceHud::Rule, 2);
        HudRuleH(IdX, LY + 36.f, 44.f, RaceHud::Rule, 2);
        HudText(IdX + 22.f, LY + 30.f, LTV.NumberText, 13.5f, RaceHud::FocusAmber, 0, "Bold", true, 3, 40.f, 10.f);
        HudText(IdX + 52.f, LY + 32.f, LTV.DriverNameText, 20.f, RaceHud::Primary, -1, "Bold", false, 3, 214.f, 13.f);

        // Vehicle model + Archetype tag
        HudText(IdX, LY + 57.f, LTV.VehicleModelText, 12.f, RaceHud::Secondary, -1, "Bold", false, 3, 178.f, 9.5f);
        if (!LTV.ArchetypeTag.IsEmpty())
        {
            HudText(IdX + 186.f, LY + 57.f, LTV.ArchetypeTag, 11.5f, RaceHud::FocusAmber, -1, "Bold", false, 3, 86.f, 9.f);
        }

        // Tyre compound pill + class strip
        const C CompFill = LTV.bIsWetCompound ? RGB(0x164e63, 1.f) : RaceHud::Header;
        const C CompInk = LTV.bIsWetCompound ? RGB(0x7dd3fc, 1.f) : RaceHud::Primary;
        HudBox(IdX, LY + 66.f, 56.f, 18.f, CompFill, 1);
        HudText(IdX + 28.f, LY + 79.f, LTV.CompoundText, 10.5f, CompInk, 0, "Bold", false, 3, 50.f, 9.f);
        HudText(IdX + 64.f, LY + 79.f, TEXT("GTWC BROADCAST"), 10.5f, RaceHud::Secondary, -1, "Bold", false, 3, 140.f, 9.f);

        // Vertical divider -> Zone B: Center Telemetry Block (LX + 344 .. LX + 604)
        const float Div1X = LX + 344.f;
        HudRuleV(Div1X, LY + 8.f, LH - 16.f, RaceHud::Rule, 2);

        // Top RPM strip inside Center block
        const float RpmX = Div1X + 14.f;
        const float RpmW = 232.f;
        HudBox(RpmX, LY + 12.f, RpmW, 6.f, RaceHud::Socket, 1);
        if (LTV.RpmFrac01 > 0.005f)
        {
            const C RpmCol = LTV.bRedline ? RaceHud::Critical
                : (LTV.bShiftAlert ? RaceHud::FocusAmber : RaceHud::Primary);
            HudBox(RpmX, LY + 12.f, FMath::Max(2.f, RpmW * LTV.RpmFrac01), 6.f, RpmCol, 2);
        }

        // Gear + Speed + compact BRK/THR vertical bars
        HudBox(RpmX, LY + 26.f, 44.f, 52.f, RaceHud::Header, 1);
        HudText(RpmX + 22.f, LY + 64.f, LTV.GearText, 34.f,
            LTV.bRedline ? RaceHud::Critical : RaceHud::FocusAmber, 0, "Bold", true, 3, 40.f, 22.f);

        HudText(RpmX + 120.f, LY + 64.f, LTV.SpeedText, 40.f, RaceHud::Primary, 0, "Bold", true, 3, 104.f, 28.f);
        HudText(RpmX + 120.f, LY + 80.f, TEXT("KM/H"), 11.5f, RaceHud::Secondary, 0, "Bold", false, 3, 80.f, 9.5f);

        // Compact pedal bars (BRK left, THR right)
        constexpr float PedW = 12.f;
        constexpr float PedH = 44.f;
        const float PedTopY = LY + 26.f;
        const float BrkX = RpmX + 188.f;
        const float ThrX = RpmX + 210.f;
        HudBox(BrkX, PedTopY, PedW, PedH, RaceHud::Socket, 1);
        if (LTV.BrakeFrac01 > 0.01f)
        {
            const float FH = PedH * LTV.BrakeFrac01;
            HudBox(BrkX, PedTopY + PedH - FH, PedW, FH, RaceHud::Critical, 2);
        }
        HudText(BrkX + PedW * 0.5f, LY + 82.f, TEXT("B"), 10.f, RaceHud::Secondary, 0, "Bold", false, 3);

        HudBox(ThrX, PedTopY, PedW, PedH, RaceHud::Socket, 1);
        if (LTV.ThrottleFrac01 > 0.01f)
        {
            const float FH = PedH * LTV.ThrottleFrac01;
            HudBox(ThrX, PedTopY + PedH - FH, PedW, FH, RaceHud::Positive, 2);
        }
        HudText(ThrX + PedW * 0.5f, LY + 82.f, TEXT("T"), 10.f, RaceHud::Secondary, 0, "Bold", false, 3);

        // Vertical divider -> Zone C: Right Lap / Gap / Camera Block (LX + 604 .. LX + 860)
        const float Div2X = LX + 604.f;
        HudRuleV(Div2X, LY + 8.f, LH - 16.f, RaceHud::Rule, 2);
        const float RX = Div2X + 14.f;
        const float RW = (LX + LW - 14.f) - RX;

        HudText(RX, LY + 28.f, LTV.LapText, 14.f, RaceHud::Primary, -1, "Bold", true, 3, 110.f, 11.f);
        // Camera mode pill top-right
        constexpr float CamPillW = 86.f;
        HudBox(LX + LW - 14.f - CamPillW, LY + 12.f, CamPillW, 20.f, RaceHud::Header, 1);
        HudText(LX + LW - 14.f - CamPillW * 0.5f, LY + 26.f, LTV.CameraBadgeText, 10.5f,
            LTIn.bTvAutoBattle && !LTIn.bTvManualHold ? RaceHud::Positive : RaceHud::FocusAmber,
            0, "Bold", false, 3, CamPillW - 8.f, 9.f);

        HudText(RX, LY + 54.f, LTV.BestLapText, 13.f, RaceHud::Secondary, -1, "Bold", true, 3, RW, 10.f);
        HudText(RX, LY + 78.f, LTV.GapText, 14.f,
            (LTIn.Rank == 1) ? RaceHud::FocusAmber : RaceHud::Primary, -1, "Bold", true, 3, RW, 10.5f);
    }

    // 3. Preserve BottomLeft TV CAM Zone Badge in GTWC Broadcast mode
    if (Car.IsTvBroadcastCameraActive() || bPreviewTvBadge)
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const FString PrefixStr = TEXT("TV CAM");
        const FString ZoneStr = Car.IsTvBroadcastCameraActive()
            ? Car.GetTvDirector().GetActiveHudZoneLabel()
            : FString(TEXT("HANGAR STRAIGHT"));
        const bool bAutoBattle = Car.IsTvBroadcastCameraActive() ? Car.IsTvAutoBattleEnabled() : true;
        const bool bManualHold = Car.IsTvBroadcastCameraActive() ? Car.IsTvManualOverrideHoldActive() : false;
        const FString ModeStr = bAutoBattle ? (bManualHold ? FString(TEXT("HOLD")) : FString(TEXT("AUTO"))) : FString();
        const FString SepStr = TEXT("  \u00B7  ");

        constexpr float TvEmPx = 14.5f;
        FHudFontMetricsEntry& TvEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, TvEmPx, FName("Bold"));
        const float PrefixW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, TvEntry, FStringView(PrefixStr)).X) / K;
        const float SepW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, TvEntry, FStringView(SepStr)).X) / K;
        const float ZoneW = ZoneStr.IsEmpty() ? 0.f : FMath::Min(240.f, float(FHudFontMetricsCache::MeasureCoreView(*Measure, TvEntry, FStringView(ZoneStr)).X) / K);
        const float ModeW = ModeStr.IsEmpty() ? 0.f : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, TvEntry, FStringView(ModeStr)).X) / K);

        float ContentW = PrefixW;
        if (!ZoneStr.IsEmpty()) ContentW += SepW + ZoneW;
        if (!ModeStr.IsEmpty()) ContentW += SepW + ModeW;
        const float PillW = FMath::Clamp(ContentW + 44.f, 148.f, 444.f);
        const float PillH = 34.f;
        const float PillX = TourHudLayout::LeftRailDesignX; // 32.f
        const float PillY = TourHudLayout::StripDesignY + TourHudLayout::StripDesignH - PillH; // 1022.f

        const FPanel TvP = WithHudAnchor(EHudAnchor::BottomLeft);
        TvP.HudBox(PillX, PillY, PillW, PillH, RaceHud::Surface, 0);
        TvP.HudRuleH(PillX, PillY, PillW, RaceHud::Rule, 1);
        TvP.HudRuleH(PillX, PillY + PillH - 1.f, PillW, RaceHud::Rule, 1);
        TvP.HudRuleV(PillX, PillY, PillH, RaceHud::Rule, 1);
        TvP.HudRuleV(PillX + PillW - 1.f, PillY, PillH, RaceHud::Rule, 1);
        TvP.HudBox(PillX, PillY, 4.f, PillH, (bAutoBattle && !bManualHold) ? RaceHud::Positive : RaceHud::FocusAmber, 2);

        float CursorX = PillX + 18.f;
        const float TextY = PillY + 23.f;
        TvP.HudText(CursorX, TextY, PrefixStr, TvEmPx, RaceHud::FocusAmber, -1, "Bold", false, 3, PrefixW + 6.f, 11.f);
        CursorX += PrefixW;
        if (!ZoneStr.IsEmpty())
        {
            TvP.HudText(CursorX, TextY, SepStr, TvEmPx, RaceHud::Secondary, -1, "Bold", false, 3, SepW + 6.f, 11.f);
            CursorX += SepW;
            TvP.HudText(CursorX, TextY, ZoneStr, TvEmPx, RaceHud::Primary, -1, "Bold", false, 3, ZoneW + 4.f, 11.5f);
            CursorX += ZoneW + 4.f;
        }
        if (!ModeStr.IsEmpty())
        {
            TvP.HudText(CursorX, TextY, SepStr, TvEmPx, RaceHud::Secondary, -1, "Bold", false, 3, SepW + 6.f, 11.f);
            CursorX += SepW;
            TvP.HudText(CursorX, TextY, ModeStr, TvEmPx, bManualHold ? RaceHud::Caution : RaceHud::Positive, -1, "Bold", false, 3, ModeW + 8.f, 11.f);
        }
    }
}
}
