#include "TourDisplayInternal.h"
#include "Misc/App.h"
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
    else if (PreviewMode.Equals(TEXT("mfd_tyres"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("hud22_wet_aqua"), ESearchCase::IgnoreCase))
    {
        const bool bAquaPrev = PreviewMode.Equals(TEXT("hud22_wet_aqua"), ESearchCase::IgnoreCase);
        PinnedPage = EMfdPage::TyresBrakes;
        PreviewData.bHasValidSample = true;
        PreviewData.SampleStaleS = 0.016;
        const double Temps[4] = {bAquaPrev ? 64.0 : 92.0, bAquaPrev ? 66.0 : 96.0, bAquaPrev ? 62.0 : 84.0, bAquaPrev ? 65.0 : 87.0};
        const double Press[4] = {184.8, 187.5, 181.3, 182.7}; // ~26.8 / 27.2 / 26.3 / 26.5 PSI
        const double Wears[4] = {0.08, 0.11, 0.06, 0.07};
        const double Hydro[4] = {bAquaPrev ? 0.42 : 0.0, bAquaPrev ? 0.36 : 0.0, bAquaPrev ? 0.12 : 0.0, 0.0};
        for (int32 I = 0; I < 4; ++I)
        {
            PreviewData.TireDisplay[I].bThermalValid = true;
            PreviewData.TireDisplay[I].bValid = true;
            PreviewData.TireDisplay[I].DisplayTempC = Temps[I];
            PreviewData.TireDisplay[I].OptimalLowC = 75.0;
            PreviewData.TireDisplay[I].OptimalHighC = 105.0;
            PreviewData.TireDisplay[I].PressureKPa = Press[I];
            PreviewData.TireDisplay[I].Wear = Wears[I];
            PreviewData.TireDisplay[I].HydroplaneFactor = Hydro[I];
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
            if (CV.bAquaplaning)
            {
                P.HudBox(CX + 3.f, CY, CellW - 3.f, 2.5f, RaceHud::RainBlue, 2);
            }

            P.HudText(CX + 9.f, CY + 16.f, CV.CornerTag, 11.5f, RaceHud::Secondary, -1, "Bold", false, 3, 28.f, 9.5f);
            if (CV.bAquaplaning)
            {
                P.HudText(CX + 31.f, CY + 16.f, TEXT("AQUA"), 10.f, RaceHud::RainBlue, -1, "Bold", false, 3, 38.f, 8.5f);
            }
            P.HudText(CX + CellW - 8.f, CY + 17.f, CV.TempText, 14.5f, CV.TempColor, 1, "Bold", true, 3, 66.f, 10.5f);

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
            *UseData, DeltaSnap, DisplayLap, TotalLaps, View->Lap.Elapsed, BestLapS, LastLapS, bIsGT3,
            View->GetPenaltyLedger().WarningCount, View->GetTotalPenaltySeconds());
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

        // Bottom Condition / Damage / Steward / Compound band
        const float CondY = BodyY + 104.f;
        P.HudBox(IX, CondY, IW, 42.f, RaceHud::Header, 1);
        P.HudBox(IX, CondY, 3.f, 42.f, SV.DamageColor, 2);
        P.HudText(IX + 10.f, CondY + 17.f, SV.DamageLabel, 10.5f, RaceHud::Secondary, -1, "Bold", false, 3, 72.f, 9.f);
        P.HudText(IX + IW - 8.f, CondY + 17.f, SV.DamageValue, 11.5f, SV.DamageColor, 1, "Bold", false, 3, 186.f, 9.5f);
        P.HudText(IX + 10.f, CondY + 35.f, SV.ConditionRightText, 11.5f, RaceHud::Primary, -1, "Bold", false, 3, IW - 96.f, 9.5f);
        if (!SV.StewardText.IsEmpty())
        {
            P.HudText(IX + IW - 8.f, CondY + 35.f, SV.StewardText, 11.f, SV.StewardColor, 1, "Bold", true, 3, 82.f, 9.f);
        }
    }

    // Bottom footer hint (100% English)
    P.HudText(PX + PW * 0.5f, FootY + 16.f, FooterText, 10.5f, RaceHud::Secondary, 0, "Bold", false, 3, PW - 16.f, 8.5f);
}

namespace
{
    TMap<const ATourDriver*, TourUI::FBroadcastBattleHysteresisState>& GetBroadcastBattleStateMap()
    {
        static TMap<const ATourDriver*, TourUI::FBroadcastBattleHysteresisState> Map;
        return Map;
    }

    // Crisp diagonal amber hatch for ABS / TC modulation cut segments (matches 120 deg 3px/3px stripe spec).
    void DrawPedalCutHatch(const TourUI::FPanel& P, float X, float Y, float W, float H, int32 BaseDepth)
    {
        if (W <= 0.5f || H <= 0.5f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        P.HudBox(X, Y, W, H, TourUI::RGB(0x493720, 1.f), BaseDepth);
        TourUI::FPanel::FScopedClip Clip(P, X, Y, W, H);
        const TourUI::C StripeCol = TourUI::RGB(0xfdba48, 1.f);
        // Diagonal stripes angled ~60 deg (dx = +8 over dy = -14) spaced 6 design px apart (zero heap alloc via P.Line).
        const float Span = W + H + 8.f;
        for (float Off = -H; Off < Span; Off += 6.f)
        {
            const TourUI::V A((X + Off) * K, (Y + H + 1.f) * K);
            const TourUI::V B((X + Off + 8.f) * K, (Y - 1.f) * K);
            P.Line(A, B, StripeCol, 2.4f * K, BaseDepth + 1);
        }
    }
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
    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        if (Rows[I].CarIndex == Car.GetFocusCarIndex())
        {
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

    const FTourWeatherRuntimeTelemetry& FocusWx = (View && View->GetWeatherTelemetry().bValid)
        ? View->GetWeatherTelemetry()
        : Car.GetWeatherTelemetry();

    FBroadcastLowerThirdInput LTIn;
    LTIn.Rank = FocusRank;
    LTIn.TotalCars = FMath::Max(1, Rows.Num());
    LTIn.RacingNumber = ResolveHudCarRacingNumber(FocusId, Car.GetFocusCarIndex());
    LTIn.DriverNameEn = FocusId.DisplayName;
    LTIn.Archetype = FocusId.Archetype;
    LTIn.bCustomDriverDNA = FocusId.bCustomDriverDNA;
    LTIn.bIsAiDriver = (FocusId.Role == TourRace::ECarRole::AI);
    LTIn.VehicleId = View->Vehicle().Model;
    LTIn.TireCompound = FocusWx.bValid ? FocusWx.ActiveCompound : ETourTireCompound::Slick;
    LTIn.LiveryColor = FocusId.AccentColor;
    LTIn.bHasLiveryColor = true;
    LTIn.CurrentLap = View->Lap.Count + 1;
    LTIn.TotalLaps = Car.GetActiveLapGoal();
    LTIn.BestLapS = View->Lap.Best;
    LTIn.GapToLeaderS = FocusGapS;
    LTIn.IntervalToAheadS = FocusIntS;
    LTIn.LapsBehind = FocusLapsBehind;
    LTIn.bGridHold = bGridHold;
    LTIn.bTvCameraActive = Car.IsTvBroadcastCameraActive();
    LTIn.bTvAutoBattle = Car.IsTvAutoBattleEnabled();
    LTIn.bTvManualHold = Car.IsTvManualOverrideHoldActive();
    LTIn.CameraTag = FormatSpectateChaseCameraTag(Car.GetChaseCameraView());
    PopulateBroadcastTelemetryInput(LTIn, Data, View->BrakeInput, View->ThrottleInput, View->IsGT3());

    TArray<TourRace::FCarStanding> BattleRows = Rows;
    const FTourTvDirectorOutput& TvOut = Car.GetTvDirector().GetLastOutput();
    FBroadcastBattleSyncInput BattleSyncIn;
    BattleSyncIn.FocusCarIndex = Car.GetFocusCarIndex();
    BattleSyncIn.bGridHold = bGridHold;
    BattleSyncIn.bTvCameraActive = Car.IsTvBroadcastCameraActive();
    BattleSyncIn.bTvAutoBattle = Car.IsTvAutoBattleEnabled();
    BattleSyncIn.bDirectorTwoCarBattleActive = TvOut.bValid && TvOut.bTwoCarBattleActive;
    BattleSyncIn.DirectorBattleRivalCarIndex = TvOut.bValid ? TvOut.BattleRivalCarIndex : INDEX_NONE;
    BattleSyncIn.TvCameraCutId = Car.GetTvCameraCutId();
    BattleSyncIn.Dt = FApp::GetDeltaTime();
    bool bPreviewTvBadge = false;
    bool bPreviewBattleForce = false;

#if WITH_DEV_AUTOMATION_TESTS
    const FString PreviewMode = GetHudPreviewArg();
    if (PreviewMode.Equals(TEXT("broadcast"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("broadcast_wet"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("broadcast_ev"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase)
        || PreviewMode.Equals(TEXT("hud22_ev"), ESearchCase::IgnoreCase))
    {
        const bool bWetPrev = PreviewMode.Equals(TEXT("broadcast_wet"), ESearchCase::IgnoreCase);
        const bool bEvPrev = PreviewMode.Equals(TEXT("broadcast_ev"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("hud22_ev"), ESearchCase::IgnoreCase);
        const bool bHud22Ev100 = PreviewMode.Equals(TEXT("hud22_ev"), ESearchCase::IgnoreCase);
        LTIn.Rank = 3;
        LTIn.TotalCars = 8;
        LTIn.RacingNumber = 83;
        LTIn.DriverNameEn = TEXT("#83 L. Conti");
        LTIn.Archetype = TourAI::EDriverArchetype::ApexHunter;
        LTIn.bIsAiDriver = true;
        LTIn.VehicleId = bEvPrev ? ETourVehicleId::Su7Ultra : ETourVehicleId::MercedesAmgGt3Evo;
        LTIn.TireCompound = bWetPrev ? ETourTireCompound::Wet : ETourTireCompound::Slick;
        LTIn.LiveryColor = bEvPrev ? RaceHud::RainBlue : RGB(0xffba39, 1.f);
        LTIn.bHasLiveryColor = true;
        LTIn.bIsGT3 = !bEvPrev;
        LTIn.Gear = bEvPrev ? 1 : 4;
        LTIn.SpeedKph = bWetPrev ? 147.0 : 173.0;
        LTIn.Rpm = bWetPrev ? 6310.0 : 7420.0;
        LTIn.RedlineRpm = 8000.0;
        LTIn.UpshiftRpm = 7000.0;
        LTIn.EvPowerKw = bEvPrev ? (bHud22Ev100 ? 112.0 : -146.0) : 0.0;
        LTIn.EvSocPct = bHud22Ev100 ? 100.0 : 76.0;
        LTIn.BrakeInput = 0.86f;
        LTIn.ThrottleInput = bEvPrev ? 0.0f : 0.0f;
        LTIn.LatG = bWetPrev ? 0.78 : 0.96;
        LTIn.LongG = bWetPrev ? -0.96 : -1.15;
        LTIn.bAccelValid = true;
        LTIn.bUseExplicitPedalModulation = true;
        LTIn.PedalModulation.RawBrakeInput = 0.86;
        LTIn.PedalModulation.RawThrottleInput = 0.0;
        LTIn.PedalModulation.MeanAbsScale = bWetPrev ? 0.58 : 0.76;
        LTIn.PedalModulation.bAbsArmed = true;
        LTIn.PedalModulation.bAbsActive = true;
        LTIn.PedalModulation.bTcArmed = true;
        LTIn.PedalModulation.bTcActive = false;
        LTIn.PedalModulation.bIsGT3 = !bEvPrev;
        LTIn.PedalModulation.bStale = false;
        const double UsageDemo[4] = {0.94, 0.76, 0.42, 0.28};
        const double TempDemo[4] = {bWetPrev ? 68.0 : 94.0, bWetPrev ? 71.0 : 91.0, bWetPrev ? 69.0 : 88.0, bWetPrev ? 73.0 : 86.0};
        for (int32 W = 0; W < 4; ++W)
        {
            LTIn.Tyres[W].Usage01 = UsageDemo[W];
            LTIn.Tyres[W].bUsageValid = true;
            LTIn.Tyres[W].TempC = TempDemo[W];
            LTIn.Tyres[W].bThermalValid = true;
            LTIn.Tyres[W].bDamaged = false;
        }
        LTIn.bGridHold = false;
        LTIn.bStale = false;
        LTIn.bTvCameraActive = true;
        LTIn.bTvAutoBattle = true;
        LTIn.bTvManualHold = bWetPrev;
        bPreviewTvBadge = true;

        if (PreviewMode.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase))
        {
            BattleRows.SetNum(3);
            BattleRows[0].CarIndex = 1; BattleRows[0].Rank = 2; BattleRows[0].GapToLeaderS = 0.561;
            BattleRows[0].VehicleId = ETourVehicleId::BmwM4Gt3; BattleRows[0].Identity.ShortCode = TEXT("WEB");
            BattleRows[0].Identity.DisplayName = TEXT("#44 M. Weber");
            BattleRows[0].Identity.AccentColor = RGB(0x91d3a3, 1.f);
            BattleRows[0].Identity.Role = TourRace::ECarRole::AI; BattleRows[0].Identity.GridSlot = 1;

            BattleRows[1].CarIndex = 2; BattleRows[1].Rank = 3; BattleRows[1].GapToLeaderS = 0.943;
            BattleRows[1].VehicleId = ETourVehicleId::MercedesAmgGt3Evo; BattleRows[1].Identity.ShortCode = TEXT("CON");
            BattleRows[1].Identity.DisplayName = TEXT("#83 L. Conti");
            BattleRows[1].Identity.AccentColor = RGB(0xffba39, 1.f);
            BattleRows[1].Identity.Role = TourRace::ECarRole::AI; BattleRows[1].Identity.GridSlot = 2;
            BattleRows[1].RacecraftState = TourRace::ERacecraftState::Overtaking;
            BattleRows[1].bHasGapTrend = true;
            BattleRows[1].GapTrendSecPerSec = -0.22; // Closing rapidly on P2

            BattleRows[2].CarIndex = 3; BattleRows[2].Rank = 4; BattleRows[2].GapToLeaderS = 2.650;
            BattleRows[2].VehicleId = ETourVehicleId::Porsche992Gt3R; BattleRows[2].Identity.ShortCode = TEXT("VAN");
            BattleRows[2].Identity.DisplayName = TEXT("#99 D. Vance");
            BattleRows[2].Identity.AccentColor = RGB(0xff7469, 1.f);
            BattleRows[2].Identity.Role = TourRace::ECarRole::AI; BattleRows[2].Identity.GridSlot = 3;

            BattleSyncIn.FocusCarIndex = 2;
            BattleSyncIn.bGridHold = false;
            BattleSyncIn.bTvCameraActive = true;
            BattleSyncIn.bTvAutoBattle = true;
            BattleSyncIn.bDirectorTwoCarBattleActive = true;
            BattleSyncIn.DirectorBattleRivalCarIndex = 1;
            bPreviewBattleForce = true;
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

    constexpr float K = TourHudLayout::DesignToSlate;

    // =========================================================================
    // 1. GTWC Director-Synced BATTLE FOR Px Bar (608, 908, 704 x 44, 12 px above Lower-Third)
    // =========================================================================
    TMap<const ATourDriver*, FBroadcastBattleHysteresisState>& StateMap = GetBroadcastBattleStateMap();
    if (StateMap.Num() >= 16 && !StateMap.Contains(&Car))
    {
        StateMap.Reset();
    }
    FBroadcastBattleHysteresisState& BattleState = StateMap.FindOrAdd(&Car);
    if (bPreviewBattleForce)
    {
        BattleState.Opacity = 1.f;
    }
    const FBroadcastBattleView BattleV = StepBroadcastBattleView(BattleState, BattleRows, BattleSyncIn);
    if (BattleV.bVisible && BattleV.Opacity > 0.005f)
    {
        const FPanel BattleP = WithOpacityOffset(BattleV.Opacity, 0.f);
        const float BX = BattleV.RectDesign.X; // 608.f
        const float BY = BattleV.RectDesign.Y; // 908.f
        const float BW = BattleV.RectDesign.W; // 704.f
        const float BH = BattleV.RectDesign.H; // 44.f
        constexpr float HeaderW = BroadcastHud::BattleHeaderColW; // 172.f
        constexpr float RacerW  = BroadcastHud::BattleRacerColW;  // 210.f
        constexpr float SplitW  = BroadcastHud::BattleSplitColW;  // 112.f

        BattleP.HudBox(BX, BY, BW, BH, RaceHud::Surface, 0);
        BattleP.HudBox(BX, BY, HeaderW, BH, RGB(0xbe2330, 1.f), 1);

        // Left crimson header: "BATTLE FOR P2"
        BattleP.HudText(BX + HeaderW * 0.5f, BY + 28.5f, BattleV.HeaderText,
            17.5f, RaceHud::Primary, 0, "Bold", false, 3, HeaderW - 16.f, 12.f);

        auto DrawBattleRacer = [&](float SlotX, const FString& Pos, const FString& Num,
            const FString& Code, const C& LiveryCol, bool bIsFocus)
        {
            constexpr float PosEm = 19.f;
            constexpr float NumEm = 16.f;
            constexpr float CodeEm = 19.f;
            FHudFontMetricsEntry& PosEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, PosEm, FName("Bold"));
            FHudFontMetricsEntry& NumEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, NumEm, FName("Bold"));
            FHudFontMetricsEntry& CodeEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, CodeEm, FName("Bold"));

            const float PosW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, PosEntry, FStringView(Pos)).X) / K;
            const float NumW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, NumEntry, FStringView(Num)).X) / K;
            const float CodeW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, CodeEntry, FStringView(Code)).X) / K;
            constexpr float Gap1 = 11.f;
            constexpr float Gap2 = 11.f;
            constexpr float StripeW = 3.f;
            constexpr float Gap3 = 8.f;
            const float TotalW = PosW + Gap1 + NumW + Gap2 + StripeW + Gap3 + CodeW;
            float CurX = SlotX + (RacerW - TotalW) * 0.5f;
            const C MainCol = bIsFocus ? RaceHud::FocusAmber : RaceHud::Primary;

            BattleP.HudText(CurX, BY + 29.f, Pos, PosEm, MainCol, -1, "Bold", true, 3, PosW + 4.f, 13.f);
            CurX += PosW + Gap1;
            BattleP.HudText(CurX, BY + 28.5f, Num, NumEm, RaceHud::Secondary, -1, "Bold", true, 3, NumW + 4.f, 12.f);
            CurX += NumW + Gap2;
            BattleP.HudBox(CurX, BY + 13.f, StripeW, 18.f, LiveryCol, 2);
            CurX += StripeW + Gap3;
            BattleP.HudText(CurX, BY + 29.f, Code, CodeEm, MainCol, -1, "Bold", false, 3, CodeW + 6.f, 13.f);
        };

        // Defender slot (left of split pill)
        DrawBattleRacer(BX + HeaderW, BattleV.DefenderPosText, BattleV.DefenderNumText,
            BattleV.DefenderCode, BattleV.DefenderLiveryColor, BattleV.bDefenderIsFocus);

        // Center split pill (+0.382 s) with optional damped closing/opening trend chevron (HUD 2.2A)
        const float SplitX = BX + HeaderW + RacerW;
        BattleP.HudBox(SplitX, BY + 6.f, SplitW, 32.f, RaceHud::Header, 1);
        if (BattleV.GapTrend != EGapTrend::Steady)
        {
            BattleP.HudText(SplitX + SplitW * 0.5f - 6.f, BY + 29.f, BattleV.GapText,
                18.5f, RaceHud::Primary, 0, "Bold", true, 3, SplitW - 22.f, 12.5f);
            const float ChevCx = (SplitX + SplitW - 11.f) * K;
            const float ChevCy = (BY + 22.f) * K;
            const float ChevHalfW = 3.5f * K;
            const float ChevHalfH = 2.6f * K;
            if (BattleV.GapTrend == EGapTrend::Closing)
            {
                // Downward green chevron: gap shrinking (attacker catching defender).
                BattleP.Poly3(
                    V(ChevCx - ChevHalfW, ChevCy - ChevHalfH),
                    V(ChevCx,             ChevCy + ChevHalfH),
                    V(ChevCx + ChevHalfW, ChevCy - ChevHalfH),
                    RaceHud::Positive, 1.9f * K, 3);
            }
            else
            {
                // Upward caution chevron: gap opening (defender pulling away).
                BattleP.Poly3(
                    V(ChevCx - ChevHalfW, ChevCy + ChevHalfH),
                    V(ChevCx,             ChevCy - ChevHalfH),
                    V(ChevCx + ChevHalfW, ChevCy + ChevHalfH),
                    RaceHud::Caution, 1.9f * K, 3);
            }
        }
        else
        {
            BattleP.HudText(SplitX + SplitW * 0.5f, BY + 29.f, BattleV.GapText,
                19.f, RaceHud::Primary, 0, "Bold", true, 3, SplitW - 10.f, 13.f);
        }

        // Attacker slot (right of split pill)
        DrawBattleRacer(SplitX + SplitW, BattleV.AttackerPosText, BattleV.AttackerNumText,
            BattleV.AttackerCode, BattleV.AttackerLiveryColor, BattleV.bAttackerIsFocus);

        // Crisp 1 px structural perimeter border
        BattleP.HudRuleH(BX, BY, BW, RaceHud::Rule, 4);
        BattleP.HudRuleH(BX, BY + BH - 1.f, BW, RaceHud::Rule, 4);
        BattleP.HudRuleV(BX, BY, BH, RaceHud::Rule, 4);
        BattleP.HudRuleV(BX + BW - 1.f, BY, BH, RaceHud::Rule, 4);
    }

    // =========================================================================
    // 2. GTWC Centered Speed Lower-Third — Variant B (564, 964, 792 x 92)
    //    Left Flank (276) | Center Telemetry (240 @ X=960) | Right Flank (276)
    // =========================================================================
    {
        const float LX = LTV.RectDesign.X;                           // 564.f
        const float LY = LTV.RectDesign.Y;                           // 964.f
        const float LW = LTV.RectDesign.W;                           // 792.f
        const float LH = LTV.RectDesign.H;                           // 92.f
        const float CenterX = BroadcastHud::LowerThirdCenterX;       // 840.f
        const float RightX = CenterX + BroadcastHud::LowerThirdCenterW; // 1080.f

        // Opaque charcoal shell (#151517) + crisp 1 px #414144 perimeter & column rules
        HudBox(LX, LY, LW, LH, RaceHud::Surface, 0);
        HudRuleH(LX, LY, LW, RaceHud::Rule, 4);
        HudRuleH(LX, LY + LH - 1.f, LW, RaceHud::Rule, 4);
        HudRuleV(LX, LY, LH, RaceHud::Rule, 4);
        HudRuleV(LX + LW - 1.f, LY, LH, RaceHud::Rule, 4);
        HudRuleV(CenterX, LY, LH, RaceHud::Rule, 3);
        HudRuleV(RightX, LY, LH, RaceHud::Rule, 3);

        // ---------------------------------------------------------------------
        // Zone A: Left Flank (564..840, W = 276 px)
        //   3 px top livery stripe, P3 position column, #NN pill + stripped EN name,
        //   car model, SLICK / WET (#5AA9E6), quiet DMG (zero filler, zero cam badge).
        // ---------------------------------------------------------------------
        HudBox(LX, LY, BroadcastHud::LowerThirdWingW, 3.f, LTV.LiveryStripeColor, 5);

        constexpr float PosColW = 62.f;
        HudBox(LX, LY + 3.f, PosColW, LH - 3.f, LTV.PositionBgColor, 1);
        HudText(LX + PosColW * 0.5f, LY + 60.f, LTV.PositionText,
            32.f, LTV.PositionInkColor, 0, "Bold", true, 3, PosColW - 6.f, 20.f);

        const float IdX = LX + PosColW + 14.f; // 640.f
        const float IdMaxRight = CenterX - 9.f; // 831.f
        const float IdAvailW = IdMaxRight - IdX; // 191.f

        // Row 1: #NN light pill (49 x 25) + stripped English driver name
        constexpr float NumPillW = 49.f;
        constexpr float NumPillH = 25.f;
        BoxF(IdX * K, (LY + 10.f) * K, NumPillW * K, NumPillH * K, RGB(0xf3f3f4, 1.f), 2.f * K, 1);
        HudText(IdX + NumPillW * 0.5f, LY + 29.5f, LTV.NumberText,
            19.f, RaceHud::Surface, 0, "Bold", true, 3, NumPillW - 4.f, 12.f);
        HudText(IdX + NumPillW + 9.f, LY + 30.5f, LTV.DriverNameText,
            23.f, RaceHud::Primary, -1, "Bold", false, 3, IdAvailW - NumPillW - 9.f, 13.f);

        // Row 2: Car model (100% English uppercase)
        HudText(IdX, LY + 53.5f, LTV.VehicleModelText,
            15.5f, RaceHud::Secondary, -1, "Bold", false, 3, IdAvailW, 10.5f);

        // Row 3: SLICK / WET (#5AA9E6) + quiet DMG indicator
        constexpr float CompPillW = 60.f;
        constexpr float CompPillH = 20.f;
        const float CompY = LY + 63.f;
        const C CompFill = LTV.bIsWetCompound ? RGB(0x202d38, 1.f) : RGB(0x37373d, 1.f);
        const C CompInk = LTV.bIsWetCompound ? RaceHud::RainBlue : RaceHud::Primary;
        HudBox(IdX, CompY, CompPillW, CompPillH, CompFill, 1);
        if (LTV.bIsWetCompound)
        {
            HudBox(IdX, CompY, 2.f, CompPillH, RaceHud::RainBlue, 2);
        }
        HudText(IdX + CompPillW * 0.5f + (LTV.bIsWetCompound ? 1.f : 0.f), CompY + 15.f,
            LTV.CompoundText, 13.5f, CompInk, 0, "Bold", false, 3, CompPillW - 6.f, 9.5f);

        HudText(IdX + CompPillW + 10.f, CompY + 15.f, LTV.DamageText,
            13.5f, LTV.DamageColor, -1, "Bold", false, 3, IdAvailW - CompPillW - 10.f, 9.5f);

        // ---------------------------------------------------------------------
        // Zone B: Center Telemetry (840..1080, W = 240 px, exact center X = 960)
        //   216 x 10 segmented rev bar (or EV drive/regen bar) @ Y=974;
        //   72 px Gear | 96 px Dead-Center Speed (46 px) | 72 px RPM or EV DCKW/SOC
        // ---------------------------------------------------------------------
        const float RevX = BroadcastHud::RevBarDesignX; // 852.f
        const float RevY = BroadcastHud::RevBarDesignY; // 974.f
        const float RevW = BroadcastHud::RevBarDesignW; // 216.f
        const float RevH = BroadcastHud::RevBarDesignH; // 10.f

        if (!LTV.bIsEv)
        {
            // 18 crisp 10 x 10 rev segments with 2 px gaps symmetrically spanning 214 px inside 216 px slot.
            constexpr int32 SegCount = 18;
            constexpr float SegW = 10.f;
            constexpr float SegPitch = 12.f;
            const float SegStartX = RevX + 1.f;
            const C ActiveBarCol = LTV.bRedline ? RaceHud::Critical
                : (LTV.bShiftAlert ? RaceHud::FocusAmber : RaceHud::Primary);
            for (int32 S = 0; S < SegCount; ++S)
            {
                const bool bLit = !LTIn.bStale && ((float(S) + 0.5f) <= float(SegCount) * LTV.RpmFrac01);
                C SegCol = RGB(0x3b3b40, 1.f);
                if (bLit)
                {
                    if (LTV.bRedline)
                    {
                        SegCol = RaceHud::Critical;
                    }
                    else if (S >= 16)
                    {
                        SegCol = RaceHud::Critical;
                    }
                    else if (S >= 14)
                    {
                        SegCol = RaceHud::FocusAmber;
                    }
                    else
                    {
                        SegCol = LTV.bShiftAlert ? ActiveBarCol : RaceHud::Primary;
                    }
                }
                HudBox(SegStartX + float(S) * SegPitch, RevY, SegW, RevH, SegCol, 1);
            }
        }
        else
        {
            // SU7 Ultra EV bidirectional drive/regen bar (zero marker at 30% from left).
            HudBox(RevX, RevY, RevW, RevH, RGB(0x3b3b40, 1.f), 1);
            const float ZeroX = RevX + RevW * 0.30f;
            if (!LTIn.bStale && FMath::Abs(LTV.EvBarSignedFrac) > 0.005f)
            {
                if (LTV.EvBarSignedFrac < 0.f)
                {
                    const float FillW = FMath::Max(2.f, (RevW * 0.30f) * (-LTV.EvBarSignedFrac));
                    HudBox(ZeroX - FillW, RevY, FillW, RevH, RaceHud::RainBlue, 2);
                }
                else
                {
                    const float FillW = FMath::Max(2.f, (RevW * 0.70f) * LTV.EvBarSignedFrac);
                    const C DriveCol = (LTV.EvBarSignedFrac >= 0.88f) ? RaceHud::FocusAmber : RaceHud::Positive;
                    HudBox(ZeroX, RevY, FillW, RevH, DriveCol, 2);
                }
            }
            HudBox(ZeroX - 1.f, RevY, 2.f, RevH, RaceHud::Primary, 3);
        }

        // Gear slot (840..912, center 876)
        const float GearCenterX = CenterX + BroadcastHud::LowerThirdGearSlotW * 0.5f; // 876.f
        if (!LTV.bIsEv)
        {
            HudBox(GearCenterX - 25.f, LY + 31.f, 50.f, 50.f, RaceHud::Header, 1);
            const C GearCol = LTIn.bStale ? RaceHud::Secondary
                : (LTV.bRedline ? RaceHud::Critical : RaceHud::FocusAmber);
            HudText(GearCenterX, LY + 70.5f, LTV.GearText, 38.f, GearCol, 0, "Bold", true, 3, 44.f, 24.f);
        }
        else
        {
            HudText(GearCenterX, LY + 60.f, LTV.GearText, 32.f,
                LTIn.bStale ? RaceHud::Secondary : RaceHud::Primary, 0, "Bold", true, 3, 56.f, 20.f);
            HudText(GearCenterX, LY + 82.f, LTV.EvFlowText, 13.f, LTV.EvFlowColor, 0, "Bold", false, 3, 64.f, 10.f);
        }

        // Dead-Center Speed slot (912..1008, EXACT horizontal center X = 960.0 -> 1280.0 @ 2560)
        const float SpeedAnchorX = LTV.SpeedCenterDesignX; // 960.f
        HudText(SpeedAnchorX, LY + 68.f, LTV.SpeedText,
            46.f, LTIn.bStale ? RaceHud::Secondary : RaceHud::Primary, 0, "Bold", true, 3, 94.f, 34.f);
        HudText(SpeedAnchorX, LY + 84.f, TEXT("KM/H"),
            13.5f, RaceHud::Secondary, 0, "Bold", false, 3, 88.f, 10.f);

        // Right RPM / EV DCKW + SOC slot (1008..1080, center 1044)
        const float RpmCenterX = CenterX + BroadcastHud::LowerThirdGearSlotW
            + BroadcastHud::LowerThirdSpeedSlotW + BroadcastHud::LowerThirdRpmSlotW * 0.5f; // 1044.f
        if (!LTV.bIsEv)
        {
            const C RpmCol = LTIn.bStale ? RaceHud::Secondary
                : (LTV.bRedline ? RaceHud::Critical : (LTV.bShiftAlert ? RaceHud::FocusAmber : RaceHud::Primary));
            HudText(RpmCenterX, LY + 67.f, LTV.RpmText,
                25.f, RpmCol, 0, "Bold", true, 3, 68.f, 16.f);
            HudText(RpmCenterX, LY + 84.f, TEXT("RPM"),
                13.5f, RaceHud::Secondary, 0, "Bold", false, 3, 64.f, 10.f);
        }
        else
        {
            HudText(RpmCenterX, LY + 39.5f, TEXT("DCKW"),
                11.5f, RaceHud::Secondary, 0, "Bold", false, 3, 64.f, 9.f);
            const C KwCol = LTIn.bStale ? RaceHud::Secondary
                : (LTV.bEvRegen ? RaceHud::RainBlue : RaceHud::Primary);
            HudText(RpmCenterX, LY + 63.5f, LTV.EvKwText,
                22.f, KwCol, 0, "Bold", true, 3, 68.f, 14.f);
            // Item 591 / HUD 2.2A: Split SOC label (11.0f Secondary) and value (12.5f Primary tabular)
            // with explicit BroadcastHud::EvSocGapDesign (5.0 px) inside the 72 px slot (zero cramping / zero shrink at 100%).
            FHudFontMetricsEntry& SocLblEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, BroadcastHud::EvSocLabelEm, FName("Bold"));
            FHudFontMetricsEntry& SocValEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, BroadcastHud::EvSocValueEm, FName("Bold"));
            const float LblW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, SocLblEntry, FStringView(TEXT("SOC"))).X) / K;
            float ValW = 0.f;
            for (TCHAR Ch : LTV.EvSocText)
            {
                if (Ch >= TEXT('0') && Ch <= TEXT('9'))
                {
                    ValW += SocValEntry.MaxDigitW / K;
                }
                else
                {
                    ValW += float(FHudFontMetricsCache::MeasureCoreView(*Measure, SocValEntry, FStringView(&Ch, 1)).X) / K;
                }
            }
            const float MaxSlotUsableW = BroadcastHud::LowerThirdRpmSlotW - 2.f * BroadcastHud::EvSocSlotPadDesign; // 64.f
            const float GapPx = FMath::Min(BroadcastHud::EvSocGapDesign, FMath::Max(3.f, MaxSlotUsableW - LblW - ValW));
            const float PairW = LblW + GapPx + ValW;
            const float PairLeftX = RpmCenterX - PairW * 0.5f;
            HudText(PairLeftX, LY + 84.f, TEXT("SOC"),
                BroadcastHud::EvSocLabelEm, RaceHud::Secondary, -1, "Bold", false, 3, LblW + 2.f, BroadcastHud::EvSocLabelEm);
            HudText(PairLeftX + LblW + GapPx, LY + 84.f, LTV.EvSocText,
                BroadcastHud::EvSocValueEm, LTIn.bStale ? RaceHud::Secondary : RaceHud::Primary, -1, "Bold", true, 3,
                FMath::Max(ValW + 2.f, MaxSlotUsableW - LblW - GapPx), BroadcastHud::EvSocValueEm);
        }

        // ---------------------------------------------------------------------
        // Zone C: Right Flank (1080..1356, W = 276 px)
        //   80 px modulated B/T pedal bars | 64 px 2G friction circle + |G| |
        //   4 minimal text-free dynamic tyre utilization blocks (14 x 26 each)
        // ---------------------------------------------------------------------
        const float PedLabelX = RightX + 10.f;                         // 1090.f
        const float PedTrackX = RightX + 28.f;                         // 1108.f
        constexpr float PedTrackW = BroadcastHud::PedalTrackDesignW;   // 80.f
        constexpr float PedTrackH = 14.f;
        const float PedTagX = PedTrackX + PedTrackW + 5.f;             // 1193.f
        const float BrakeRowY = LY + 23.f;                             // 987.f
        const float ThrotRowY = LY + 55.f;                             // 1019.f

        // Brake pedal bar (B)
        HudText(PedLabelX, BrakeRowY + 13.f, TEXT("B"), 17.f, RaceHud::Primary, -1, "Bold", false, 3, 16.f, 12.f);
        HudBox(PedTrackX, BrakeRowY, PedTrackW, PedTrackH, RGB(0x38383e, 1.f), 1);
        if (!LTIn.bStale)
        {
            const float EffW = PedTrackW * LTV.PedalView.EffectiveBrakeHeight;
            const float RawW = PedTrackW * LTV.PedalView.RawBrakeHeight;
            if (EffW > 0.4f)
            {
                HudBox(PedTrackX, BrakeRowY, EffW, PedTrackH, RaceHud::Critical, 2);
            }
            if (LTV.PedalView.bShowAbsSplit && RawW > EffW + 0.5f)
            {
                DrawPedalCutHatch(*this, PedTrackX + EffW, BrakeRowY, RawW - EffW, PedTrackH, 2);
            }
            if (LTV.PedalView.RawBrakeHeight > 0.005f)
            {
                const float TickX = PedTrackX + FMath::Min(PedTrackW - 2.f, RawW);
                HudBox(TickX, BrakeRowY, 2.f, PedTrackH, RaceHud::Primary, 4);
            }
            if (!LTV.BrakeTagText.IsEmpty())
            {
                HudText(PedTagX, BrakeRowY + 12.5f, LTV.BrakeTagText,
                    13.5f, RaceHud::FocusAmber, -1, "Bold", false, 3, 34.f, 10.f);
            }
        }

        // Throttle pedal bar (T)
        HudText(PedLabelX, ThrotRowY + 13.f, TEXT("T"), 17.f, RaceHud::Primary, -1, "Bold", false, 3, 16.f, 12.f);
        HudBox(PedTrackX, ThrotRowY, PedTrackW, PedTrackH, RGB(0x38383e, 1.f), 1);
        if (!LTIn.bStale)
        {
            const float EffW = PedTrackW * LTV.PedalView.EffectiveThrottleHeight;
            const float RawW = PedTrackW * LTV.PedalView.RawThrottleHeight;
            if (EffW > 0.4f)
            {
                HudBox(PedTrackX, ThrotRowY, EffW, PedTrackH, RaceHud::Positive, 2);
            }
            if (LTV.PedalView.bShowTcCut && RawW > EffW + 0.5f)
            {
                DrawPedalCutHatch(*this, PedTrackX + EffW, ThrotRowY, RawW - EffW, PedTrackH, 2);
            }
            if (LTV.PedalView.bShowShiftBlip)
            {
                const float BlipL = PedTrackW * LTV.PedalView.BlipBottom;
                const float BlipR = PedTrackW * LTV.PedalView.BlipTop;
                const float BlipW = FMath::Max(2.f, BlipR - BlipL);
                HudBox(PedTrackX + BlipL, ThrotRowY, BlipW, PedTrackH, RaceHud::ShiftBlipIce, 3);
            }
            if (LTV.PedalView.RawThrottleHeight > 0.005f)
            {
                const float TickX = PedTrackX + FMath::Min(PedTrackW - 2.f, RawW);
                HudBox(TickX, ThrotRowY, 2.f, PedTrackH, RaceHud::Primary, 4);
            }
            if (!LTV.ThrottleTagText.IsEmpty())
            {
                const C TagCol = LTV.PedalView.bTcActive ? RaceHud::FocusAmber : RaceHud::ShiftBlipIce;
                HudText(PedTagX, ThrotRowY + 12.5f, LTV.ThrottleTagText,
                    13.5f, TagCol, -1, "Bold", false, 3, 34.f, 10.f);
            }
        }

        // Combined 64 px 2G friction circle + single |G| scalar (1228..1302)
        const float MotionLeftX = RightX + 148.f; // 1228.f
        HudRuleV(MotionLeftX, LY + 5.f, LH - 10.f, RaceHud::Rule, 2);

        const float GCx = LTV.GCenterDesignX;
        const float GCy = LTV.GCenterDesignY;
        const float R1 = LTV.GInnerRadiusDesign;
        const float R2 = LTV.GOuterRadiusDesign;
        CircleFill(GCx * K, GCy * K, R2 * K, RGB(0x101012, 1.f), 1);
        CircleStroke(GCx * K, GCy * K, R1 * K, RGB(0x57585f, 1.f), 1.0f * K, 32, 2);
        CircleStroke(GCx * K, GCy * K, R2 * K, RGB(0x797a80, 1.f), 1.4f * K, 40, 2);
        Line(V((GCx - R2) * K, GCy * K), V((GCx + R2) * K, GCy * K), RGB(0x57585f, 1.f), 1.0f * K, 2);
        Line(V(GCx * K, (GCy - R2) * K), V(GCx * K, (GCy + R2) * K), RGB(0x57585f, 1.f), 1.0f * K, 2);

        // 4 cardinal outer ticks (zero heap alloc via Line)
        constexpr float TickLen = 4.2f;
        const C TickCol = RGB(0xb9babe, 1.f);
        Line(V(GCx * K, (GCy - R2 - 0.6f) * K), V(GCx * K, (GCy - R2 + TickLen) * K), TickCol, 1.6f * K, 3);
        Line(V(GCx * K, (GCy + R2 + 0.6f) * K), V(GCx * K, (GCy + R2 - TickLen) * K), TickCol, 1.6f * K, 3);
        Line(V((GCx - R2 - 0.6f) * K, GCy * K), V((GCx - R2 + TickLen) * K, GCy * K), TickCol, 1.6f * K, 3);
        Line(V((GCx + R2 + 0.6f) * K, GCy * K), V((GCx + R2 - TickLen) * K, GCy * K), TickCol, 1.6f * K, 3);

        if (LTV.bShowGDot)
        {
            Line(V(GCx * K, GCy * K), V(LTV.GDotDesignX * K, LTV.GDotDesignY * K), RaceHud::FocusAmber, 1.8f * K, 3);
            CircleFill(GCx * K, GCy * K, 1.5f * K, RaceHud::Primary, 4);
            CircleFill(LTV.GDotDesignX * K, LTV.GDotDesignY * K, 4.9f * K, RaceHud::Surface, 4);
            CircleFill(LTV.GDotDesignX * K, LTV.GDotDesignY * K, 3.6f * K, RaceHud::FocusAmber, 5);
        }
        else
        {
            CircleFill(GCx * K, GCy * K, 1.5f * K, RaceHud::Secondary, 4);
        }

        HudText(GCx, LY + 85.5f, LTV.GScalarText,
            15.5f, LTV.bShowGDot ? RaceHud::Primary : RaceHud::Secondary, 0, "Bold", true, 3, 70.f, 11.f);

        // 4 minimal text-free dynamic tyre utilization blocks (FL/FR above RL/RR, local X=740/768, Y=14/52)
        // Subtle axle hairlines & spine connecting the 4 wheels.
        const float FLRightX = LX + BroadcastHud::TyreBlockLocalX[0] + BroadcastHud::TyreBlockDesignW; // 1318.f
        const float FRLeftX  = LX + BroadcastHud::TyreBlockLocalX[1];                                  // 1332.f
        const float FrontAxleY = LY + BroadcastHud::TyreBlockLocalY[0] + BroadcastHud::TyreBlockDesignH * 0.5f - 1.f; // 990.f
        const float RearAxleY  = LY + BroadcastHud::TyreBlockLocalY[2] + BroadcastHud::TyreBlockDesignH * 0.5f - 1.f; // 1028.f
        const float SpineX = (FLRightX + FRLeftX) * 0.5f - 1.f;                                        // 1324.f
        HudBox(FLRightX, FrontAxleY, FRLeftX - FLRightX, 2.f, RGB(0x68686e, 1.f), 1);
        HudBox(FLRightX, RearAxleY,  FRLeftX - FLRightX, 2.f, RGB(0x68686e, 1.f), 1);
        HudBox(SpineX, FrontAxleY + 1.f, 2.f, RearAxleY - FrontAxleY, RGB(0x49494e, 1.f), 1);

        for (int32 I = 0; I < 4; ++I)
        {
            const FBroadcastTyreBlockView& TV = LTV.Tyres[I];
            const float TX = TV.RectDesign.X;
            const float TY = TV.RectDesign.Y;
            const float TW = TV.RectDesign.W; // 14.f
            const float TH = TV.RectDesign.H; // 26.f

            // Dark casing interior + thermal utilization fill rising from bottom (or neutral dash on stale)
            HudBox(TX, TY, TW, TH, RGB(0x33343a, 1.f), 1);
            const float InnerX = TX + 1.f;
            const float InnerY = TY + 1.f;
            const float InnerW = TW - 2.f; // 12.f
            const float InnerH = TH - 2.f; // 24.f
            if (TV.bUsageValid)
            {
                const float FillH = InnerH * FMath::Clamp(TV.UsageFrac01, 0.f, 1.f);
                if (FillH > 0.35f)
                {
                    HudBox(InnerX, InnerY + InnerH - FillH, InnerW, FillH, TV.ThermalColor, 2);
                }
            }
            else
            {
                // Stale / unknown utilization -> centered neutral horizontal dash (never a false full block).
                HudBox(InnerX + 1.f, InnerY + InnerH * 0.5f - 1.f, InnerW - 2.f, 2.f, RaceHud::Secondary, 2);
            }

            // 1 px perimeter frame (red #FF6858 when corner damaged, else neutral #73747B)
            const C FrameCol = TV.bDamaged ? RaceHud::Critical : RGB(0x73747b, 1.f);
            HudRuleH(TX, TY, TW, FrameCol, 3);
            HudRuleH(TX, TY + TH - 1.f, TW, FrameCol, 3);
            HudRuleV(TX, TY, TH, FrameCol, 3);
            HudRuleV(TX + TW - 1.f, TY, TH, FrameCol, 3);
        }
    }

    // =========================================================================
    // 3. Sole Bottom-Left Spectate Camera Badge (TV AUTO / TV HOLD / CLOSE / FAR / HOOD)
    // =========================================================================
    DrawTvCameraZoneBadge(Car, bPreviewTvBadge);
}
}
