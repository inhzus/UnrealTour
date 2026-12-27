#include "TourDisplayInternal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

namespace TourUI
{
FString Clock(double Seconds)
{
    const int32 Ms = FMath::Max(0, FMath::RoundToInt(Seconds * 1000.));
    return FString::Printf(TEXT("%d:%02d.%03d"), Ms / 60000, (Ms / 1000) % 60, Ms % 1000);
}

void FPanel::DrawLapTimerAndAlerts(const ATourDriver& Car, const ATourDriver* View) const
{
    constexpr float K = TourHudLayout::DesignToSlate;
    const auto& Lap = View->Lap;
    const auto& Data = View->Instruments;
    const bool bQualifyingMode = (Car.GetActiveRaceMode() == TourMenu::ERaceMode::Qualifying);
    const bool bLapDirty = !Lap.bValid && Lap.Elapsed > 0.;
    const bool bQualiLapInvalid = bQualifyingMode && bLapDirty;
    const bool bGridHold = Car.IsStartHoldActive() && Lap.Elapsed <= 0.001;
    const int32 Sector = FMath::Clamp(Data.Sector, 1, 3);
    int32 DisplayLap = Lap.Count + 1;
    int32 TotalLaps = Car.GetActiveLapGoal();
    double DisplayPenaltyS = View->GetTotalPenaltySeconds();
    bool bNextLapInvalid = bQualifyingMode && (Lap.bNextLapInvalid || View->GetPenaltyLedger().bNextLapInvalid);
    bool bFinalLapBanner = (Car.GetFinalLapBannerRemainingS() > 0.0);
    bool bCheckeredBanner = Car.IsCheckeredBannerActive();
    int32 CheckeredRank = Car.GetCheckeredBannerRank();
    double CheckeredElapsedS = Car.GetCheckeredBannerElapsedS();
    const TourRaceRules::FStewardEvent* ActiveStewardPtr = &View->GetActiveStewardEvent();

#if WITH_DEV_AUTOMATION_TESTS
    TourRaceRules::FStewardEvent PreviewSteward;
    FString PreviewMode;
    if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false) && !PreviewMode.IsEmpty())
    {
        if (PreviewMode.Equals(TEXT("penalties"), ESearchCase::IgnoreCase))
        {
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            DisplayPenaltyS = 3.0;
            PreviewSteward.Verdict = TourRaceRules::EStewardVerdict::Penalty3s;
            PreviewSteward.StrikeNumber = 4;
            PreviewSteward.PenaltyAddedS = 3.0;
            PreviewSteward.TotalPenaltyS = 3.0;
            PreviewSteward.DisplayDurationS = 2.5;
            PreviewSteward.RemainingDisplayS = 2.0;
            ActiveStewardPtr = &PreviewSteward;
        }
        else if (PreviewMode.Equals(TEXT("warning3"), ESearchCase::IgnoreCase))
        {
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewSteward.Verdict = TourRaceRules::EStewardVerdict::Warning3Final;
            PreviewSteward.StrikeNumber = 3;
            PreviewSteward.DisplayDurationS = 2.2;
            PreviewSteward.RemainingDisplayS = 1.8;
            ActiveStewardPtr = &PreviewSteward;
        }
        else if (PreviewMode.Equals(TEXT("finallap"), ESearchCase::IgnoreCase))
        {
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            DisplayLap = TotalLaps;
            bFinalLapBanner = true;
        }
        else if (PreviewMode.Equals(TEXT("checkered"), ESearchCase::IgnoreCase))
        {
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            DisplayLap = TotalLaps;
            bCheckeredBanner = true;
            CheckeredRank = 2;
            CheckeredElapsedS = 0.6;
        }
        else if (PreviewMode.Equals(TEXT("nogain"), ESearchCase::IgnoreCase))
        {
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewSteward.Verdict = TourRaceRules::EStewardVerdict::OffTrackNoGain;
            PreviewSteward.DisplayDurationS = 1.8;
            PreviewSteward.RemainingDisplayS = 1.4;
            ActiveStewardPtr = &PreviewSteward;
        }
        else if (PreviewMode.Equals(TEXT("nextinvalid"), ESearchCase::IgnoreCase))
        {
            TotalLaps = 0;
            DisplayLap = 2;
            bNextLapInvalid = true;
            PreviewSteward.Verdict = TourRaceRules::EStewardVerdict::QualiLapAndNextInvalid;
            PreviewSteward.DisplayDurationS = 2.5;
            PreviewSteward.RemainingDisplayS = 2.0;
            ActiveStewardPtr = &PreviewSteward;
        }
    }
#endif

    // =========================================================================
    // Top-Right Timing (1536, 36, 348, 114)
    // =========================================================================
    {
        FScopedClip Clip(*this,
            TourHudLayout::TimingDesignX, TourHudLayout::TimingDesignY,
            TourHudLayout::TimingDesignW, TourHudLayout::TimingDesignH);
        HudGlass(
            TourHudLayout::TimingDesignX, TourHudLayout::TimingDesignY,
            TourHudLayout::TimingDesignW, TourHudLayout::TimingDesignH);

        // Row 1 (baseline y=65): LAP 2 / 3 (or 第 2 / 3 圈 in Race; LAP 02 / 圈数 02 in Quali), 3 sector ticks, S2.
        HudText(1554.f, 65.f, TourHudLayout::FormatLapHeader(DisplayLap, TotalLaps), 17.f, HudPaper, -1, "Bold", true, 2, 114.f, 12.f);
        for (int32 I = 0; I < 3; ++I)
        {
            HudBox(1682.f + float(I) * 48.f, 56.f, 44.f, 4.f, (I == Sector - 1) ? HudIce : HudRule, 1);
        }
        HudText(1866.f, 65.f, FString::Printf(TEXT("S%d"), Sector), 17.f, HudIce, 1, "Bold", true, 2, 42.f);

        // Row 2 (baseline y=109 / y=106): Elapsed clock (194 px slot) and signed split delta (118 px slot).
        HudText(1553.f, 109.f, Clock(Lap.Elapsed), 40.f, bQualiLapInvalid ? HudCaution : HudPaper,
            -1, "Bold", true, 2, 194.f, 30.f);

        if (!Data.Delta.IsSet() || bLapDirty || bGridHold)
        {
            HudText(1866.f, 106.f, TEXT("\u2014"), 26.f, HudSecondary, 1, "Bold", false, 2, 118.f, 20.f);
        }
        else
        {
            const double Val = Data.Delta.GetValue();
            const bool bSlower = (Val > 0.0005);
            const bool bFaster = (Val < -0.0005);
            const FString DeltaStr = bSlower
                ? FString::Printf(TEXT("+%.3f"), Val)
                : bFaster
                    ? FString::Printf(TEXT("\u2212%.3f"), -Val)
                    : FString(TEXT("+0.000"));
            const C DeltaCol = bSlower ? HudCaution : HudPositive;
            HudText(1866.f, 106.f, DeltaStr, 26.f, DeltaCol, 1, "Bold", true, 2, 118.f, 20.f);
        }

        // Row 3 (baseline y=137): BEST / 最快, best lap time, and right-aligned Penalty Pill (+3.0s) or NEXT LAP INVALID.
        const TourHudLayout::FTourTimingRow3Layout Row3 = TourHudLayout::ComputeTimingRow3Layout(
            DisplayPenaltyS, bQualifyingMode, bNextLapInvalid);
        HudText(Row3.BestLabelRect.X, 137.f, TourHudLayout::BestLapLabel(), 13.f, HudSecondary, -1, "Bold", false, 2, Row3.BestLabelRect.W, 10.f);
        const FString BestStr = (Lap.Best > 0.) ? Clock(Lap.Best) : FString(TEXT("\u2014"));
        HudText(Row3.BestValueRect.X, 137.f, BestStr, 17.f, HudPaper, -1, "Bold", true, 2, Row3.BestValueRect.W, 12.f);

        if (Row3.bShowPenalty && Row3.RightBadgeRect.bVisible)
        {
            const FTourHudRect& PR = Row3.RightBadgeRect;
            HudBox(PR.X, PR.Y, PR.W, PR.H, ScaleAlpha(HudCaution, 0.20f), 1);
            HudBox(PR.X, PR.Y, 3.f, PR.H, HudCaution, 2);
            HudText(PR.X + PR.W - 6.f, 137.f, Row3.RightBadgeText, 13.5f, HudCaution, 1, "Bold", true, 3, PR.W - 12.f, 10.f);
        }
        else if (Row3.bShowNextLapInvalid && Row3.RightBadgeRect.bVisible)
        {
            const FTourHudRect& NR = Row3.RightBadgeRect;
            HudBox(NR.X, NR.Y, NR.W, NR.H, ScaleAlpha(HudCaution, 0.18f), 1);
            HudBox(NR.X, NR.Y, 3.f, NR.H, HudCaution, 2);
            HudText(NR.X + NR.W * 0.5f + 1.5f, 136.f, Row3.RightBadgeText, 11.f, HudCaution, 0, "Bold", false, 3, NR.W - 10.f, 9.f);
        }
    }

    // Suppress redundant driving HUD alert pills, checkered banner, and recovery hints while Results Overlay is active.
    if (Car.IsRaceResultsOpen())
    {
        return;
    }

    // =========================================================================
    // Upper-Center 1.8 s Checkered Flag Banner (730, 76, 460, 68) — Zero Blur
    // =========================================================================
    if (bCheckeredBanner)
    {
        const bool bSpectate = Car.IsSpectatorSession();
        const float BX = TourHudLayout::CheckeredBannerDesignX;
        const float BY = TourHudLayout::CheckeredBannerDesignY;
        const float BW = TourHudLayout::CheckeredBannerDesignW;
        const float BH = TourHudLayout::CheckeredBannerDesignH;
        const bool bWinHighlight = !bSpectate && (CheckeredRank <= 1);
        const C AccentCol = bSpectate ? HudIce : (bWinHighlight ? HudFocus : HudPaper);

        FScopedClip Clip(*this, BX, BY, BW, BH);
        HudGlass(BX, BY, BW, BH);
        if (bWinHighlight)
        {
            HudBox(BX, BY, BW, BH, ScaleAlpha(HudFocus, 0.08f), 1);
        }

        // Subtle black-and-white checkered edge accents (2 cols x 6 rows of 11x11 px on both sides).
        constexpr float Cell = 11.f;
        constexpr int32 CheckCols = 2;
        constexpr int32 CheckRows = 6;
        const float CheckStartY = BY + 1.f;
        for (int32 Row = 0; Row < CheckRows; ++Row)
        {
            for (int32 Col = 0; Col < CheckCols; ++Col)
            {
                const bool bWhite = ((Row + Col) % 2) == 0;
                const C SqCol = bWhite ? ScaleAlpha(HudPaper, 0.90f) : ScaleAlpha(HudInk, 0.96f);
                HudBox(BX + float(Col) * Cell, CheckStartY + float(Row) * Cell, Cell, Cell, SqCol, 2);
                const bool bRightWhite = ((Row + (CheckCols - 1 - Col)) % 2) == 0;
                const C RightSqCol = bRightWhite ? ScaleAlpha(HudPaper, 0.90f) : ScaleAlpha(HudInk, 0.96f);
                HudBox(BX + BW - float(CheckCols - Col) * Cell, CheckStartY + float(Row) * Cell, Cell, Cell, RightSqCol, 2);
            }
        }
        HudRuleV(BX + float(CheckCols) * Cell, BY, BH, HudRule, 3);
        HudRuleV(BX + BW - float(CheckCols) * Cell - 1.f, BY, BH, HudRule, 3);

        // Crisp top accent hairline and smooth bottom countdown bar across the 1.8 s window.
        HudBox(BX, BY, BW, 2.f, AccentCol, 3);
        const float RemainFrac = FMath::Clamp(1.f - float(CheckeredElapsedS / FMath::Max(0.1, TourRace::CheckeredBannerDurationS)), 0.f, 1.f);
        HudBox(BX, BY + BH - 2.f, BW, 2.f, HudRule, 2);
        if (RemainFrac > 0.01f)
        {
            HudBox(BX + BW * 0.5f * (1.f - RemainFrac), BY + BH - 2.f, BW * RemainFrac, 2.f, AccentCol, 3);
        }

        const FString BannerText = TourHudLayout::FormatCheckeredBannerText(bSpectate, CheckeredRank);
        HudText(960.f, BY + 43.f, BannerText, 24.f, AccentCol, 0, "Bold", false, 4, BW - 68.f, 15.f);
        return;
    }

    // =========================================================================
    // Top-Center Single Priority Alert Slot (centered @ x=960, y=144, h=42)
    // =========================================================================
    const FTourHudAlert Alert = TourHudLayout::EvaluateActiveAlert(
        View->bWrongWay,
        View->IsGT3(),
        Data.IsStale(),
        Data.BrakeFadeMin,
        Data.bBrakeWarning,
        Data.WheelLockHoldTimerS > 0.,
        View->bRecovering,
        Data.LapInvalidAlertTimerS > 0.,
        bQualifyingMode,
        bFinalLapBanner,
        ActiveStewardPtr);
    if (Alert.Kind != ETourHudAlertKind::None)
    {
        constexpr float AlertEm = 19.f;
        const FSlateFontInfo AlertFont = TourLoc::MakeSlateFont(FMath::Max(5.5f, AlertEm * 0.625f), FName("Bold"));
        const float MeasuredW = float(Measure->Measure(Alert.Text, AlertFont).X) / K;
        const float LeftPad = Alert.bBlackWhiteFlag ? 42.f : 24.f;
        const float PillW = FMath::Clamp(MeasuredW + LeftPad + 24.f, TourHudLayout::AlertDesignW, TourHudLayout::AlertDesignMaxW);
        const float PillX = 960.f - PillW * 0.5f;
        const float PillY = TourHudLayout::AlertDesignY;
        const float PillH = TourHudLayout::AlertDesignH;

        FScopedClip Clip(*this, PillX, PillY, PillW, PillH);
        HudGlass(PillX, PillY, PillW, PillH);

        C AccentCol = HudCaution;
        C TextCol = HudCaution;
        switch (Alert.Tone)
        {
            case ETourHudAlertTone::Critical:
                AccentCol = HudCritical;
                TextCol = HudCritical;
                break;
            case ETourHudAlertTone::Lime:
                AccentCol = HudFocus;
                TextCol = HudFocus;
                HudBox(PillX, PillY, PillW, PillH, ScaleAlpha(HudFocus, 0.11f), 1);
                HudBox(PillX + PillW - 4.f, PillY, 4.f, PillH, HudFocus, 2);
                break;
            case ETourHudAlertTone::Neutral:
                AccentCol = HudIce;
                TextCol = HudPaper;
                break;
            case ETourHudAlertTone::Caution:
            default:
                AccentCol = HudCaution;
                TextCol = HudCaution;
                break;
        }
        HudBox(PillX, PillY, 4.f, PillH, AccentCol, 2);

        if (Alert.bBlackWhiteFlag)
        {
            // FIA Diagonal Black-and-White Flag emblem for FINAL WARNING · 3/3.
            const float Fx = PillX + 14.f;
            const float Fy = PillY + 9.f;
            const float Fw = 18.f;
            const float Fh = 24.f;
            HudBox(Fx, Fy, Fw, Fh, HudInk, 2);
            constexpr int32 Slices = 6;
            const float SliceH = Fh / float(Slices);
            for (int32 S = 0; S < Slices; ++S)
            {
                const float WhiteW = Fw * (1.f - (float(S) + 0.5f) / float(Slices));
                if (WhiteW > 0.5f)
                {
                    HudBox(Fx, Fy + float(S) * SliceH, WhiteW, SliceH + 0.3f, HudPaper, 3);
                }
            }
            HudRuleH(Fx, Fy, Fw, HudRule, 4);
            HudRuleH(Fx, Fy + Fh - 1.f, Fw, HudRule, 4);
            HudRuleV(Fx, Fy, Fh, HudRule, 4);
            HudRuleV(Fx + Fw - 1.f, Fy, Fh, HudRule, 4);

            const float TextCenterX = (PillX + 38.f + PillX + PillW - 10.f) * 0.5f;
            HudText(TextCenterX, PillY + 28.f, Alert.Text, AlertEm, TextCol, 0, "Bold", true, 3, PillW - 52.f, 13.f);
        }
        else
        {
            HudText(960.f, PillY + 28.f, Alert.Text, AlertEm, TextCol, 0, "Bold", true, 3, PillW - 28.f, 13.f);
        }
    }

    // Subtle Recover-to-Track prompt shown ONLY after the manual player car has remained
    // genuinely and continuously off-track, overturned, or stuck past the anti-flicker dwell
    // and spatial hysteresis gate (Item 260; never shown near the track edge, on kerbs, in
    // Pause/Settings, during standing-start hold, CheckeredBanner, ResultsOverlay, or Spectate).
    if (Car.IsTrackRecoveryPromptVisible() && Car.IsManualDrive() && (View == &Car)
        && !Car.IsPauseMenuOpen() && !Car.IsSettingsOpen() && !Car.IsStartHoldActive() && !Car.bInspect)
    {
        const float HintW = 288.f;
        const float HintH = 34.f;
        const float HintX = TourHudLayout::AlertDesignX;
        const float HintY = (Alert.Kind != ETourHudAlertKind::None)
            ? (TourHudLayout::AlertDesignY + TourHudLayout::AlertDesignH + 8.f)
            : TourHudLayout::AlertDesignY;
        FScopedClip Clip(*this, HintX, HintY, HintW, HintH);
        HudGlass(HintX, HintY, HintW, HintH);
        HudBox(HintX, HintY, 3.f, HintH, HudFocus, 1);

        const TourInput::FPromptItem RecoverItem{
            TourInput::IsGamepad() ? ETourGlyph::PadY : ETourGlyph::KeyR,
            ETourGlyph::Count,
            TourHudLayout::RecoverToTrackActionLabel(),
            false
        };
        TourInput::DrawPromptStripSlate(
            *this,
            MakeArrayView(&RecoverItem, 1),
            (HintX + 10.f) * K,
            (HintY + HintH * 0.5f) * K,
            (HintW - 18.f) * K,
            HudPaper,
            11.f,
            0.84f,
            10.f,
            true,
            false,
            2);
    }
}

void FPanel::DrawInstrumentCluster(const ATourDriver& Car, const ATourDriver* View) const
{
    const FTourHudStripRect R = TourHudLayout::ComputeInstrumentStripRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Car.Settings.bHud, Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (!R.bVisible) return;

    constexpr float K = TourHudLayout::DesignToSlate;
    constexpr float OX = TourHudLayout::StripDesignX; // 576.f
    constexpr float OY = TourHudLayout::StripDesignY; // 927.f
    constexpr float SW = TourHudLayout::StripDesignW; // 768.f
    constexpr float SH = TourHudLayout::StripDesignH; // 126.f

    const auto& Data = View->Instruments;
    const bool bIsGT3 = View->IsGT3();
    const bool bStale = Data.IsStale();
    const double Redline = (Data.RedlineRpm > 100.) ? Data.RedlineRpm : FMath::Max(100., Data.DisplayRedline);

    // Evaluate assists and v4 CuePhase BEFORE painting the strip background (instant same-paint state switch).
    const FAssistTelemetryView Assists = EvaluateAssistTelemetryView(Data, bIsGT3);
    const FBottomHudV4View HudV4 = EvaluateBottomHudV4View(
        Data, View->Vehicle().Model, bIsGT3,
        Car.bShowCue, Car.bWrongWay, Car.IsManualDrive(), (View == &Car),
        Car.Cue, View->Speed, View->BrakeInput,
        View->TireState.Profile.WheelRadiusM, View->TireState.Profile.FinalDrive,
        View->TireState.Profile.GearRatios, Redline, Assists);

    const TourHudLayout::FTourHudV4Palette Pal = TourHudLayout::GetHudV4Palette();

    // =========================================================================
    // 1. Unified 768 x 126 Opaque State Fill (576, 927) & Vertical Wing Rules
    //    (No HudGlass, no outer outline, no icons; immediate state switch.)
    // =========================================================================
    FScopedClip Clip(*this, OX, OY, SW, SH);
    HudBox(OX, OY, SW, SH, HudV4.BackgroundColor, 0);

    // Vertical 1 px rules at local x=200 and x=568, y=10..116 (height 106).
    HudRuleV(OX + 200.f, OY + 10.f, 106.f, Pal.RuleTrack, 1);
    HudRuleV(OX + 568.f, OY + 10.f, 106.f, Pal.RuleTrack, 1);

    // =========================================================================
    // 2. Left Wing — Four Live Thermal & Load Tire Cells (0..200)
    // =========================================================================
    const bool bDefaultThreeZone = bIsGT3 && View->TireState.bUseTireMF62 && !View->TireState.bPhysicsCompat;
    for (int32 I = 0; I < 4; ++I)
    {
        const float CellX = OX + 14.f + 92.f * float(I % 2);
        const float CellY = OY + 11.f + 56.f * float(I / 2);
        const bool bRight = (I % 2) != 0;
        const auto& Snap = Data.TireDisplay[I];
        const bool bThermalOk = !bStale && Snap.bThermalValid;
        const bool bShowThreeZone = bThermalOk ? Snap.bThreeZone : bDefaultThreeZone;

        // 19 x 26 thermal tread area at (+0, +2): three 5x26 ribs at pitch 7 or 19x26 uniform block.
        if (bShowThreeZone)
        {
            const double Zones[3] = {Snap.TempInnerC, Snap.TempMidC, Snap.TempOuterC};
            for (int32 J = 0; J < 3; ++J)
            {
                const int32 ZoneIdx = bRight ? J : (2 - J);
                const C RibCol = bThermalOk
                    ? HudThermalColor(Zones[ZoneIdx], Snap.OptimalLowC, Snap.OptimalHighC)
                    : Pal.RuleTrack;
                HudBox(CellX + float(J) * 7.f, CellY + 2.f, 5.f, 26.f, RibCol, 1);
            }
        }
        else
        {
            const C BlockCol = bThermalOk
                ? HudThermalColor(Snap.TempMidC, Snap.OptimalLowC, Snap.OptimalHighC)
                : Pal.RuleTrack;
            HudBox(CellX, CellY + 2.f, 19.f, 26.f, BlockCol, 1);
        }

        // Right-aligned integer temperature at (+60, +25) em 23, °C left-aligned at (+62, +15) em 12.
        if (bThermalOk)
        {
            const C TempCol = HudThermalColor(Snap.DisplayTempC, Snap.OptimalLowC, Snap.OptimalHighC);
            HudText(CellX + 60.f, CellY + 25.f, FString::FromInt(Snap.DisplayTempIntC),
                23.f, TempCol, 1, "Bold", true, 3, 39.f, 14.f);
        }
        else
        {
            HudText(CellX + 60.f, CellY + 25.f, TEXT("\u2014"), 23.f, Pal.Secondary, 1, "Bold", false, 3);
        }
        HudText(CellX + 62.f, CellY + 15.f, TEXT("\u00B0C"), 12.f, Pal.Secondary, -1, "Bold", false, 3);

        // Missing flash with valid 3-zone tread falls back to mean tread with T marker.
        if (bThermalOk && Snap.bThreeZone && !Snap.bFlashValid)
        {
            HudText(CellX + 62.f, CellY + 26.f, TEXT("T"), 10.f, Pal.Secondary, -1, "Bold", false, 3);
        }

        // Load rail (+0, +35, 78, 4), midpoint 1.0x static = 39 px, full 2.0x = 78 px, tick (+38, +33, 2, 8).
        HudBox(CellX, CellY + 35.f, 78.f, 4.f, Pal.RuleTrack, 1);
        if (!bStale && FMath::IsFinite(Data.Tires[I].Load))
        {
            const float LoadRatio = FMath::Clamp(float(Data.Tires[I].Load), 0.f, 2.f);
            const float FillW = 39.f * LoadRatio;
            if (FillW > 0.25f)
            {
                HudBox(CellX, CellY + 35.f, FillW, 4.f, Pal.Primary, 2);
            }
        }
        HudBox(CellX + 38.f, CellY + 33.f, 2.f, 8.f, Pal.NormalBg, 3);
    }

    // =========================================================================
    // 3. Center Cluster — RPM / EV Power Rail (220 + 11*i, 8, 9, 7)
    // =========================================================================
    const double UpshiftRpm = Data.UpshiftRpm;
    const int32 MaxForwardGears = FMath::Max(View->TireState.Profile.NumForwardGears, 2);
    const bool bShiftAlert = !bStale && bIsGT3 && !HudV4.bCueBraking
        && (Data.Gear >= 1 && Data.Gear < MaxForwardGears)
        && (UpshiftRpm > 0. && Data.Rpm >= UpshiftRpm);
    const bool bLimiterRail = !bStale && bIsGT3 && !HudV4.bCueBraking && Data.bLimiterActive;

    constexpr double EvPeakKW = TourUltra::FSpec::PeakW * 0.001; // 1330 kW
    constexpr double EvRegenPeakKW = (TourUltra::FSpec::PeakRegenW * TourUltra::FSpec::RegenEfficiency) * 0.001; // 320 kW
    const float RailRatio = bStale ? 0.f
        : bIsGT3 ? FMath::Clamp(float(Data.Rpm / Redline), 0.f, 1.f)
        : HudV4.bEvRegen ? FMath::Clamp(float(-Data.DCKW / EvRegenPeakKW), 0.f, 1.f)
        : FMath::Clamp(float(FMath::Max(0., Data.DCKW) / EvPeakKW), 0.f, 1.f);

    const float FlashPulse = 0.72f + 0.28f * FMath::Cos(float(2.0 * UE_DOUBLE_PI * Data.HudClockS / 0.24));
    const bool bShiftFlashActive = !bStale && bIsGT3 && !HudV4.bCueBraking && (Data.ShiftFlashTimerS > 0.);

    for (int32 I = 0; I < 30; ++I)
    {
        C SegCol = Pal.RuleTrack;
        if (!bStale && (float(I) + 0.5f) <= 30.f * RailRatio)
        {
            if (bIsGT3)
            {
                if (bLimiterRail)
                {
                    SegCol = ScaleAlpha(Pal.Red, FlashPulse);
                }
                else if (bShiftFlashActive)
                {
                    SegCol = Pal.Primary;
                }
                else
                {
                    SegCol = (I < 22) ? Pal.Lime : (I < 27) ? Pal.Amber : Pal.Red;
                    if (bShiftAlert) SegCol = ScaleAlpha(SegCol, FlashPulse);
                }
            }
            else
            {
                SegCol = HudV4.bEvRegen ? Pal.Green : Pal.Cyan;
            }
        }
        HudBox(OX + 220.f + 11.f * float(I), OY + 8.f, 9.f, 7.f, SegCol, 1);
    }

    // =========================================================================
    // 4. Center Cluster — Idle Model / PROTECT or Dedicated Cue Bed (210, 20, 348, 40)
    // =========================================================================
    if (!HudV4.bShowCueBed)
    {
        if (HudV4.bShowIdleProtect)
        {
            HudText(OX + 384.f, OY + 46.f, HudV4.IdleCenterText, 18.f, Pal.Amber, 0, "Bold", false, 3, 336.f, 12.f);
        }
        else if (HudV4.bShowIdleModel)
        {
            HudText(OX + 384.f, OY + 46.f, HudV4.IdleCenterText, 18.f, Pal.Secondary, 0, "Bold", false, 3, 336.f, 11.f);
        }
    }
    else
    {
        // Base cue bed (210, 20, 348, 40).
        HudBox(OX + 210.f, OY + 20.f, 348.f, 40.f, Pal.CueBed, 1);

        // Center cell (298, 20, 172, 40): prepare inset + progress track, or solid #DA2238 BRAKE cell, or neutral Advisory.
        if (HudV4.bShowPrepareInset)
        {
            HudBox(OX + 298.f, OY + 20.f, 172.f, 40.f, Pal.CueBed, 2);
            HudBox(OX + 298.f, OY + 57.f, 172.f, 3.f, Pal.RuleTrack, 2);
            const float FillW = 172.f * FMath::Clamp(HudV4.PrepareProgress, 0.f, 1.f);
            if (FillW > 0.5f)
            {
                HudBox(OX + 298.f, OY + 57.f, FillW, 3.f, Pal.Primary, 3);
            }
            HudText(OX + 384.f, OY + 48.f, HudV4.CenterActionText, 21.f, Pal.Primary, 0, "Bold", true, 3, 164.f, 16.f);
        }
        else if (HudV4.bShowBrakeCell)
        {
            HudBox(OX + 298.f, OY + 20.f, 172.f, 40.f, Pal.BrakeCell, 2);
            HudText(OX + 384.f, OY + 48.f, HudV4.CenterActionText, 26.f, Pal.Primary, 0, "Bold", false, 3, 164.f, 16.f);

            if (HudV4.bPulseUrgentBorder)
            {
                // Pulse ONLY a 2 px white inside cell border with existing 0.24 s FlashPulse.
                const C UrgentEdge = ScaleAlpha(Pal.Primary, FlashPulse);
                HudBox(OX + 298.f, OY + 20.f, 172.f, 2.f, UrgentEdge, 4);
                HudBox(OX + 298.f, OY + 58.f, 172.f, 2.f, UrgentEdge, 4);
                HudBox(OX + 298.f, OY + 22.f,   2.f, 36.f, UrgentEdge, 4);
                HudBox(OX + 468.f, OY + 22.f,   2.f, 36.f, UrgentEdge, 4);
            }
        }

        // Dedicated TURN (254) and TARGET (514) slots.
        HudText(OX + 254.f, OY + 34.f, HudV4.TurnLabel, 12.f, Pal.Secondary, 0, "Bold", false, 3, 80.f, 10.f);
        HudText(OX + 254.f, OY + 56.f, HudV4.TurnNumberText, 24.f, Pal.Primary, 0, "Bold", true, 3, 80.f, 16.f);

        HudText(OX + 514.f, OY + 34.f, HudV4.TargetLabel, 12.f, Pal.Secondary, 0, "Bold", false, 3, 80.f, 10.f);
        HudText(OX + 514.f, OY + 56.f, HudV4.TargetNumberText, 24.f, Pal.Primary, 0, "Bold", true, 3, 80.f, 16.f);
    }

    // =========================================================================
    // 5. Center Cluster Lower Band — ABS/TC, Gear, Dead-Center Speed, RPM/EV
    // =========================================================================
    if (!bStale)
    {
        // ABS (210, 68, 82, 21), text left x=216 / right x=286 baseline 83 em 12, bottom 2 px intensity fill.
        if (Assists.AbsRect.bVisible)
        {
            const FAssistHudRect& AR = Assists.AbsRect;
            if (Assists.bAbsActive)
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, Pal.AbsActiveBg, 1);
                HudBox(AR.X, AR.Y + AR.H - 2.f, FMath::Max(4.f, AR.W * Assists.AbsIntensity), 2.f, Pal.Amber, 2);
                HudText(OX + 216.f, OY + 83.f, TEXT("ABS"), 12.f, Pal.Primary, -1, "Bold", false, 3, 28.f, 9.f);
                HudText(OX + 286.f, OY + 83.f, Assists.AbsValueText, 12.f, Pal.Primary, 1, "Bold", true, 3, 44.f, 9.f);
            }
            else if (Assists.bAbsOff)
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, RGB(0xffffff, 0.08f), 1);
                const C DimCol = ScaleAlpha(Pal.Secondary, 0.55f);
                HudText(OX + 216.f, OY + 83.f, TEXT("ABS"), 12.f, DimCol, -1, "Bold", false, 3, 28.f, 9.f);
                HudText(OX + 286.f, OY + 83.f, Assists.AbsValueText, 12.f, DimCol, 1, "Bold", true, 3, 44.f, 9.f);
            }
            else
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, Pal.RuleTrack, 1);
                HudText(OX + 216.f, OY + 83.f, TEXT("ABS"), 12.f, Pal.Primary, -1, "Bold", false, 3, 28.f, 9.f);
                HudText(OX + 286.f, OY + 83.f, Assists.AbsValueText, 12.f, Pal.Primary, 1, "Bold", true, 3, 44.f, 9.f);
            }
        }

        // TC / eTCS (210, 94, 82, 21), text left x=216 / right x=286 baseline 109 em 12.
        if (Assists.TcRect.bVisible)
        {
            const FAssistHudRect& TR = Assists.TcRect;
            if (Assists.bTcIgnitionCutPulse)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, Pal.Amber, 1);
                HudBox(TR.X, TR.Y + TR.H - 2.f, FMath::Max(6.f, TR.W * Assists.TcIntensity), 2.f, Pal.Primary, 2);
                HudText(OX + 216.f, OY + 109.f, Assists.TcLabel, 12.f, Pal.NormalBg, -1, "Bold", false, 3, 34.f, 9.f);
                HudText(OX + 286.f, OY + 109.f, Assists.TcValueText, 12.f, Pal.NormalBg, 1, "Bold", true, 3, 38.f, 9.f);
            }
            else if (Assists.bTcActive)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, Pal.AbsActiveBg, 1);
                HudBox(TR.X, TR.Y + TR.H - 2.f, FMath::Max(4.f, TR.W * Assists.TcIntensity), 2.f, Pal.Amber, 2);
                HudText(OX + 216.f, OY + 109.f, Assists.TcLabel, 12.f, Pal.Primary, -1, "Bold", false, 3, 34.f, 9.f);
                HudText(OX + 286.f, OY + 109.f, Assists.TcValueText, 12.f, Pal.Primary, 1, "Bold", true, 3, 38.f, 9.f);
            }
            else if (Assists.bTcOff)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, RGB(0xffffff, 0.08f), 1);
                const C DimCol = ScaleAlpha(Pal.Secondary, 0.55f);
                HudText(OX + 216.f, OY + 109.f, Assists.TcLabel, 12.f, DimCol, -1, "Bold", false, 3, 34.f, 9.f);
                HudText(OX + 286.f, OY + 109.f, Assists.TcValueText, 12.f, DimCol, 1, "Bold", true, 3, 38.f, 9.f);
            }
            else
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, Pal.RuleTrack, 1);
                HudText(OX + 216.f, OY + 109.f, Assists.TcLabel, 12.f, Pal.Secondary, -1, "Bold", false, 3, 34.f, 9.f);
                HudText(OX + 286.f, OY + 109.f, Assists.TcValueText, 12.f, Pal.Primary, 1, "Bold", true, 3, 38.f, 9.f);
            }
        }
    }

    // Gear (316, 102, em 43) & gearbox mode (316, 119, em 11, max 44).
    const C GearCol = bStale ? Pal.Secondary
        : bShiftFlashActive ? Pal.Primary
        : (bShiftAlert || bLimiterRail) ? Pal.Red
        : Pal.Lime;
    HudText(OX + 316.f, OY + 102.f, HudV4.GearText, 43.f, GearCol, 0, "Bold", true, 3, 44.f, 28.f);

    const C ModeCol = bStale ? Pal.Secondary
        : Assists.bManualMode ? Pal.Lime
        : Assists.bManualHold ? Pal.Cyan
        : Pal.Secondary;
    HudText(OX + 316.f, OY + 119.f, HudV4.GearModeText, 11.f, ModeCol, 0, "Bold", false, 3, 44.f, 9.f);

    // Dead-Center Current Speed (384, 104, em 54, max 90) & KM/H (384, 119, em 12).
    // Global x = 576 + 384 = 960 even for 0, 99, 100 and missing values.
    HudText(HudV4.SpeedAnchorDesignX, OY + 104.f, HudV4.SpeedText, 54.f, Pal.Primary, 0, "Bold", true, 3, 90.f, 34.f);
    HudText(HudV4.SpeedAnchorDesignX, OY + 119.f, HudV4.SpeedUnitText, 12.f, Pal.Secondary, 0, "Bold", false, 3, 90.f, 9.f);

    // Lower-right section (x = 438..558): GT3 RPM + PROTECT / LC / NEXT GEAR, or EV SOC+kW + TV/ESP/LC.
    if (bIsGT3)
    {
        const C RpmCol = bStale ? Pal.Secondary : (bShiftAlert || bLimiterRail) ? Pal.Red : Pal.Primary;
        HudText(OX + 554.f, OY + 85.f, HudV4.RightTopText, 16.f, RpmCol, 1, "Bold", true, 3, 112.f, 11.f);

        if (HudV4.bRightBottomIsProtect)
        {
            HudText(OX + 554.f, OY + 109.f, HudV4.RightBottomText, 13.f, Pal.Amber, 1, "Bold", false, 3, 116.f, 10.f);
        }
        else if (!bStale && Assists.bShowLc && Assists.LcRect.bVisible)
        {
            const FAssistHudRect& LCR = Assists.LcRect;
            HudBox(LCR.X, LCR.Y, LCR.W, LCR.H, Pal.Lime, 1);
            HudText(LCR.X + LCR.W * 0.5f, OY + 109.f, Assists.LcText, 11.f, Pal.NormalBg, 0, "Bold", false, 3, LCR.W - 4.f, 9.f);
        }
        else if (!HudV4.RightBottomText.IsEmpty())
        {
            HudText(OX + 554.f, OY + 109.f, HudV4.RightBottomText, 13.f, Pal.Secondary, 1, "Bold", true, 3, 116.f, 10.f);
        }

        if (!bStale && !HudV4.bRightBottomIsProtect && HudV4.SuggestedGear <= 0 && Assists.bShowEsp && Assists.EspRect.bVisible)
        {
            const FAssistHudRect& ER = Assists.EspRect;
            if (Assists.bEspActive)
            {
                const bool bEspCrest = (FMath::Sin(Data.HudClockS * 2.0 * UE_DOUBLE_PI / 0.18) >= -0.2);
                HudBox(ER.X, ER.Y, ER.W, ER.H, bEspCrest ? Pal.Amber : Pal.AbsActiveBg, 1);
                HudText(ER.X + ER.W * 0.5f, OY + 109.f, Assists.EspText, 11.f,
                    bEspCrest ? Pal.NormalBg : Pal.Primary, 0, "Bold", false, 3, ER.W - 4.f, 9.f);
            }
            else
            {
                HudBox(ER.X, ER.Y, ER.W, ER.H, Pal.RuleTrack, 1);
                HudText(ER.X + ER.W * 0.5f, OY + 109.f, Assists.EspText, 11.f, Pal.Secondary, 0, "Bold", false, 3, ER.W - 4.f, 9.f);
            }
        }
    }
    else
    {
        if (HudV4.bEvCombinedTopRow)
        {
            // Combine SOC and signed kW on baseline 85 em 12 inside 120 px (438..558) when lower badges occupy row 2.
            HudText(OX + 438.f, OY + 85.f, HudV4.RightTopText, 12.f, Pal.Secondary, -1, "Bold", true, 3, 54.f, 9.5f);
            HudText(OX + 558.f, OY + 85.f, HudV4.RightTopKwText, 12.f,
                HudV4.bEvRegen ? Pal.Green : Pal.Primary, 1, "Bold", true, 3, 62.f, 9.5f);
        }
        else
        {
            const C KwCol = bStale ? Pal.Secondary : (HudV4.bEvRegen ? Pal.Green : Pal.Primary);
            HudText(OX + 554.f, OY + 85.f, HudV4.RightTopText, 15.f, KwCol, 1, "Bold", true, 3, 116.f, 11.f);
            HudText(OX + 438.f, OY + 119.f, HudV4.RightBottomText, 11.f, Pal.Secondary, -1, "Bold", true, 3, 116.f, 9.f);
        }

        if (!bStale)
        {
            const float BadgeEm = Assists.bShowLc ? 10.f : 11.f;
            if (Assists.bShowTv && Assists.TvRect.bVisible)
            {
                const FAssistHudRect& TVR = Assists.TvRect;
                HudBox(TVR.X, TVR.Y, TVR.W, TVR.H, Assists.bTvActive ? ScaleAlpha(Pal.Cyan, 0.24f) : Pal.RuleTrack, 1);
                HudText(TVR.X + TVR.W * 0.5f, OY + 109.f, Assists.TvText, BadgeEm,
                    Assists.bTvActive ? Pal.Cyan : Pal.Secondary, 0, "Bold", true, 3, TVR.W - 4.f, 9.f);
            }
            if (Assists.bShowEsp && Assists.EspRect.bVisible)
            {
                const FAssistHudRect& ER = Assists.EspRect;
                if (Assists.bEspActive)
                {
                    const bool bEspCrest = (FMath::Sin(Data.HudClockS * 2.0 * UE_DOUBLE_PI / 0.18) >= -0.2);
                    HudBox(ER.X, ER.Y, ER.W, ER.H, bEspCrest ? Pal.Amber : Pal.AbsActiveBg, 1);
                    HudText(ER.X + ER.W * 0.5f, OY + 109.f, Assists.EspText, BadgeEm,
                        bEspCrest ? Pal.NormalBg : Pal.Primary, 0, "Bold", false, 3, ER.W - 4.f, 9.f);
                }
                else
                {
                    HudBox(ER.X, ER.Y, ER.W, ER.H, Pal.RuleTrack, 1);
                    HudText(ER.X + ER.W * 0.5f, OY + 109.f, Assists.EspText, BadgeEm, Pal.Secondary, 0, "Bold", false, 3, ER.W - 4.f, 9.f);
                }
            }
            if (Assists.bShowLc && Assists.LcRect.bVisible)
            {
                const FAssistHudRect& LCR = Assists.LcRect;
                HudBox(LCR.X, LCR.Y, LCR.W, LCR.H, Pal.Lime, 1);
                HudText(LCR.X + LCR.W * 0.5f, OY + 109.f, Assists.LcText, BadgeEm, Pal.NormalBg, 0, "Bold", false, 3, LCR.W - 4.f, 9.f);
            }
        }
    }

    // =========================================================================
    // 6. Right Wing — 2D G-Plot, Pedals, Steering (568..768)
    // =========================================================================
    const float GCx = HudV4.GCenterDesignX * K;
    const float GCy = HudV4.GCenterDesignY * K;
    CircleStroke(GCx, GCy, HudV4.GInnerRadiusDesign * K, Pal.GRings, 1.f * K, 36, 1);
    CircleStroke(GCx, GCy, HudV4.GOuterRadiusDesign * K, Pal.GRings, 1.f * K, 48, 1);
    HudRuleH(OX + 588.f, OY + 54.f, 76.f, Pal.RuleTrack, 1);
    HudRuleV(OX + 626.f, OY + 16.f, 76.f, Pal.RuleTrack, 1);

    if (HudV4.bShowGDot)
    {
        CircleFill(HudV4.GDotDesignX * K, HudV4.GDotDesignY * K, 5.f * K, Pal.Lime, 2);
    }
    HudText(OX + 626.f, OY + 113.f, HudV4.GScalarText, 16.f, Pal.Primary, 0, "Bold", true, 3, 92.f, 12.f);

    // Pedal tracks (15 x 54 rising from y=69 at x=686 BRK and x=728 THR; captions baseline 86 em 12).
    for (int32 I = 0; I < 2; ++I)
    {
        const float Px = OX + ((I == 0) ? 686.f : 728.f);
        const float Input = bStale ? 0.f : FMath::Clamp(I == 0 ? View->BrakeInput : View->ThrottleInput, 0.f, 1.f);
        HudBox(Px, OY + 15.f, 15.f, 54.f, Pal.RuleTrack, 1);
        const float FillH = 54.f * Input;
        if (FillH > 0.25f)
        {
            HudBox(Px, OY + 69.f - FillH, 15.f, FillH, (I == 0) ? Pal.Red : Pal.Green, 2);
        }
        HudText(Px + 7.5f, OY + 86.f, (I == 0) ? TEXT("BRK") : TEXT("THR"), 12.f, Pal.Secondary, 0, "Bold", false, 3);
    }

    // Steering rail (678, 95, 74, 2), marker (713 + clamped degrees, 92, 4, 8), signed degrees (715, 116, 14).
    HudBox(OX + 678.f, OY + 95.f, 74.f, 2.f, Pal.RuleTrack, 1);
    if (!bStale && FMath::IsFinite(Data.SteerDeg))
    {
        const float OffsetPx = FMath::Clamp(float(Data.SteerDeg), -35.f, 35.f);
        HudBox(OX + 713.f + OffsetPx, OY + 92.f, 4.f, 8.f, Pal.Primary, 2);
    }
    const FString SteerStr = bStale ? FString(TEXT("\u2014\u00B0")) : TourHudLayout::FormatSignedSteerDeg(Data.SteerDeg);
    HudText(OX + 715.f, OY + 116.f, SteerStr, 14.f, Pal.Primary, 0, "Bold", true, 3, 74.f, 11.f);
}
}
