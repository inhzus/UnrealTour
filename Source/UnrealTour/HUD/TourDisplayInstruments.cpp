#include "TourDisplayInternal.h"

namespace TourUI
{
FString Clock(double Seconds)
{
    const int32 Ms = FMath::Max(0, FMath::RoundToInt(Seconds * 1000.));
    return FString::Printf(TEXT("%d:%02d.%03d"), Ms / 60000, (Ms / 1000) % 60, Ms % 1000);
}

void FPanel::DrawLapTimerAndAlerts(const ATourDriver& Car, const ATourDriver* View) const
{
    const auto& Lap = View->Lap;
    const auto& Data = View->Instruments;
    const bool bLapInvalid = !Lap.bValid && Lap.Elapsed > 0.;
    const bool bGridHold = Car.IsStartHoldActive() && Lap.Elapsed <= 0.001;
    const int32 Sector = FMath::Clamp(Data.Sector, 1, 3);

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

        // Row 1 (baseline y=65): LAP 04 / 圈数 04, three active-sector ticks, S2.
        HudText(1554.f, 65.f, TourHudLayout::FormatLapHeader(Lap.Count + 1), 17.f, HudPaper, -1, "Bold", true, 2, 92.f);
        for (int32 I = 0; I < 3; ++I)
        {
            HudBox(1650.f + float(I) * 53.f, 56.f, 49.f, 4.f, (I == Sector - 1) ? HudIce : HudRule, 1);
        }
        HudText(1866.f, 65.f, FString::Printf(TEXT("S%d"), Sector), 17.f, HudIce, 1, "Bold", true, 2, 48.f);

        // Row 2 (baseline y=109 / y=106): Elapsed clock (194 px slot) and signed split delta (118 px slot).
        HudText(1553.f, 109.f, Clock(Lap.Elapsed), 40.f, bLapInvalid ? HudCaution : HudPaper,
            -1, "Bold", true, 2, 194.f, 30.f);

        if (!Data.Delta.IsSet() || bLapInvalid || bGridHold)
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

        // Row 3 (baseline y=137): BEST / 最快 and best lap time.
        HudText(1554.f, 137.f, TourHudLayout::BestLapLabel(), 13.f, HudSecondary, -1, "Bold", false, 2, 50.f, 10.f);
        const FString BestStr = (Lap.Best > 0.) ? Clock(Lap.Best) : FString(TEXT("\u2014"));
        HudText(1609.f, 137.f, BestStr, 17.f, HudPaper, -1, "Bold", true, 2, 250.f, 13.f);
    }

    // =========================================================================
    // Top-Center Single Priority Alert Slot (816, 144, 288, 42)
    // =========================================================================
    const FTourHudAlert Alert = TourHudLayout::EvaluateActiveAlert(
        View->bWrongWay,
        View->IsGT3(),
        Data.IsStale(),
        Data.BrakeFadeMin,
        Data.bBrakeWarning,
        Data.WheelLockHoldTimerS > 0.,
        View->bRecovering,
        Data.LapInvalidAlertTimerS > 0.);
    if (Alert.Kind != ETourHudAlertKind::None)
    {
        FScopedClip Clip(*this,
            TourHudLayout::AlertDesignX, TourHudLayout::AlertDesignY,
            TourHudLayout::AlertDesignW, TourHudLayout::AlertDesignH);
        HudGlass(
            TourHudLayout::AlertDesignX, TourHudLayout::AlertDesignY,
            TourHudLayout::AlertDesignW, TourHudLayout::AlertDesignH);

        const C AccentCol = Alert.bCritical ? HudCritical : HudCaution;
        HudBox(TourHudLayout::AlertDesignX, TourHudLayout::AlertDesignY, 4.f, TourHudLayout::AlertDesignH, AccentCol, 1);
        HudText(960.f, 172.f, Alert.Text, 20.f, AccentCol, 0, "Bold", false, 2, 264.f, 14.f);
    }

    // Subtle Recover-to-Track prompt shown ONLY when the manual player car is genuinely
    // off-track, overturned, or stuck (never shown on clean asphalt/kerbs, in Pause/Settings,
    // during standing-start hold, or in Spectate). Zero SBackgroundBlur cost.
    if (Car.IsTrackRecoveryEligible() && Car.IsManualDrive() && (View == &Car)
        && !Car.IsPauseMenuOpen() && !Car.IsSettingsOpen() && !Car.IsStartHoldActive() && !Car.bInspect)
    {
        constexpr float K = TourHudLayout::DesignToSlate;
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
    const auto& Data = View->Instruments;
    const bool bIsGT3 = View->IsGT3();
    const bool bStale = Data.IsStale();

    // =========================================================================
    // 1. Unified Flat Smoked-Glass Parent (576, 927, 768, 126) & Wing Dividers
    // =========================================================================
    FScopedClip Clip(*this,
        TourHudLayout::StripDesignX, TourHudLayout::StripDesignY,
        TourHudLayout::StripDesignW, TourHudLayout::StripDesignH);
    HudGlass(
        TourHudLayout::StripDesignX, TourHudLayout::StripDesignY,
        TourHudLayout::StripDesignW, TourHudLayout::StripDesignH);

    // Two inward vertical hairline dividers at x=776 and x=1144, y=939..1041.
    HudRuleV(776.f, 939.f, 102.f, HudRule, 1);
    HudRuleV(1144.f, 939.f, 102.f, HudRule, 1);

    // =========================================================================
    // 2. Left Wing — Four Live Thermal & Load Tire Cells (576..776, 927..1053)
    // =========================================================================
    const bool bDefaultThreeZone = bIsGT3 && View->TireState.bUseTireMF62 && !View->TireState.bPhysicsCompat;
    for (int32 I = 0; I < 4; ++I)
    {
        const float CellX = 590.f + 92.f * float(I % 2);
        const float CellY = 938.f + 56.f * float(I / 2);
        const bool bRight = (I % 2) != 0;
        const auto& Snap = Data.TireDisplay[I];
        const bool bThermalOk = !bStale && Snap.bThermalValid;
        const bool bShowThreeZone = bThermalOk ? Snap.bThreeZone : bDefaultThreeZone;

        // 19 x 26 thermal tread area at (CellX, CellY + 2).
        if (bShowThreeZone)
        {
            const double Zones[3] = {Snap.TempInnerC, Snap.TempMidC, Snap.TempOuterC};
            for (int32 J = 0; J < 3; ++J)
            {
                // Left wheels read O/M/I; right wheels read I/M/O so inner shoulders face car center.
                const int32 ZoneIdx = bRight ? J : (2 - J);
                const C RibCol = bThermalOk
                    ? HudThermalColor(Zones[ZoneIdx], Snap.OptimalLowC, Snap.OptimalHighC)
                    : HudRule;
                HudBox(CellX + float(J) * 7.f, CellY + 2.f, 5.f, 26.f, RibCol, 1);
            }
        }
        else
        {
            const C BlockCol = bThermalOk
                ? HudThermalColor(Snap.TempMidC, Snap.OptimalLowC, Snap.OptimalHighC)
                : HudRule;
            HudBox(CellX, CellY + 2.f, 19.f, 26.f, BlockCol, 1);
        }

        // Right-aligned integer temperature at (CellX + 60, CellY + 24) and °C at (CellX + 62, CellY + 15).
        if (bThermalOk)
        {
            const C TempCol = HudThermalColor(Snap.DisplayTempC, Snap.OptimalLowC, Snap.OptimalHighC);
            HudText(CellX + 60.f, CellY + 24.f, FString::FromInt(Snap.DisplayTempIntC),
                23.f, TempCol, 1, "Bold", true, 2, 39.f, 14.f);
        }
        else
        {
            HudText(CellX + 60.f, CellY + 24.f, TEXT("\u2014"), 23.f, HudSecondary, 1, "Bold", false, 2);
        }
        HudText(CellX + 62.f, CellY + 15.f, TEXT("\u00B0C"), 12.f, HudSecondary, -1, "Bold", false, 2);

        // Missing flash with valid 3-zone tread falls back to mean tread with a small T marker.
        if (bThermalOk && Snap.bThreeZone && !Snap.bFlashValid)
        {
            HudText(CellX + 62.f, CellY + 26.f, TEXT("T"), 10.f, HudSecondary, -1, "Bold", false, 2);
        }

        // Live normal-force load rail (78 x 4 at CellY + 35, midpoint = 1.0x static, full = 2.0x).
        // Independently valid even when thermal is disabled; cleared only when stale.
        HudBox(CellX, CellY + 35.f, 78.f, 4.f, HudRule, 1);
        if (!bStale && FMath::IsFinite(Data.Tires[I].Load))
        {
            const float LoadRatio = FMath::Clamp(float(Data.Tires[I].Load), 0.f, 2.f);
            const float FillW = 39.f * LoadRatio;
            if (FillW > 0.25f)
            {
                HudBox(CellX, CellY + 35.f, FillW, 4.f, HudPaper, 2);
            }
        }
        HudBox(CellX + 38.f, CellY + 33.f, 2.f, 8.f, HudInk, 3);
    }

    // =========================================================================
    // 3. Center Instruments (776..1144, 927..1053)
    // =========================================================================
    const bool bAbsActive = !bStale && (Data.AbsModeIndex > 0) && (Data.bAbsActive || Data.AbsState == ETourAidState::Active);
    const bool bCueAllowed = Car.bShowCue && !Car.bWrongWay && Car.IsManualDrive() && (View == &Car) && !bStale;
    const ETourBrakeCuePhase CuePhase = TourHudLayout::EvaluateBrakeCuePhase(
        bCueAllowed, Car.Cue, View->Speed, View->BrakeInput, bAbsActive);
    const bool bCueBraking = (CuePhase == ETourBrakeCuePhase::BrakeOptimal
        || CuePhase == ETourBrakeCuePhase::BrakeUrgent
        || CuePhase == ETourBrakeCuePhase::BrakeResponding);

    const double Redline = (Data.RedlineRpm > 100.) ? Data.RedlineRpm : FMath::Max(100., Data.DisplayRedline);
    const double UpshiftRpm = Data.UpshiftRpm;
    const int32 MaxForwardGears = FMath::Max(View->TireState.Profile.NumForwardGears, 2);
    const bool bShiftAlert = !bStale && bIsGT3 && !bCueBraking
        && (Data.Gear >= 1 && Data.Gear < MaxForwardGears)
        && (UpshiftRpm > 0. && Data.Rpm >= UpshiftRpm);
    const bool bLimiterRail = !bStale && bIsGT3 && !bCueBraking && Data.bLimiterActive;

    const bool bEvRegen = !bIsGT3 && !bStale && (Data.DCKW < -0.5);
    constexpr double EvPeakKW = TourUltra::FSpec::PeakW * 0.001; // 1330 kW
    constexpr double EvRegenPeakKW = (TourUltra::FSpec::PeakRegenW * TourUltra::FSpec::RegenEfficiency) * 0.001; // 320 kW
    const float RailRatio = bStale ? 0.f
        : bIsGT3 ? FMath::Clamp(float(Data.Rpm / Redline), 0.f, 1.f)
        : bEvRegen ? FMath::Clamp(float(-Data.DCKW / EvRegenPeakKW), 0.f, 1.f)
        : FMath::Clamp(float(FMath::Max(0., Data.DCKW) / EvPeakKW), 0.f, 1.f);

    const float FlashPulse = 0.72f + 0.28f * FMath::Cos(float(2.0 * UE_DOUBLE_PI * Data.HudClockS / 0.24));
    const bool bShiftFlashActive = !bStale && bIsGT3 && !bCueBraking && (Data.ShiftFlashTimerS > 0.);

    // 30 segments (9 x 7 on 11 px pitch starting at 796, 939).
    for (int32 I = 0; I < 30; ++I)
    {
        C SegCol = HudRule;
        if (!bStale && (float(I) + 0.5f) <= 30.f * RailRatio)
        {
            if (bIsGT3)
            {
                if (bLimiterRail)
                {
                    SegCol = ScaleAlpha(HudCritical, FlashPulse);
                }
                else if (bShiftFlashActive)
                {
                    SegCol = HudPaper;
                }
                else
                {
                    SegCol = (I < 22) ? HudFocus : (I < 27) ? HudCaution : HudCritical;
                    if (bShiftAlert) SegCol = ScaleAlpha(SegCol, FlashPulse);
                }
            }
            else
            {
                SegCol = bEvRegen ? HudPositive : HudIce;
            }
        }
        HudBox(796.f + 11.f * float(I), 939.f, 9.f, 7.f, SegCol, 1);
    }

    // Cue or secondary telemetry + Active/Spectated Car Model Badge inside (795, 953, 330, 24).
    const FActiveVehicleBadgeView ActiveBadge = EvaluateActiveVehicleBadge(
        View->Vehicle().Model, bIsGT3, CuePhase != ETourBrakeCuePhase::Idle, !bStale && Data.bOverRevProtected);

    if (CuePhase == ETourBrakeCuePhase::Idle)
    {
        if (ActiveBadge.bVisible)
        {
            const FAssistHudRect& Slot = ActiveBadge.BadgeRect;
            constexpr float EmPx = 12.5f;
            const FSlateFontInfo BadgeFont = TourLoc::MakeSlateFont(FMath::Max(5.5f, EmPx * 0.625f), FName("Bold"));
            const float MeasuredDesignW = float(Measure->Measure(ActiveBadge.ModelLabel, BadgeFont).X) / K;
            const float PillW = FMath::Clamp(3.f + 7.f + MeasuredDesignW + 8.f, 56.f, Slot.W);
            const float PillX = bIsGT3 ? Slot.X : (Slot.X + (Slot.W - PillW) * 0.5f);
            HudBox(PillX, Slot.Y, PillW, Slot.H, ActiveBadge.FillColor, 1);
            HudBox(PillX, Slot.Y, 3.f, Slot.H, ActiveBadge.AccentColor, 2);
            HudText(PillX + 10.f, Slot.Y + 13.5f, ActiveBadge.ModelLabel, EmPx, ActiveBadge.TextColor,
                -1, "Bold", false, 3, PillW - 15.f, 9.5f);
        }

        if (bStale)
        {
            if (!bIsGT3)
            {
                HudText(796.f, 971.f, TEXT("\u2014"), 14.f, HudSecondary, -1, "Bold", false, 2, ActiveBadge.SocRect.W);
            }
            HudText(1124.f, 971.f, TEXT("\u2014"), 15.f, HudSecondary, 1, "Bold", false, 2, ActiveBadge.RpmKwRect.W);
        }
        else if (bIsGT3)
        {
            if (Data.bOverRevProtected)
            {
                HudText(796.f, 971.f, TourHudLayout::OverRevProtectLabel(), 14.f, HudCaution, -1, "Bold", false, 2, 110.f);
            }

            const FString RpmStr = FMath::IsFinite(Data.Rpm)
                ? FString::Printf(TEXT("%d RPM"), FMath::Max(0, FMath::RoundToInt32(Data.Rpm)))
                : FString(TEXT("\u2014 RPM"));
            HudText(1124.f, 971.f, RpmStr, 15.f, (bShiftAlert || bLimiterRail) ? HudCritical : HudSecondary,
                1, "Bold", true, 2, ActiveBadge.RpmKwRect.W);
        }
        else
        {
            const FString SocStr = FMath::IsFinite(Data.BatterySocPct)
                ? FString::Printf(TEXT("%d%% SOC"), FMath::RoundToInt32(Data.BatterySocPct))
                : FString(TEXT("\u2014% SOC"));
            HudText(796.f, 971.f, SocStr, 14.f, HudSecondary, -1, "Bold", true, 2, ActiveBadge.SocRect.W);

            FString KwStr = TEXT("\u2014 kW");
            if (FMath::IsFinite(Data.DCKW))
            {
                const int32 DcRounded = FMath::RoundToInt32(Data.DCKW);
                KwStr = (DcRounded < 0)
                    ? FString::Printf(TEXT("\u2212%d kW"), -DcRounded)
                    : FString::Printf(TEXT("%d kW"), DcRounded);
            }
            HudText(1124.f, 971.f, KwStr, 15.f, bEvRegen ? HudPositive : HudSecondary, 1, "Bold", true, 2, ActiveBadge.RpmKwRect.W);
        }
    }
    else
    {
        const bool bPrep = (CuePhase == ETourBrakeCuePhase::Prepare);
        const bool bUrgent = (CuePhase == ETourBrakeCuePhase::BrakeUrgent);
        const int32 TargetGear = (bPrep || bCueBraking)
            ? TourHudLayout::ComputeSuggestedTargetGear(
                bIsGT3, Car.Cue.TargetKph, Data.Gear,
                View->TireState.Profile.WheelRadiusM, View->TireState.Profile.FinalDrive,
                View->TireState.Profile.GearRatios, Redline)
            : 0;
        const FString TargetStr = (bIsGT3 && TargetGear > 0)
            ? FString::Printf(TEXT("%d km/h  \u2192 %d"), FMath::RoundToInt32(Car.Cue.TargetKph), TargetGear)
            : FString::Printf(TEXT("%d km/h"), FMath::RoundToInt32(Car.Cue.TargetKph));

        if (bCueBraking)
        {
            HudBox(795.f, 953.f, 330.f, 24.f, HudBrakeBg, 1);
            if (bUrgent)
            {
                // Pulsing bright red 2 px border strictly when genuinely late (MarginM < -8 m without braking).
                const C UrgentEdgeCol = ScaleAlpha(HudCritical, FlashPulse);
                HudBox(795.f, 953.f, 330.f, 2.f, UrgentEdgeCol, 2);
                HudBox(795.f, 975.f, 330.f, 2.f, UrgentEdgeCol, 2);
                HudBox(795.f, 953.f, 2.f, 24.f, UrgentEdgeCol, 2);
                HudBox(1123.f, 953.f, 2.f, 24.f, UrgentEdgeCol, 2);
            }
            const FString LeftStr = FString::Printf(TEXT("T%d   %s"), Car.Cue.Turn,
                *TourHudLayout::FormatSignedMarginM(Car.Cue.MarginM));
            HudText(804.f, 971.f, LeftStr, 15.f, HudPaper, -1, "Bold", true, 3, 118.f, 11.f);
            HudText(960.f, 971.f, TourHudLayout::BrakeCueLabel(), 17.f, HudPaper, 0, "Bold", false, 3, 66.f, 12.f);
            HudText(1116.f, 971.f, TargetStr, 15.f, HudPaper, 1, "Bold", true, 3, 124.f, 11.f);
        }
        else if (bPrep)
        {
            // Calm amber tint + subtle 2 px bottom countdown fill bar converging 0 -> 100% as MarginM -> 0 m.
            HudBox(795.f, 953.f, 330.f, 24.f, ScaleAlpha(HudCaution, 0.12f), 1);
            HudBox(795.f, 953.f, 3.f, 24.f, HudCaution, 2);
            const float PrepFill = TourHudLayout::ComputeBrakePrepareProgress(Car.Cue, View->Speed);
            HudBox(798.f, 975.f, 327.f, 2.f, HudRule, 1);
            if (PrepFill > 0.005f)
            {
                HudBox(798.f, 975.f, 327.f * PrepFill, 2.f, ScaleAlpha(HudCaution, 0.90f), 2);
            }
            const FString LeftStr = FString::Printf(TEXT("T%d   %s"), Car.Cue.Turn,
                *TourHudLayout::FormatSignedMarginM(Car.Cue.MarginM));
            HudText(804.f, 970.f, LeftStr, 15.f, HudPaper, -1, "Bold", true, 3, 148.f, 11.f);
            HudText(1116.f, 970.f, TargetStr, 15.f, HudCaution, 1, "Bold", true, 3, 158.f, 11.f);
        }
        else // Advisory
        {
            HudText(804.f, 971.f, FString::Printf(TEXT("T%d"), Car.Cue.Turn), 15.f, HudSecondary, -1, "Bold", true, 2, 80.f);
            HudText(1116.f, 971.f, TargetStr, 15.f, HudSecondary, 1, "Bold", true, 2, 150.f);
        }
    }

    // =========================================================================
    // 3b. Electronics & Assists Micro-Stack (790..908, 982..1044)
    // =========================================================================
    const FAssistTelemetryView Assists = EvaluateAssistTelemetryView(Data, bIsGT3);
    if (!bStale)
    {
        // Row 1: ABS map & live Bosch M5 modulation intensity chip.
        if (Assists.AbsRect.bVisible)
        {
            const FAssistHudRect& AR = Assists.AbsRect;
            if (Assists.bAbsActive)
            {
                const float FillA = FMath::Lerp(0.22f, 0.46f, Assists.AbsIntensity);
                HudBox(AR.X, AR.Y, AR.W, AR.H, ScaleAlpha(HudCaution, FillA), 1);
                HudBox(AR.X, AR.Y, 3.f, AR.H, HudCaution, 2);
                HudBox(AR.X, AR.Y + AR.H - 2.f, FMath::Max(4.f, AR.W * Assists.AbsIntensity), 2.f, HudCaution, 2);
                if (Assists.AbsIntensity > 0.72f)
                {
                    HudRuleH(AR.X, AR.Y, AR.W, ScaleAlpha(HudCaution, 0.78f), 2);
                }
                HudText(AR.X + 7.f, AR.Y + 13.5f, TEXT("ABS"), 12.f, HudPaper, -1, "Bold", false, 3, 34.f, 9.5f);
                HudText(AR.X + AR.W - 5.f, AR.Y + 13.5f, Assists.AbsValueText, 12.f, HudPaper, 1, "Bold", true, 3, 70.f, 9.5f);
            }
            else if (Assists.bAbsOff)
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, RGB(0xffffff, 0.025f), 1);
                const C DimCol = ScaleAlpha(HudSecondary, 0.48f);
                HudText(AR.X + 7.f, AR.Y + 13.5f, TEXT("ABS"), 12.f, DimCol, -1, "Bold", false, 2, 34.f, 9.5f);
                HudText(AR.X + AR.W - 5.f, AR.Y + 13.5f, Assists.AbsValueText, 12.f, DimCol, 1, "Bold", true, 2, 70.f, 9.5f);
            }
            else
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, RGB(0xffffff, 0.055f), 1);
                HudBox(AR.X, AR.Y, 2.f, AR.H, HudRule, 2);
                HudText(AR.X + 7.f, AR.Y + 13.5f, TEXT("ABS"), 12.f, HudSecondary, -1, "Bold", false, 2, 34.f, 9.5f);
                HudText(AR.X + AR.W - 5.f, AR.Y + 13.5f, Assists.AbsValueText, 12.f, ScaleAlpha(HudPaper, 0.90f), 1, "Bold", true, 2, 70.f, 9.5f);
            }
        }

        // Row 2: Vehicle-specific TC (GT3 TC1/TC2 + 20 ms ignition-cut pulse vs SU7 eTCS).
        if (Assists.TcRect.bVisible)
        {
            const FAssistHudRect& TR = Assists.TcRect;
            if (Assists.bTcIgnitionCutPulse)
            {
                // Crisp 20 ms GT3 V10 discrete ignition-cut peak highlight.
                HudBox(TR.X, TR.Y, TR.W, TR.H, ScaleAlpha(HudCaution, 0.94f), 1);
                HudBox(TR.X, TR.Y, 3.f, TR.H, HudPaper, 2);
                HudBox(TR.X, TR.Y + TR.H - 2.f, FMath::Max(6.f, TR.W * Assists.TcIntensity), 2.f, HudPaper, 2);
                HudText(TR.X + 7.f, TR.Y + 13.5f, Assists.TcLabel, 12.f, HudInk, -1, "Bold", false, 3, 40.f, 9.5f);
                HudText(TR.X + TR.W - 5.f, TR.Y + 13.5f, Assists.TcValueText, 12.f, HudInk, 1, "Bold", true, 3, 64.f, 9.5f);
            }
            else if (Assists.bTcActive)
            {
                const float FillA = FMath::Lerp(0.22f, 0.44f, Assists.TcIntensity);
                HudBox(TR.X, TR.Y, TR.W, TR.H, ScaleAlpha(HudCaution, FillA), 1);
                HudBox(TR.X, TR.Y, 3.f, TR.H, HudCaution, 2);
                HudBox(TR.X, TR.Y + TR.H - 2.f, FMath::Max(4.f, TR.W * Assists.TcIntensity), 2.f, HudCaution, 2);
                HudText(TR.X + 7.f, TR.Y + 13.5f, Assists.TcLabel, 12.f, HudPaper, -1, "Bold", false, 3, 40.f, 9.5f);
                HudText(TR.X + TR.W - 5.f, TR.Y + 13.5f, Assists.TcValueText, 12.f, HudPaper, 1, "Bold", true, 3, 64.f, 9.5f);
            }
            else if (Assists.bTcOff)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, RGB(0xffffff, 0.025f), 1);
                const C DimCol = ScaleAlpha(HudSecondary, 0.48f);
                HudText(TR.X + 7.f, TR.Y + 13.5f, Assists.TcLabel, 12.f, DimCol, -1, "Bold", false, 2, 40.f, 9.5f);
                HudText(TR.X + TR.W - 5.f, TR.Y + 13.5f, Assists.TcValueText, 12.f, DimCol, 1, "Bold", true, 2, 64.f, 9.5f);
            }
            else
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, RGB(0xffffff, 0.055f), 1);
                HudBox(TR.X, TR.Y, 2.f, TR.H, HudRule, 2);
                HudText(TR.X + 7.f, TR.Y + 13.5f, Assists.TcLabel, 12.f, HudSecondary, -1, "Bold", false, 2, 40.f, 9.5f);
                HudText(TR.X + TR.W - 5.f, TR.Y + 13.5f, Assists.TcValueText, 12.f, ScaleAlpha(HudPaper, 0.90f), 1, "Bold", true, 2, 64.f, 9.5f);
            }
        }

        // Row 3: Ultra-minimal micro-chips — TV (SU7 only), ESP (never ESC!), LC (active only).
        if (Assists.bShowTv && Assists.TvRect.bVisible)
        {
            const FAssistHudRect& TVR = Assists.TvRect;
            const C FillCol = Assists.bTvActive ? ScaleAlpha(HudIce, 0.24f) : RGB(0xffffff, 0.05f);
            const C BarCol = Assists.bTvActive ? HudIce : ScaleAlpha(HudIce, 0.55f);
            const C TxtCol = Assists.bTvActive ? HudIce : ScaleAlpha(HudPaper, 0.84f);
            HudBox(TVR.X, TVR.Y, TVR.W, TVR.H, FillCol, 1);
            HudBox(TVR.X, TVR.Y, 2.f, TVR.H, BarCol, 2);
            HudText(TVR.X + TVR.W * 0.5f + 1.f, TVR.Y + 13.5f, Assists.TvText, 11.f, TxtCol, 0, "Bold", true, 2, TVR.W - 6.f, 9.f);
        }

        if (Assists.bShowEsp && Assists.EspRect.bVisible)
        {
            const FAssistHudRect& ER = Assists.EspRect;
            if (Assists.bEspActive)
            {
                const bool bEspCrest = (FMath::Sin(Data.HudClockS * 2.0 * UE_DOUBLE_PI / 0.18) >= -0.2);
                HudBox(ER.X, ER.Y, ER.W, ER.H, bEspCrest ? ScaleAlpha(HudCaution, 0.92f) : ScaleAlpha(HudCaution, 0.36f), 1);
                HudBox(ER.X, ER.Y, 2.f, ER.H, HudCaution, 2);
                HudText(ER.X + ER.W * 0.5f, ER.Y + 13.5f, Assists.EspText, 11.f,
                    bEspCrest ? HudInk : HudPaper, 0, "Bold", false, 3, ER.W - 4.f, 9.f);
            }
            else
            {
                HudBox(ER.X, ER.Y, ER.W, ER.H, RGB(0xffffff, 0.04f), 1);
                HudText(ER.X + ER.W * 0.5f, ER.Y + 13.5f, Assists.EspText, 11.f,
                    ScaleAlpha(HudSecondary, 0.72f), 0, "Bold", false, 2, ER.W - 4.f, 9.f);
            }
        }

        if (Assists.bShowLc && Assists.LcRect.bVisible)
        {
            const FAssistHudRect& LCR = Assists.LcRect;
            HudBox(LCR.X, LCR.Y, LCR.W, LCR.H, ScaleAlpha(HudFocus, 0.90f), 1);
            HudText(LCR.X + LCR.W * 0.5f, LCR.Y + 13.5f, Assists.LcText, 11.f, HudInk, 0, "Bold", false, 3, LCR.W - 4.f, 9.f);
        }
    }

    // Dominant Gear centered at (944, 1021), size 58, with crisp MAN/AUTO badge directly underneath.
    FString GearStr = TEXT("\u2014");
    if (!bStale)
    {
        if (bIsGT3)
        {
            GearStr = (Data.Gear < 0) ? TEXT("R") : (Data.Gear == 0) ? TEXT("N") : FString::FromInt(Data.Gear);
        }
        else
        {
            GearStr = (Data.SignedSpeedKph < -0.8) ? TEXT("R") : TEXT("D");
        }
    }
    const C GearCol = bStale ? HudSecondary
        : bShiftFlashActive ? HudPaper
        : (bShiftAlert || bLimiterRail) ? HudCritical
        : HudFocus;
    HudText(944.f, 1021.f, GearStr, 58.f, GearCol, 0, "Bold", true, 2);

    // Gearbox Mode micro-badge (MAN highlighted clearly vs muted AUTO), always visible even under BRAKE cue.
    if (Assists.bShowGearMode && Assists.GearModeRect.bVisible)
    {
        const FAssistHudRect& GMR = Assists.GearModeRect;
        if (Assists.bManualMode)
        {
            HudBox(GMR.X, GMR.Y, GMR.W, GMR.H, ScaleAlpha(HudFocus, 0.18f), 1);
            HudBox(GMR.X, GMR.Y, GMR.W, 2.f, HudFocus, 2);
            HudText(GMR.X + GMR.W * 0.5f, GMR.Y + 13.5f, Assists.GearModeText, 11.5f, HudFocus, 0, "Bold", false, 3, GMR.W - 4.f, 9.f);
        }
        else
        {
            HudBox(GMR.X, GMR.Y, GMR.W, GMR.H, RGB(0xffffff, 0.04f), 1);
            const C ModeCol = Assists.bManualHold ? HudIce : HudSecondary;
            HudText(GMR.X + GMR.W * 0.5f, GMR.Y + 13.5f, Assists.GearModeText, 11.5f, ModeCol, 0, "Bold", false, 2, GMR.W - 4.f, 9.f);
        }
    }

    // Speed centered at (1054, 1020), size 54, using absolute SignedSpeedKph.
    const FString SpeedStr = (bStale || !FMath::IsFinite(Data.SignedSpeedKph))
        ? FString(TEXT("\u2014"))
        : FString::FromInt(FMath::RoundToInt32(FMath::Abs(Data.SignedSpeedKph)));
    HudText(1054.f, 1020.f, SpeedStr, 54.f, HudPaper, 0, "Bold", true, 2, 134.f, 36.f);

    // Bottom unit row under Speed (aligned on baseline 1039.5 with MAN/AUTO & Row 3).
    // When EV is regen-braking during an active brake cue, pair KM/H with signed regen kW cleanly.
    if (!bIsGT3 && CuePhase != ETourBrakeCuePhase::Idle && bEvRegen && FMath::IsFinite(Data.DCKW))
    {
        const int32 DcRounded = FMath::RoundToInt32(Data.DCKW);
        HudText(992.f, 1039.5f, TEXT("KM/H"), 11.5f, HudSecondary, -1, "Bold", false, 2, 42.f, 9.f);
        HudText(1118.f, 1039.5f, FString::Printf(TEXT("\u2212%d kW"), FMath::Abs(DcRounded)),
            12.f, HudPositive, 1, "Bold", true, 2, 76.f, 9.5f);
    }
    else
    {
        HudText(1054.f, 1039.5f, TEXT("KM/H"), 12.f, HudSecondary, 0, "Bold", false, 2);
    }

    // =========================================================================
    // 4. Right Wing — 2D G-Chart, Pedals, Steering (1144..1344, 927..1053)
    // =========================================================================
    const float GCx = 1202.f * K;
    const float GCy = 981.f * K;
    CircleStroke(GCx, GCy, 19.f * K, HudGRing, 1.f * K, 36, 1);
    CircleStroke(GCx, GCy, 38.f * K, HudGRing, 1.f * K, 48, 1);
    HudRuleH(1202.f - 38.f, 981.f, 76.f, HudRule, 1);
    HudRuleV(1202.f, 981.f - 38.f, 76.f, HudRule, 1);

    const double DispLatG = Data.bHudAccelInit ? Data.HudLatG : Data.LateralG;
    const double DispLongG = Data.bHudAccelInit ? Data.HudLongG : Data.LongitudinalG;
    const bool bFiniteG = FMath::IsFinite(DispLatG) && FMath::IsFinite(DispLongG);

    if (!bStale && bFiniteG)
    {
        double Lx = DispLatG;
        double Ly = DispLongG;
        const double Mag = FMath::Sqrt(Lx * Lx + Ly * Ly);
        if (Mag > 2.0)
        {
            const double S = 2.0 / Mag;
            Lx *= S;
            Ly *= S;
        }
        CircleFill(GCx + 19.f * float(Lx) * K, GCy - 19.f * float(Ly) * K, 5.f * K, HudFocus, 2);
    }

    const FString GStr = (bStale || !bFiniteG)
        ? FString(TEXT("\u2014 G"))
        : FString::Printf(TEXT("%.2f G"), FMath::Sqrt(DispLatG * DispLatG + DispLongG * DispLongG));
    HudText(1202.f, 1040.f, GStr, 16.f, HudPaper, 0, "Bold", true, 2, 92.f, 12.f);

    // Pedal tracks (15 x 54 upward from y=996 at x=1262 BRK and x=1304 THR).
    for (int32 I = 0; I < 2; ++I)
    {
        const float Px = (I == 0) ? 1262.f : 1304.f;
        const float Input = bStale ? 0.f : FMath::Clamp(I == 0 ? View->BrakeInput : View->ThrottleInput, 0.f, 1.f);
        HudBox(Px, 942.f, 15.f, 54.f, HudRule, 1);
        const float FillH = 54.f * Input;
        if (FillH > 0.25f)
        {
            HudBox(Px, 996.f - FillH, 15.f, FillH, (I == 0) ? HudCritical : HudPositive, 2);
        }
        HudText(Px + 7.5f, 1013.f, (I == 0) ? TEXT("BRK") : TEXT("THR"), 12.f, HudSecondary, 0, "Bold", false, 2);
    }

    // Steering rail (1254, 1022, 74, 2), marker clamped to +/-35 px, signed degree readout at (1291, 1043).
    HudBox(1254.f, 1022.f, 74.f, 2.f, HudRule, 1);
    if (!bStale && FMath::IsFinite(Data.SteerDeg))
    {
        const float OffsetPx = FMath::Clamp(float(Data.SteerDeg), -35.f, 35.f);
        HudBox(1289.f + OffsetPx, 1019.f, 4.f, 8.f, HudPaper, 2);
    }
    const FString SteerStr = bStale ? FString(TEXT("\u2014\u00B0")) : TourHudLayout::FormatSignedSteerDeg(Data.SteerDeg);
    HudText(1291.f, 1043.f, SteerStr, 14.f, HudPaper, 0, "Bold", true, 2, 74.f, 11.f);
}
}
