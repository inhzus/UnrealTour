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
    int32 DisplayTrackLimitWarnings = View->GetPenaltyLedger().WarningCount;
    bool bNextLapInvalid = bQualifyingMode && (Lap.bNextLapInvalid || View->GetPenaltyLedger().bNextLapInvalid);
    bool bFinalLapBanner = (Car.GetFinalLapBannerRemainingS() > 0.0);
    bool bCheckeredBanner = Car.IsCheckeredBannerActive();
    int32 CheckeredRank = Car.GetCheckeredBannerRank();
    double CheckeredElapsedS = Car.GetCheckeredBannerElapsedS();
    const TourRaceRules::FStewardEvent* ActiveStewardPtr = &View->GetActiveStewardEvent();
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* ActiveLiveSignalsPtr = &Car.GetLiveCircuitSignals();
    const TourHudLayout::FTourFastestLapToast* ActiveFastestLapPtr = &Car.GetFastestLapToast();
    ESectorPaceState FocusSectorPace[TourCircuitSignals::SectorCount] = {
        ESectorPaceState::Pending, ESectorPaceState::Pending, ESectorPaceState::Pending
    };
    {
        const FContinuousDeltaSnapshot PaceDeltaSnap = GetContinuousDeltaSnapshot(Data);
        const double SessionBestSec[TourCircuitSignals::SectorCount] = {
            Car.GetSessionBestSectorSeconds(0),
            Car.GetSessionBestSectorSeconds(1),
            Car.GetSessionBestSectorSeconds(2)
        };
        EvaluateFocusSectorPaceStates(Sector, PaceDeltaSnap, SessionBestSec, FocusSectorPace);
    }

#if WITH_DEV_AUTOMATION_TESTS
    TourRaceRules::FStewardEvent PreviewSteward;
    TourCircuitSignals::FLiveCircuitSignalSnapshot PreviewLiveSignals;
    TourHudLayout::FTourFastestLapToast PreviewFastestLap;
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
        else if (PreviewMode.Equals(TEXT("yellow_flag"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("fia_yellow"), ESearchCase::IgnoreCase))
        {
            using TourCircuitSignals::EFiaFlagState;
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewLiveSignals.bValid = true;
            PreviewLiveSignals.GlobalFlag = EFiaFlagState::Yellow;
            PreviewLiveSignals.SectorFlags[0] = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[1] = EFiaFlagState::Yellow;
            PreviewLiveSignals.SectorFlags[2] = EFiaFlagState::Green;
            PreviewLiveSignals.FocusCarFlag = EFiaFlagState::Yellow;
            PreviewLiveSignals.FocusCarFlagSector = 2;
            PreviewLiveSignals.BlinkPhase01 = 1.0f;
            ActiveLiveSignalsPtr = &PreviewLiveSignals;
        }
        else if (PreviewMode.Equals(TEXT("double_yellow"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("fia_double_yellow"), ESearchCase::IgnoreCase))
        {
            using TourCircuitSignals::EFiaFlagState;
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewLiveSignals.bValid = true;
            PreviewLiveSignals.GlobalFlag = EFiaFlagState::DoubleYellow;
            PreviewLiveSignals.SectorFlags[0] = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[1] = EFiaFlagState::DoubleYellow;
            PreviewLiveSignals.SectorFlags[2] = EFiaFlagState::Green;
            PreviewLiveSignals.FocusCarFlag = EFiaFlagState::DoubleYellow;
            PreviewLiveSignals.FocusCarFlagSector = 2;
            PreviewLiveSignals.BlinkPhase01 = 1.0f;
            ActiveLiveSignalsPtr = &PreviewLiveSignals;
        }
        else if (PreviewMode.Equals(TEXT("blue_flag"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("fia_blue"), ESearchCase::IgnoreCase))
        {
            using TourCircuitSignals::EFiaFlagState;
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewLiveSignals.bValid = true;
            PreviewLiveSignals.GlobalFlag = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[0] = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[1] = EFiaFlagState::Yellow;
            PreviewLiveSignals.SectorFlags[2] = EFiaFlagState::Green;
            PreviewLiveSignals.FocusCarFlag = EFiaFlagState::Blue;
            PreviewLiveSignals.bFocusCarBlueFlag = true;
            PreviewLiveSignals.BlinkPhase01 = 1.0f;
            ActiveLiveSignalsPtr = &PreviewLiveSignals;
        }
        else if (PreviewMode.Equals(TEXT("slippery_flag"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("fia_slippery"), ESearchCase::IgnoreCase))
        {
            using TourCircuitSignals::EFiaFlagState;
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewLiveSignals.bValid = true;
            PreviewLiveSignals.GlobalFlag = EFiaFlagState::SurfaceSlippery;
            PreviewLiveSignals.SectorFlags[0] = EFiaFlagState::SurfaceSlippery;
            PreviewLiveSignals.SectorFlags[1] = EFiaFlagState::SurfaceSlippery;
            PreviewLiveSignals.SectorFlags[2] = EFiaFlagState::SurfaceSlippery;
            PreviewLiveSignals.FocusCarFlag = EFiaFlagState::SurfaceSlippery;
            PreviewLiveSignals.SlipperyToastRemainS = 2.4f;
            PreviewLiveSignals.BlinkPhase01 = 1.0f;
            ActiveLiveSignalsPtr = &PreviewLiveSignals;
        }
        else if (PreviewMode.Equals(TEXT("green_flag"), ESearchCase::IgnoreCase)
            || PreviewMode.Equals(TEXT("fia_green"), ESearchCase::IgnoreCase))
        {
            using TourCircuitSignals::EFiaFlagState;
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            PreviewLiveSignals.bValid = true;
            PreviewLiveSignals.GlobalFlag = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[0] = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[1] = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[2] = EFiaFlagState::Green;
            PreviewLiveSignals.FocusCarFlag = EFiaFlagState::Green;
            PreviewLiveSignals.GreenClearToastRemainS = 1.4f;
            PreviewLiveSignals.BlinkPhase01 = 1.0f;
            ActiveLiveSignalsPtr = &PreviewLiveSignals;
        }
        else if (PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase))
        {
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            DisplayTrackLimitWarnings = 3; // Persistent TL 3/3 B&W warning in Timing Row 3
            FocusSectorPace[0] = ESectorPaceState::SessionBest;  // Purple S1
            FocusSectorPace[1] = ESectorPaceState::PersonalBest; // Green S2
            FocusSectorPace[2] = ESectorPaceState::Active;       // Active S3
            PreviewFastestLap.Trigger(1, TEXT("WEB"), 138.412);
            ActiveFastestLapPtr = &PreviewFastestLap;
        }
        else if (PreviewMode.Equals(TEXT("hud22_wet_aqua"), ESearchCase::IgnoreCase))
        {
            using TourCircuitSignals::EFiaFlagState;
            DisplayLap = 2;
            TotalLaps = (TotalLaps > 0) ? TotalLaps : 3;
            DisplayTrackLimitWarnings = 2;
            PreviewLiveSignals.bValid = true;
            PreviewLiveSignals.GlobalFlag = EFiaFlagState::DoubleYellow;
            PreviewLiveSignals.SectorFlags[0] = EFiaFlagState::Green;
            PreviewLiveSignals.SectorFlags[1] = EFiaFlagState::DoubleYellow;
            PreviewLiveSignals.SectorFlags[2] = EFiaFlagState::Green;
            PreviewLiveSignals.FocusCarFlag = EFiaFlagState::DoubleYellow;
            PreviewLiveSignals.FocusCarFlagSector = 2;
            PreviewLiveSignals.bFocusCarBlueFlag = true; // Preempted by Double Yellow -> BLUE chip in Timing
            PreviewLiveSignals.BlinkPhase01 = 1.0f;
            ActiveLiveSignalsPtr = &PreviewLiveSignals;
        }
    }
#endif

    // Evaluate active TopCenter alert early so Timing Header knows if Blue Flag is preempted.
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
        ActiveStewardPtr,
        ActiveLiveSignalsPtr,
        ActiveFastestLapPtr);
    const bool bBlueFlagPreempted = (ActiveLiveSignalsPtr != nullptr)
        && ActiveLiveSignalsPtr->bValid
        && !ActiveLiveSignalsPtr->bInMenuShowcase
        && !ActiveLiveSignalsPtr->bStartHoldActive
        && ActiveLiveSignalsPtr->bFocusCarBlueFlag
        && (Alert.Kind != ETourHudAlertKind::BlueFlag)
        && (Alert.Kind != ETourHudAlertKind::None);

    // =========================================================================
    // Top-Right Combined Timing Header (1528, 32, 360, 136) — Seamless top of 360 x 336 panel
    // =========================================================================
    {
        const FPanel TimingP = WithHudAnchor(EHudAnchor::TopRight);
        constexpr float TX = TourHudLayout::TimingDesignX; // 1528.f
        constexpr float TY = TourHudLayout::TimingDesignY; // 32.f
        constexpr float TW = TourHudLayout::TimingDesignW; // 360.f
        constexpr float TH = TourHudLayout::TimingDesignH; // 136.f
        constexpr float HeaderH = 45.f;
        constexpr float FooterY = TY + TH - 32.f;          // 136.f
        constexpr float FooterH = 32.f;

        // P1.2-C: Fixed-width Timing header with MaxWidthDesign-clamped text; redundant FScopedClip pruned for Slate batching.
        TimingP.HudBox(TX, TY, TW, TH, RaceHud::Surface, 0);
        TimingP.HudBox(TX, TY, TW, HeaderH, RaceHud::Header, 1);
        TimingP.HudBox(TX, FooterY, TW, FooterH, RaceHud::Header, 1);

        // Row 1 Header (y=32..77, baseline y=62): LAP 1 / 3, 3 sector bars (Purple SB / Green PB / Caution / Yellow / Double-Yellow twin bar), S1.
        TimingP.HudText(TX + 16.f, TY + 30.f, TourHudLayout::FormatLapHeader(DisplayLap, TotalLaps),
            18.f, RaceHud::Primary, -1, "Bold", true, 2, 124.f, 13.f);
        const FTourSectorBarsView SectorBars = EvaluateSectorBarsView(Sector, ActiveLiveSignalsPtr, FocusSectorPace);
        for (int32 I = 0; I < TourCircuitSignals::SectorCount; ++I)
        {
            const FTourSectorBarView& Bar = SectorBars.Bars[I];
            if (Bar.bDoubleYellow)
            {
                // HUD 2.2A: Twin parallel pulsing bars with dark separation gap distinguish Double Yellow from single Yellow.
                TimingP.HudBox(Bar.RectDesign.X, Bar.RectDesign.Y - 2.f, Bar.RectDesign.W, 2.5f, Bar.Color, 2);
                TimingP.HudBox(Bar.RectDesign.X, Bar.RectDesign.Y + 0.5f, Bar.RectDesign.W, 2.0f, RaceHud::Socket, 2);
                TimingP.HudBox(Bar.RectDesign.X, Bar.RectDesign.Y + 2.5f, Bar.RectDesign.W, 2.5f, Bar.Color, 2);
            }
            else
            {
                TimingP.HudBox(Bar.RectDesign.X, Bar.RectDesign.Y, Bar.RectDesign.W, Bar.RectDesign.H, Bar.Color, 2);
            }
        }
        TimingP.HudText(TX + TW - 16.f, TY + 30.f, FString::Printf(TEXT("S%d"), Sector),
            18.f, RaceHud::Primary, 1, "Bold", true, 2, 36.f, 13.f);

        // Row 2 Clock + Reserved Sector Split Delta (y=77..136): 48 px clock left, labeled S1/S2/S3 delta right.
        TimingP.HudText(TX + 16.f, TY + 91.f, Clock(Lap.Elapsed), 48.f,
            bQualiLapInvalid ? RaceHud::Caution : RaceHud::Primary,
            -1, "Bold", true, 2, 216.f, 34.f);

        // HUD 2.2A: Compact persistent BLUE chip when Blue Flag is active but TopCenter is preempted by Priority 1-5 alerts.
        if (bBlueFlagPreempted)
        {
            constexpr float BlueX = TX + 236.f; // 1764..1812 (clear of Clock <=1726 and S1 DELTA >=1820)
            constexpr float BlueY = TY + 49.f;  // 81..98
            constexpr float BlueW = 46.f;
            constexpr float BlueH = 17.f;
            TimingP.HudBox(BlueX, BlueY, BlueW, BlueH, RaceHud::FiaBlue, 2);
            TimingP.HudText(BlueX + BlueW * 0.5f, BlueY + 12.5f, TEXT("BLUE"),
                10.5f, RaceHud::Primary, 0, "Bold", false, 3, BlueW - 4.f, 9.f);
        }

        // HUD 2.1 (B2.1) + HUD 2.2B: Explicit S1/S2/S3 DELTA micro-caption (11 px Bold, min 10 px, cap 104).
        TimingP.HudText(TX + TW - 16.f, TY + 62.f, FormatTimingSectorDeltaLabel(Sector),
            MicroFontHud::SectorDeltaLabelEm, RaceHud::Secondary, 1, "Bold", false, 2,
            MicroFontHud::SectorDeltaLabelMaxW, MicroFontHud::SectorDeltaLabelMinEm);

        if (!Data.Delta.IsSet() || bLapDirty || bGridHold)
        {
            TimingP.HudText(TX + TW - 16.f, TY + 91.f, TEXT("\u2014"), 24.f, RaceHud::Secondary, 1, "Bold", false, 2, 104.f, 18.f);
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
            const C DeltaCol = bSlower ? RaceHud::Caution : RaceHud::Positive;
            TimingP.HudText(TX + TW - 16.f, TY + 91.f, DeltaStr, 24.f, DeltaCol, 1, "Bold", true, 2, 104.f, 18.f);
        }

        // Row 3 Footer (y=136..168, baseline y=158): BEST, best lap time, and penalty / NEXT LAP INVALID / persistent TL X/3.
        const TourHudLayout::FTourTimingRow3Layout Row3 = TourHudLayout::ComputeTimingRow3Layout(
            DisplayPenaltyS, bQualifyingMode, bNextLapInvalid, DisplayTrackLimitWarnings);
        TimingP.HudText(Row3.BestLabelRect.X, FooterY + 22.f, TourHudLayout::BestLapLabel(),
            15.f, RaceHud::Secondary, -1, "Bold", false, 2, Row3.BestLabelRect.W, 11.f);
        const FString BestStr = (Lap.Best > 0.) ? Clock(Lap.Best) : FString(TEXT("\u2014"));
        TimingP.HudText(Row3.BestValueRect.X, FooterY + 22.f, BestStr,
            16.5f, RaceHud::Primary, -1, "Bold", true, 2, Row3.BestValueRect.W, 12.f);

        if (Row3.bShowPenalty && Row3.RightBadgeRect.bVisible)
        {
            const FTourHudRect& PR = Row3.RightBadgeRect;
            TimingP.HudBox(PR.X, PR.Y, PR.W, PR.H, ScaleAlpha(RaceHud::Caution, 0.18f), 2);
            TimingP.HudBox(PR.X, PR.Y, 3.f, PR.H, RaceHud::Caution, 3);
            TimingP.HudText(PR.X + PR.W - 6.f, FooterY + 22.f, Row3.RightBadgeText,
                14.f, RaceHud::Caution, 1, "Bold", true, 4, PR.W - 12.f, 10.f);
        }
        else if (Row3.bShowNextLapInvalid && Row3.RightBadgeRect.bVisible)
        {
            const FTourHudRect& NR = Row3.RightBadgeRect;
            TimingP.HudBox(NR.X, NR.Y, NR.W, NR.H, ScaleAlpha(RaceHud::Caution, 0.16f), 2);
            TimingP.HudBox(NR.X, NR.Y, 3.f, NR.H, RaceHud::Caution, 3);
            TimingP.HudText(NR.X + NR.W * 0.5f + 1.5f, FooterY + 21.f, Row3.RightBadgeText,
                12.f, RaceHud::Caution, 0, "Bold", false, 4, NR.W - 10.f, 9.f);
        }
        else if (Row3.bShowTrackLimitStrikes && Row3.RightBadgeRect.bVisible)
        {
            const FTourHudRect& TR = Row3.RightBadgeRect;
            if (Row3.bFinalStrikeWarning)
            {
                // 3/3 Final Warning: Black-and-White FIA edge split accent + high-contrast amber readout.
                TimingP.HudBox(TR.X, TR.Y, TR.W, TR.H, ScaleAlpha(RaceHud::Caution, 0.20f), 2);
                TimingP.HudBox(TR.X, TR.Y, 4.f, TR.H * 0.5f, RaceHud::Primary, 3);
                TimingP.HudBox(TR.X, TR.Y + TR.H * 0.5f, 4.f, TR.H * 0.5f, RaceHud::Socket, 3);
                TimingP.HudText(TR.X + TR.W - 6.f, FooterY + 21.5f, Row3.RightBadgeText,
                    13.f, RaceHud::Primary, 1, "Bold", true, 4, TR.W - 12.f, 9.5f);
            }
            else
            {
                TimingP.HudBox(TR.X, TR.Y, TR.W, TR.H, ScaleAlpha(RaceHud::Caution, 0.14f), 2);
                TimingP.HudBox(TR.X, TR.Y, 3.f, TR.H, RaceHud::Caution, 3);
                TimingP.HudText(TR.X + TR.W - 6.f, FooterY + 21.5f, Row3.RightBadgeText,
                    13.f, RaceHud::Caution, 1, "Bold", true, 4, TR.W - 12.f, 9.5f);
            }
        }
    }

    // Preserve Start-Lights, Results Overlay, and active Finish Choreography suppression for the top-center banner slot.
    // Note: when Car.IsFinishSequenceActive() or QualifyingPb / Spectate Leader Finished is active,
    // DrawFinishOverlays() owns the top-center banner slot independently of DrivingHudAlpha.
    const bool bStartLightsVisible = TourHudLayout::ComputeStartLightsRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Car.GetStartSequence().Phase, Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect).bVisible;
    if (Car.IsRaceResultsOpen() || bStartLightsVisible
        || Car.IsFinishSequenceActive()
        || Car.GetQualifyingPbBanner().bActive
        || Car.GetFinishPresentation().bLeaderFinishedBannerActive)
    {
        return;
    }

    // Top-Center anchor for Continuous Full-Lap Delta Bar & Priority Banner.
    const FPanel TopCenterP = WithHudAnchor(EHudAnchor::TopCenter);

    // =========================================================================
    // HUD & UI 2.0 Wave 1: Continuous Full-Lap Bidirectional Delta Bar
    //   280 x 16 numeric header (820, 28) + 280 x 22 bar (820, 44) -> Y = 28..66
    //   Strictly 4 px clear above Alert Banner (Y = 70), left red / right green,
    //   -1.0s .. +1.0s saturation, 100% English-only.
    //   Hidden in GTWC Spectate Broadcast mode to keep TopCenter clean.
    // =========================================================================
    bool bBroadcastModeActive = Car.IsSpectatorSession() && IsSpectateBroadcastHudEnabled();
#if WITH_DEV_AUTOMATION_TESTS
    {
        FString BcPreview;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), BcPreview, false)
            && (BcPreview.Equals(TEXT("broadcast"), ESearchCase::IgnoreCase)
                || BcPreview.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase)
                || BcPreview.Equals(TEXT("broadcast_wet"), ESearchCase::IgnoreCase)
                || BcPreview.Equals(TEXT("broadcast_ev"), ESearchCase::IgnoreCase)
                || BcPreview.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase)
                || BcPreview.Equals(TEXT("hud22_ev"), ESearchCase::IgnoreCase)))
        {
            bBroadcastModeActive = true;
        }
    }
#endif
    if (!bBroadcastModeActive)
    {
        FContinuousDeltaSnapshot DeltaSnap = GetContinuousDeltaSnapshot(Data);
        bool bDeltaLapValid = Lap.bValid;
        bool bDeltaGridHold = bGridHold;
#if WITH_DEV_AUTOMATION_TESTS
        {
            FString DeltaPreviewMode;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), DeltaPreviewMode, false))
            {
                if (DeltaPreviewMode.Equals(TEXT("delta"), ESearchCase::IgnoreCase)
                    || DeltaPreviewMode.Equals(TEXT("delta_fast"), ESearchCase::IgnoreCase)
                    || DeltaPreviewMode.Equals(TEXT("hud22b_dry_gt3"), ESearchCase::IgnoreCase))
                {
                    DeltaSnap.bHasReference = true;
                    DeltaSnap.bDeltaValid = true;
                    DeltaSnap.ReferenceLapS = 118.660;
                    DeltaSnap.FullLapDeltaS = -0.420;
                    DeltaSnap.PredictedLapS = 118.240;
                    bDeltaLapValid = true;
                    bDeltaGridHold = false;
                }
                else if (DeltaPreviewMode.Equals(TEXT("delta_slow"), ESearchCase::IgnoreCase))
                {
                    DeltaSnap.bHasReference = true;
                    DeltaSnap.bDeltaValid = true;
                    DeltaSnap.ReferenceLapS = 118.660;
                    DeltaSnap.FullLapDeltaS = 0.560;
                    DeltaSnap.PredictedLapS = 119.220;
                    bDeltaLapValid = true;
                    bDeltaGridHold = false;
                }
            }
        }
#endif
        const FDeltaBarView DeltaV = EvaluateDeltaBarView(
            DeltaSnap,
            Car.Settings.bHud,
            bDeltaLapValid,
            bDeltaGridHold,
            bStartLightsVisible,
            Car.IsTrackRecoveryPromptVisible(),
            Car.IsInMenu(),
            Car.IsSettingsOpen(),
            Car.bInspect,
            Car.IsRaceResultsOpen());
        if (DeltaV.bVisible)
        {
            const float HX = DeltaBarHud::HeaderDesignX; // 820.f
            const float HY = DeltaBarHud::HeaderDesignY; // 28.f
            const float HW = DeltaBarHud::HeaderDesignW; // 280.f
            const float HH = DeltaBarHud::HeaderDesignH; // 16.f
            const float BX = DeltaBarHud::BarDesignX;    // 820.f
            const float BY = DeltaBarHud::BarDesignY;    // 44.f
            const float BW = DeltaBarHud::BarDesignW;    // 280.f
            const float BH = DeltaBarHud::BarDesignH;    // 22.f

            // Compact top readout cap: DELTA | signed continuous delta | PRED M:SS.ss
            TopCenterP.HudBox(HX, HY, HW, HH, RaceHud::Header, 0);
            TopCenterP.HudRuleH(HX, HY, HW, RaceHud::Rule, 1);
            TopCenterP.HudRuleV(HX, HY, HH + BH, RaceHud::Rule, 1);
            TopCenterP.HudRuleV(HX + HW - 1.f, HY, HH + BH, RaceHud::Rule, 1);
            TopCenterP.HudText(HX + 8.f, HY + 12.f, DeltaV.LabelText,
                MicroFontHud::DeltaLabelEm, RaceHud::Secondary, -1, "Bold", false, 2,
                MicroFontHud::DeltaLabelMaxW, MicroFontHud::DeltaLabelMinEm);
            TopCenterP.HudText(HX + HW * 0.5f - 10.f, HY + 12.5f, DeltaV.DeltaText, 13.f, DeltaV.DeltaTextColor, 0, "Bold", true, 2, 84.f, 10.f);
            TopCenterP.HudText(HX + HW - 8.f, HY + 12.f, DeltaV.PredText,
                MicroFontHud::PredLabelEm, RaceHud::Secondary, 1, "Bold", true, 2,
                MicroFontHud::PredLabelMaxW, MicroFontHud::PredLabelMinEm);

            // Exact 280 x 22 bidirectional bar body (left red = slower, right green = faster, -1.0s..+1.0s).
            TopCenterP.HudBox(BX, BY, BW, BH, RaceHud::Surface, 0);
            TopCenterP.HudRuleH(BX, BY + BH - 1.f, BW, RaceHud::Rule, 1);

            const float TrackX = BX + 4.f;
            const float TrackY = BY + 4.f;
            const float TrackW = BW - 8.f; // 272.f
            const float TrackH = BH - 8.f; // 14.f
            const float MidX = BX + BW * 0.5f; // 960.f
            const float HalfTrackW = TrackW * 0.5f; // 136.f

            TopCenterP.HudBox(TrackX, TrackY, TrackW, TrackH, RaceHud::Socket, 1);
            // Subtle +/-0.5 s quarter ticks inside track socket.
            TopCenterP.HudBox(MidX - HalfTrackW * 0.5f, TrackY + 2.f, 1.f, TrackH - 4.f, ScaleAlpha(RaceHud::Rule, 0.7f), 2);
            TopCenterP.HudBox(MidX + HalfTrackW * 0.5f, TrackY + 2.f, 1.f, TrackH - 4.f, ScaleAlpha(RaceHud::Rule, 0.7f), 2);

            const float FillW = HalfTrackW * FMath::Abs(DeltaV.SignedBarNorm);
            if (FillW > 0.75f)
            {
                if (DeltaV.SignedBarNorm > 0.f)
                {
                    // Faster (-delta): grows rightward in green (#91CE73).
                    TopCenterP.HudBox(MidX + 1.f, TrackY + 1.f, FMath::Max(1.f, FillW - 1.f), TrackH - 2.f, RaceHud::Positive, 2);
                }
                else
                {
                    // Slower (+delta): grows leftward in red (#FF6858).
                    TopCenterP.HudBox(MidX - FillW, TrackY + 1.f, FMath::Max(1.f, FillW - 1.f), TrackH - 2.f, RaceHud::Critical, 2);
                }
            }
            // Crisp 2 px center zero tick.
            TopCenterP.HudBox(MidX - 1.f, TrackY - 1.f, 2.f, TrackH + 2.f, RaceHud::Primary, 3);
        }
    }

    auto SplitBannerHeadline = [](const FString& FullText, FString& OutMain, FString& OutCount)
    {
        int32 SepIdx = INDEX_NONE;
        if (FullText.FindChar(TEXT('\u00B7'), SepIdx))
        {
            OutMain = FullText.Left(SepIdx).TrimEnd();
            OutCount = FullText.Mid(SepIdx + 1).TrimStart();
        }
        else
        {
            OutMain = FullText;
            OutCount.Reset();
        }
    };

    // =========================================================================
    // Upper-Center 1.8 s Checkered Flag Finish Banner (770, 70, 380 x 56 nominal)
    // =========================================================================
    if (bCheckeredBanner)
    {
        const bool bSpectate = Car.IsSpectatorSession();
        const FString FullBanner = TourHudLayout::FormatCheckeredBannerText(bSpectate, CheckeredRank);
        FString MainText, RightTag;
        SplitBannerHeadline(FullBanner, MainText, RightTag);

        constexpr float BannerEm = 22.f;
        FHudFontMetricsEntry& BannerFontEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, BannerEm, FName("Bold"));
        const float MainW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, BannerFontEntry, FStringView(MainText)).X) / K;
        const float RightW = RightTag.IsEmpty() ? 0.f : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, BannerFontEntry, FStringView(RightTag)).X) / K);
        // Flag (32 px) + paddings (20 + 18 + 20 + 20) = 110 px.
        const float PillW = FMath::Clamp(MainW + RightW + 124.f,
            TourHudLayout::CheckeredBannerDesignW, TourHudLayout::AlertDesignMaxW);
        const float BX = 960.f - PillW * 0.5f;
        const float BY = TourHudLayout::CheckeredBannerDesignY; // 70.f
        const float BH = TourHudLayout::CheckeredBannerDesignH; // 56.f
        const bool bWinHighlight = !bSpectate && (CheckeredRank <= 1);
        const C CountCol = bWinHighlight ? RaceHud::FocusAmber : RaceHud::Primary;

        // P1.2-C: Dynamically sized banner with MaxWidthDesign-clamped text; redundant FScopedClip pruned.
        HudBox(BX, BY, PillW, BH, RaceHud::Surface, 0);

        // Crisp 4x3 black-and-white checkered flag silhouette (32 x 26 at +20, +15).
        const float Fx = BX + 20.f;
        const float Fy = BY + 15.f;
        const float Fw = 32.f;
        const float Fh = 26.f;
        constexpr int32 Cols = 4;
        constexpr int32 Rows = 3;
        const float CellW = Fw / float(Cols);
        const float CellH = Fh / float(Rows);
        for (int32 R = 0; R < Rows; ++R)
        {
            for (int32 Col = 0; Col < Cols; ++Col)
            {
                const bool bWhite = ((R + Col) % 2) == 0;
                HudBox(Fx + float(Col) * CellW, Fy + float(R) * CellH, CellW + 0.25f, CellH + 0.25f,
                    bWhite ? RaceHud::Primary : RaceHud::Socket, 2);
            }
        }
        HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 3);
        HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 3);
        HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 3);
        HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 3);

        // Smooth 2 px bottom countdown bar across the 1.8 s finish window.
        const float RemainFrac = FMath::Clamp(1.f - float(CheckeredElapsedS / FMath::Max(0.1, TourRace::CheckeredBannerDurationS)), 0.f, 1.f);
        HudBox(BX, BY + BH - 2.f, PillW, 2.f, RaceHud::Rule, 2);
        if (RemainFrac > 0.01f)
        {
            HudBox(BX + PillW * 0.5f * (1.f - RemainFrac), BY + BH - 2.f, PillW * RemainFrac, 2.f, CountCol, 3);
        }

        if (RightTag.IsEmpty())
        {
            HudText(BX + 70.f, BY + 36.f, MainText, BannerEm, RaceHud::Primary, -1, "Bold", false, 3, PillW - 90.f, 14.f);
        }
        else
        {
            HudText(BX + 70.f, BY + 36.f, MainText, BannerEm, RaceHud::Primary, -1, "Bold", false, 3, PillW - 148.f, 14.f);
            HudText(BX + PillW - 20.f, BY + 36.f, RightTag, BannerEm, CountCol, 1, "Bold", true, 3, 92.f, 14.f);
        }
        return;
    }

    // =========================================================================
    // Top-Center Single Priority Banner (770, 70, 380 x 56 nominal; symmetrical expansion)
    // =========================================================================
    if (Alert.Kind != ETourHudAlertKind::None)
    {
        using TourCircuitSignals::EFiaFlagState;
        const bool bHasFiaFlagIcon = (Alert.FiaFlagIcon == EFiaFlagState::Yellow
            || Alert.FiaFlagIcon == EFiaFlagState::DoubleYellow
            || Alert.FiaFlagIcon == EFiaFlagState::Blue
            || Alert.FiaFlagIcon == EFiaFlagState::SurfaceSlippery
            || Alert.FiaFlagIcon == EFiaFlagState::Green);
        const bool bHasFlagIcon = Alert.bBlackWhiteFlag || bHasFiaFlagIcon;

        FString MainText, RightCount;
        SplitBannerHeadline(Alert.Text, MainText, RightCount);

        constexpr float AlertEm = 22.f;
        FHudFontMetricsEntry& AlertFontEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, AlertEm, FName("Bold"));
        const float MainW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, AlertFontEntry, FStringView(MainText)).X) / K;
        const float CountW = RightCount.IsEmpty() ? 0.f : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, AlertFontEntry, FStringView(RightCount)).X) / K);
        const float ExtraPad = bHasFlagIcon ? 124.f : (RightCount.IsEmpty() ? 56.f : 80.f);
        const float PillW = FMath::Clamp(MainW + CountW + ExtraPad,
            TourHudLayout::AlertDesignW, TourHudLayout::AlertDesignMaxW);
        const float PillX = 960.f - PillW * 0.5f;
        const float PillY = TourHudLayout::AlertDesignY; // 70.f
        const float PillH = TourHudLayout::AlertDesignH; // 56.f

        // Item 281 charcoal surface (#151517) + crisp 1 px #414144 perimeter rule.
        HudBox(PillX, PillY, PillW, PillH, RaceHud::Surface, 0);
        HudRuleH(PillX, PillY, PillW, RaceHud::Rule, 1);
        HudRuleH(PillX, PillY + PillH - 1.f, PillW, RaceHud::Rule, 1);
        HudRuleV(PillX, PillY, PillH, RaceHud::Rule, 1);
        HudRuleV(PillX + PillW - 1.f, PillY, PillH, RaceHud::Rule, 1);

        const float SafeBlink01 = FMath::IsFinite(Alert.BlinkPhase01)
            ? FMath::Clamp(Alert.BlinkPhase01, 0.f, 1.f)
            : TourCircuitSignals::FConfig::BlinkHighValue;
        const float YellowPulseAlpha = FMath::Clamp(
            SafeBlink01, LiveSignalHud::YellowPulseMinAlpha, LiveSignalHud::YellowPulseMaxAlpha);
        const bool bPulseYellow = (Alert.FiaFlagIcon == EFiaFlagState::Yellow
            || Alert.FiaFlagIcon == EFiaFlagState::DoubleYellow);

        C AccentCol = RaceHud::Caution;
        C HeadlineCol = RaceHud::Primary;
        C CountCol = RaceHud::Caution;
        switch (Alert.Tone)
        {
            case ETourHudAlertTone::Critical:
                AccentCol = RaceHud::Critical;
                HeadlineCol = RaceHud::Critical;
                CountCol = RaceHud::Critical;
                break;
            case ETourHudAlertTone::Lime:
                // Final Lap uses unified Focus Amber accent (zero neon lime).
                AccentCol = RaceHud::FocusAmber;
                HeadlineCol = RaceHud::FocusAmber;
                CountCol = RaceHud::FocusAmber;
                break;
            case ETourHudAlertTone::Neutral:
                AccentCol = RaceHud::Secondary;
                HeadlineCol = RaceHud::Primary;
                CountCol = RaceHud::Secondary;
                break;
            case ETourHudAlertTone::FiaYellow:
                AccentCol = bPulseYellow ? ScaleAlpha(RaceHud::FiaYellow, YellowPulseAlpha) : RaceHud::FiaYellow;
                HeadlineCol = (Alert.Kind == ETourHudAlertKind::SlipperySurface) ? RaceHud::Primary : RaceHud::FiaYellow;
                CountCol = RaceHud::FiaYellow;
                break;
            case ETourHudAlertTone::FiaBlue:
                AccentCol = RaceHud::FiaBlue;
                HeadlineCol = RaceHud::Primary;
                CountCol = RaceHud::FiaBlue;
                break;
            case ETourHudAlertTone::FiaGreen:
                AccentCol = RaceHud::FiaGreen;
                HeadlineCol = RaceHud::Primary;
                CountCol = RaceHud::FiaGreen;
                break;
            case ETourHudAlertTone::FiaPurple:
                AccentCol = RaceHud::FastestPurple;
                HeadlineCol = RaceHud::FastestPurple;
                CountCol = RaceHud::Primary;
                break;
            case ETourHudAlertTone::Caution:
            default:
                AccentCol = RaceHud::Caution;
                HeadlineCol = RaceHud::Primary;
                CountCol = RaceHud::Caution;
                break;
        }

        if (bHasFlagIcon)
        {
            const float Fx = PillX + LiveSignalHud::FlagIconOffsetDesignX; // +20.f
            const float Fy = PillY + LiveSignalHud::FlagIconOffsetDesignY; // +15.f
            const float Fw = LiveSignalHud::FlagIconDesignW;               // 32.f
            const float Fh = LiveSignalHud::FlagIconDesignH;               // 26.f

            if (Alert.bBlackWhiteFlag)
            {
                // FIA Diagonal Black-and-White Flag silhouette (32 x 26 at +20, +15) with #878787 outline.
                HudBox(Fx, Fy, Fw, Fh, RaceHud::Socket, 2);
                constexpr int32 Slices = 13;
                const float SliceH = Fh / float(Slices);
                for (int32 S = 0; S < Slices; ++S)
                {
                    const float WhiteW = Fw * (1.f - (float(S) + 0.5f) / float(Slices));
                    if (WhiteW > 0.5f)
                    {
                        HudBox(Fx, Fy + float(S) * SliceH, WhiteW, SliceH + 0.25f, RaceHud::Primary, 3);
                    }
                }
                HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 4);
                HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 4);
                HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 4);
                HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 4);
            }
            else
            {
                // Left FIA accent bar (4 px) + existing 32x26 vector FIA flag icon (0 new floating boxes).
                HudBox(PillX, PillY, 4.f, PillH, AccentCol, 2);

                switch (Alert.FiaFlagIcon)
                {
                    case EFiaFlagState::Yellow:
                    {
                        HudBox(Fx, Fy, Fw, Fh, RaceHud::Socket, 2);
                        HudBox(Fx, Fy, Fw, Fh, ScaleAlpha(RaceHud::FiaYellow, YellowPulseAlpha), 3);
                        HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 4);
                        HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 4);
                        break;
                    }
                    case EFiaFlagState::DoubleYellow:
                    {
                        // Two distinct overlapping FIA yellow flags strictly contained in [Fx..Fx+32, Fy..Fy+26].
                        const C PulsedYellow = ScaleAlpha(RaceHud::FiaYellow, YellowPulseAlpha);
                        constexpr float SubW = 23.f;
                        constexpr float SubH = 19.f;
                        const float BackX = Fx + (Fw - SubW); // +9.f
                        const float BackY = Fy + (Fh - SubH); // +7.f

                        // Back/lower-right yellow flag
                        HudBox(BackX, BackY, SubW, SubH, RaceHud::Socket, 2);
                        HudBox(BackX, BackY, SubW, SubH, PulsedYellow, 3);
                        HudRuleH(BackX, BackY, SubW, RaceHud::NeutralBar, 3);
                        HudRuleH(BackX, BackY + SubH - 1.f, SubW, RaceHud::NeutralBar, 3);
                        HudRuleV(BackX, BackY, SubH, RaceHud::NeutralBar, 3);
                        HudRuleV(BackX + SubW - 1.f, BackY, SubH, RaceHud::NeutralBar, 3);

                        // 2 px dark separation shadow behind front flag
                        HudBox(Fx + SubW, Fy + 1.f, 2.f, SubH, RaceHud::Socket, 4);
                        HudBox(Fx + 1.f, Fy + SubH, SubW + 1.f, 2.f, RaceHud::Socket, 4);

                        // Front/upper-left yellow flag
                        HudBox(Fx, Fy, SubW, SubH, RaceHud::Socket, 4);
                        HudBox(Fx, Fy, SubW, SubH, PulsedYellow, 5);
                        HudRuleH(Fx, Fy, SubW, RaceHud::NeutralBar, 6);
                        HudRuleH(Fx, Fy + SubH - 1.f, SubW, RaceHud::NeutralBar, 6);
                        HudRuleV(Fx, Fy, SubH, RaceHud::NeutralBar, 6);
                        HudRuleV(Fx + SubW - 1.f, Fy, SubH, RaceHud::NeutralBar, 6);
                        break;
                    }
                    case EFiaFlagState::Blue:
                    {
                        HudBox(Fx, Fy, Fw, Fh, RaceHud::FiaBlue, 2);
                        HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 4);
                        HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 4);
                        break;
                    }
                    case EFiaFlagState::SurfaceSlippery:
                    {
                        // Authentic FIA Appendix H alternating yellow/red vertical stripes (5 stripes summing to 32 px).
                        static constexpr float StripeW[5] = {6.f, 7.f, 6.f, 7.f, 6.f};
                        float CursorX = Fx;
                        for (int32 S = 0; S < 5; ++S)
                        {
                            const C StripeCol = ((S % 2) == 0) ? RaceHud::FiaYellow : RaceHud::FiaRed;
                            HudBox(CursorX, Fy, StripeW[S], Fh, StripeCol, 2);
                            CursorX += StripeW[S];
                        }
                        HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 4);
                        HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 4);
                        break;
                    }
                    case EFiaFlagState::Green:
                    {
                        HudBox(Fx, Fy, Fw, Fh, RaceHud::FiaGreen, 2);
                        HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 4);
                        HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 4);
                        HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 4);
                        break;
                    }
                    default:
                        break;
                }
            }

            if (RightCount.IsEmpty())
            {
                HudText(PillX + 70.f, PillY + 36.f, MainText, AlertEm, HeadlineCol, -1, "Bold", true, 3, PillW - 90.f, 14.f);
            }
            else
            {
                HudText(PillX + 70.f, PillY + 36.f, MainText, AlertEm, HeadlineCol, -1, "Bold", true, 3, PillW - 154.f, 14.f);
                HudText(PillX + PillW - 20.f, PillY + 36.f, RightCount, AlertEm, CountCol, 1, "Bold", true, 3, 96.f, 14.f);
            }
        }
        else
        {
            HudBox(PillX, PillY, 4.f, PillH, AccentCol, 2);
            if (RightCount.IsEmpty())
            {
                HudText(960.f, PillY + 36.f, MainText, AlertEm, HeadlineCol, 0, "Bold", true, 3, PillW - 36.f, 14.f);
            }
            else
            {
                HudText(PillX + 24.f, PillY + 36.f, MainText, AlertEm, HeadlineCol, -1, "Bold", true, 3, PillW - 128.f, 14.f);
                HudText(PillX + PillW - 20.f, PillY + 36.f, RightCount, AlertEm, CountCol, 1, "Bold", true, 3, 108.f, 14.f);
            }
        }
    }

    // Subtle Recover-to-Track prompt shown ONLY after genuine continuous off-track / overturned dwell.
    if (Car.IsTrackRecoveryPromptVisible() && Car.IsManualDrive() && (View == &Car)
        && !Car.IsPauseMenuOpen() && !Car.IsSettingsOpen() && !Car.IsStartHoldActive() && !Car.bInspect)
    {
        const float HintW = 288.f;
        const float HintH = 36.f;
        const float HintX = 960.f - HintW * 0.5f;
        const float HintY = (Alert.Kind != ETourHudAlertKind::None)
            ? (TourHudLayout::AlertDesignY + TourHudLayout::AlertDesignH + 8.f)
            : TourHudLayout::AlertDesignY;
        // P1.2-C: Fixed-width recovery prompt; redundant FScopedClip pruned.
        HudBox(HintX, HintY, HintW, HintH, RaceHud::Surface, 0);
        HudBox(HintX, HintY, 3.f, HintH, RaceHud::FocusAmber, 1);

        const TourInput::FPromptItem RecoverItem{
            TourInput::IsGamepad() ? ETourGlyph::PadY : ETourGlyph::KeyR,
            ETourGlyph::Count,
            TourHudLayout::RecoverToTrackActionLabel(),
            false
        };
        TourInput::DrawPromptStripSlate(
            *this,
            MakeArrayView(&RecoverItem, 1),
            (HintX + 12.f) * K,
            (HintY + HintH * 0.5f) * K,
            (HintW - 20.f) * K,
            RaceHud::Primary,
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
    constexpr float OX = TourHudLayout::StripDesignX; // 500.f
    constexpr float OY = TourHudLayout::StripDesignY; // 904.f
    constexpr float SW = TourHudLayout::StripDesignW; // 920.f
    constexpr float SH = TourHudLayout::StripDesignH; // 152.f

    FTourTelemetry StripPreviewTel;
    const FTourTelemetry* StripDataPtr = &View->Instruments;
    float PreviewBrakeOverride = -1.f;
    float PreviewThrottleOverride = -1.f;
    bool bPreviewPedalOverride = false;
#if WITH_DEV_AUTOMATION_TESTS
    {
        FString PreviewMode;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false) && !PreviewMode.IsEmpty())
        {
            if (PreviewMode.Equals(TEXT("hud22b_brakecue_red"), ESearchCase::IgnoreCase))
            {
                StripPreviewTel = View->Instruments;
                StripPreviewTel.bHasValidSample = true;
                StripPreviewTel.SampleStaleS = 0.0;
                StripPreviewTel.BrakeDiscFrontC = 632.0;
                StripPreviewTel.BrakeDiscRearC = 514.0;
                StripPreviewTel.bBrakeDiscFrontValid = true;
                StripPreviewTel.bBrakeDiscRearValid = true;
                StripPreviewTel.UpdateBrakeHeatHysteresis(false);
                const double HotTemps[4] = {107.0, 115.0, 94.0, 96.0};
                const double HotUsage[4] = {0.90, 0.96, 0.58, 0.62};
                for (int32 W = 0; W < 4; ++W)
                {
                    StripPreviewTel.Tires[W].Usage = HotUsage[W];
                    StripPreviewTel.Tires[W].bUsageValid = true;
                    StripPreviewTel.TireDisplay[W].bThermalValid = true;
                    StripPreviewTel.TireDisplay[W].TempInnerC = HotTemps[W] + 4.0;
                    StripPreviewTel.TireDisplay[W].TempMidC = HotTemps[W];
                    StripPreviewTel.TireDisplay[W].TempOuterC = HotTemps[W] - 3.0;
                    StripPreviewTel.TireDisplay[W].DisplayTempC = HotTemps[W];
                    StripPreviewTel.TireDisplay[W].DisplayTempIntC = FMath::RoundToInt32(HotTemps[W]);
                }
                StripDataPtr = &StripPreviewTel;
            }
            else if (PreviewMode.Equals(TEXT("hud22b_wet_aqua"), ESearchCase::IgnoreCase))
            {
                StripPreviewTel = View->Instruments;
                StripPreviewTel.bHasValidSample = true;
                StripPreviewTel.SampleStaleS = 0.0;
                const double WetHydro[4] = {0.27, 0.15, 0.03, 0.08};
                const double WetUsage[4] = {0.64, 0.56, 0.42, 0.38};
                const double WetTemps[4] = {68.0, 64.0, 73.0, 71.0};
                for (int32 W = 0; W < 4; ++W)
                {
                    StripPreviewTel.Tires[W].Usage = WetUsage[W];
                    StripPreviewTel.Tires[W].bUsageValid = true;
                    StripPreviewTel.Tires[W].Load = (W < 2) ? 1.05 : 0.95;
                    StripPreviewTel.TireDisplay[W].bThermalValid = true;
                    StripPreviewTel.TireDisplay[W].bThreeZone = true;
                    StripPreviewTel.TireDisplay[W].TempInnerC = WetTemps[W] + 2.0;
                    StripPreviewTel.TireDisplay[W].TempMidC = WetTemps[W];
                    StripPreviewTel.TireDisplay[W].TempOuterC = WetTemps[W] - 2.0;
                    StripPreviewTel.TireDisplay[W].DisplayTempC = WetTemps[W];
                    StripPreviewTel.TireDisplay[W].DisplayTempIntC = FMath::RoundToInt32(WetTemps[W]);
                    StripPreviewTel.TireDisplay[W].HydroplaneFactor = WetHydro[W];
                    StripPreviewTel.TireDisplay[W].bHydroplaneValid = true;
                }
                StripPreviewTel.bHudAccelInit = true;
                StripPreviewTel.HudLatG = -0.36;
                StripPreviewTel.HudLongG = 0.38;
                StripPreviewTel.Tc1Level = 0.40;
                StripPreviewTel.bTcActive = true;
                StripPreviewTel.TcState = ETourAidState::Active;
                StripPreviewTel.bTcBarActive = true;
                StripPreviewTel.EffectiveThrottleRatio = 0.46;
                PreviewBrakeOverride = 0.0f;
                PreviewThrottleOverride = 0.82f;
                bPreviewPedalOverride = true;
                StripDataPtr = &StripPreviewTel;
            }
        }
    }
#endif
    const auto& Data = *StripDataPtr;
    const bool bIsGT3 = View->IsGT3();
    const bool bStale = Data.IsStale();
    const double Redline = (Data.RedlineRpm > 100.) ? Data.RedlineRpm : FMath::Max(100., Data.DisplayRedline);

    // Evaluate assists and CuePhase BEFORE painting the strip background (instant same-frame state switch).
    // Suppress BRAKE cue immediately once finish crossing sequence activates (Owner Hard Rule).
    const FAssistTelemetryView Assists = EvaluateAssistTelemetryView(Data, bIsGT3);
    const FBottomHudV4View HudV4 = EvaluateBottomHudV4View(
        Data, View->Vehicle().Model, bIsGT3,
        Car.bShowCue, Car.bWrongWay, Car.IsManualDrive(), (View == &Car),
        Car.Cue, View->Speed, View->BrakeInput,
        View->TireState.Profile.WheelRadiusM, View->TireState.Profile.FinalDrive,
        View->TireState.Profile.GearRatios, Redline, Assists,
        Car.IsFinishSequenceActive());

    const TourHudLayout::FTourHudV4Palette Pal = TourHudLayout::GetHudV4Palette();

    // =========================================================================
    // 1. Unified 920 x 152 Opaque State Fill (500, 904) & Vertical Wing Rules
    //    (Square edges, zero glow/gradients/blur, instant same-frame state switch.)
    // =========================================================================
    {
    // P1.2-C: Fixed-width 920x152 instrument strip with bounded geometry/text; redundant FScopedClip pruned.
    HudBox(OX, OY, SW, SH, HudV4.BackgroundColor, 0);

    // Vertical 1 px divider rules at local x=232 and x=688, y=12..140 (height 128).
    HudRuleV(OX + 232.f, OY + 12.f, 128.f, Pal.RuleTrack, 1);
    HudRuleV(OX + 688.f, OY + 12.f, 128.f, Pal.RuleTrack, 1);

    // =========================================================================
    // 2. Left Wing — Four Live Thermal & Load Tyre Cells (0..232)
    //    + Item 503 Compact Damage / Auto-Repair Status Chip & Per-Corner Alerts
    // =========================================================================
    FTourTelemetry DamagePreviewTel;
    const FTourTelemetry* DamageSourcePtr = &Data;
#if WITH_DEV_AUTOMATION_TESTS
    {
        FString PreviewMode;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false) && !PreviewMode.IsEmpty())
        {
            if (PreviewMode.Equals(TEXT("damage"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("wind_damage"), ESearchCase::IgnoreCase))
            {
                DamagePreviewTel = Data;
                DamagePreviewTel.bHasValidSample = true;
                DamagePreviewTel.SampleStaleS = 0.0;
                DamagePreviewTel.TireDisplay[0].bDamaged = true;
                DamagePreviewTel.Damage.Mode = uint8(ETourDamageMode::Realistic);
                DamagePreviewTel.Damage.FrontAero = 0.55f;
                DamagePreviewTel.Damage.CornerSusp[0] = 0.62f;
                DamagePreviewTel.Damage.bAnyDamaged = true;
                DamagePreviewTel.Damage.bRecovering = false;
                DamageSourcePtr = &DamagePreviewTel;
            }
            else if (PreviewMode.Equals(TEXT("repair"), ESearchCase::IgnoreCase))
            {
                DamagePreviewTel = Data;
                DamagePreviewTel.bHasValidSample = true;
                DamagePreviewTel.SampleStaleS = 0.0;
                DamagePreviewTel.TireDisplay[0].bDamaged = true;
                DamagePreviewTel.TireDisplay[1].bDamaged = true;
                DamagePreviewTel.Damage.Mode = uint8(ETourDamageMode::Light);
                DamagePreviewTel.Damage.FrontAero = 0.30f;
                DamagePreviewTel.Damage.CornerSusp[0] = 0.35f;
                DamagePreviewTel.Damage.CornerSusp[1] = 0.25f;
                DamagePreviewTel.Damage.bAnyDamaged = true;
                DamagePreviewTel.Damage.bRecovering = true;
                DamageSourcePtr = &DamagePreviewTel;
            }
        }
    }
#endif
    const FDamageHudView DmgView = EvaluateDamageHudView(*DamageSourcePtr);
    if (DmgView.bVisible && DmgView.ChipRectDesign.bVisible)
    {
        constexpr float DX = DamageHud::ChipDesignX;      // 518.f
        constexpr float DY = DamageHud::ChipDesignY;      // 905.f
        constexpr float DW = DamageHud::ChipDesignW;      // 190.f
        constexpr float DH = DamageHud::ChipDesignH;      // 16.f
        constexpr float PillW = DamageHud::TagPillDesignW;// 54.f

        HudBox(DX, DY, PillW, DH, DmgView.TagFillColor, 1);
        HudBox(DX, DY, 2.f, DH, DmgView.AccentColor, 2);
        HudText(DX + PillW * 0.5f + 1.f, DamageHud::ChipBaseY, DmgView.TagText,
            11.5f, DmgView.TagTextColor, 0, "Bold", false, 3, PillW - 6.f, 9.f);

        if (!DmgView.DetailText.IsEmpty())
        {
            HudText(DX + DW, DamageHud::ChipBaseY, DmgView.DetailText,
                11.5f, DmgView.DetailColor, 1, "Bold", false, 3, DW - PillW - 6.f, 9.f);
        }
    }

    const bool bDefaultThreeZone = bIsGT3 && View->TireState.bUseTireMF62 && !View->TireState.bPhysicsCompat;
    const FDrivingLeftWingCuesView WingCues = EvaluateDrivingLeftWingCuesView(Data);
    for (int32 I = 0; I < 4; ++I)
    {
        const float CellX = OX + DrivingWingHud::CellOriginLocalX + DrivingWingHud::CellPitchX * float(I % 2);
        const float CellY = OY + DrivingWingHud::CellOriginLocalY + DrivingWingHud::CellPitchY * float(I / 2);
        const bool bRight = (I % 2) != 0;
        const auto& Snap = Data.TireDisplay[I];
        const bool bThermalOk = !bStale && Snap.bThermalValid;
        const bool bShowThreeZone = bThermalOk ? Snap.bThreeZone : bDefaultThreeZone;
        const bool bUsable = WingCues.bUsageValid[I];
        const int32 FillH = WingCues.RibFillHeightPx[I];

        // 22 x 28 live Usage thermal tread area at (+0, +2): #101012 bed + 30% thermal bed + bottom FillH opaque fill.
        auto DrawUsageRib = [&](float Rx, float Rw, C ThermalCol)
        {
            HudBox(Rx, CellY + 2.f, Rw, DrivingWingHud::RibHeightDesign, RaceHud::GMeterBed, 1);
            HudBox(Rx, CellY + 2.f, Rw, DrivingWingHud::RibHeightDesign,
                ScaleAlpha(ThermalCol, DrivingWingHud::RibBedAlpha), 2);
            if (bUsable && FillH > 0)
            {
                HudBox(Rx, CellY + 30.f - float(FillH), Rw, float(FillH), ThermalCol, 3);
            }
        };

        if (bShowThreeZone)
        {
            const double Zones[3] = {Snap.TempInnerC, Snap.TempMidC, Snap.TempOuterC};
            for (int32 J = 0; J < 3; ++J)
            {
                const int32 ZoneIdx = bRight ? J : (2 - J);
                const C RibCol = bThermalOk
                    ? HudThermalColor(Zones[ZoneIdx], Snap.OptimalLowC, Snap.OptimalHighC)
                    : RaceHud::Secondary;
                DrawUsageRib(CellX + float(J) * 8.f, 6.f, RibCol);
            }
        }
        else
        {
            const C BlockCol = bThermalOk
                ? HudThermalColor(Snap.TempMidC, Snap.OptimalLowC, Snap.OptimalHighC)
                : RaceHud::Secondary;
            DrawUsageRib(CellX, 22.f, BlockCol);
        }

        if (!bUsable)
        {
            // Missing/stale usage: centered 8 x 2 Secondary dash over dim beds.
            HudBox(CellX + 7.f, CellY + 15.f, 8.f, 2.f, RaceHud::Secondary, 3);
        }

        // Per-corner mechanical/tyre damage accent notch & 1 px tread perimeter frame drawn above ribs.
        if (DmgView.bCornerDamaged[I])
        {
            const C CornerDmgCol = DmgView.CornerColors[I];
            const FAssistHudRect& Notch = DmgView.CornerNotchRectsDesign[I];
            HudBox(Notch.X, Notch.Y, Notch.W, Notch.H, CornerDmgCol, 4);
            HudRuleH(CellX - 1.f, CellY + 1.f, 24.f, CornerDmgCol, 4);
            HudRuleH(CellX - 1.f, CellY + 30.f, 24.f, CornerDmgCol, 4);
            HudRuleV(CellX - 1.f, CellY + 1.f, 30.f, CornerDmgCol, 4);
            HudRuleV(CellX + 22.f, CellY + 1.f, 30.f, CornerDmgCol, 4);
        }

        // Per-wheel Water Lift micro-cue (9 x 17 #101012 bed + two RainBlue 2 px upward chevrons) when HydroplaneFactor > 0.08.
        if (WingCues.bWaterLiftVisible[I])
        {
            const FAssistHudRect& Bed = WingCues.WaterLiftBedRectsDesign[I];
            HudBox(Bed.X, Bed.Y, Bed.W, Bed.H, RaceHud::GMeterBed, 2);
            Poly3(
                V((Bed.X + 1.f) * K,   (Bed.Y + 7.f) * K),
                V((Bed.X + 4.5f) * K,  (Bed.Y + 3.f) * K),
                V((Bed.X + 8.f) * K,   (Bed.Y + 7.f) * K),
                RaceHud::RainBlue, 2.f * K, 3);
            Poly3(
                V((Bed.X + 1.f) * K,   (Bed.Y + 14.f) * K),
                V((Bed.X + 4.5f) * K,  (Bed.Y + 10.f) * K),
                V((Bed.X + 8.f) * K,   (Bed.Y + 14.f) * K),
                RaceHud::RainBlue, 2.f * K, 3);
        }

        // Numbers remain white (#FAF9F5); missing reading displays em-dash in secondary.
        if (bThermalOk)
        {
            HudText(CellX + 70.f, CellY + 29.f, FString::FromInt(Snap.DisplayTempIntC),
                27.f, Pal.Primary, 1, "Bold", true, 3, 46.f, 18.f);
        }
        else
        {
            HudText(CellX + 70.f, CellY + 29.f, TEXT("\u2014"), 27.f, Pal.Secondary, 1, "Bold", false, 3);
        }
        HudText(CellX + 72.f, CellY + 17.f, TEXT("\u00B0C"), 14.f, Pal.Secondary, -1, "Bold", false, 3);

        // Missing flash with valid 3-zone tread falls back to mean tread with T marker.
        if (bThermalOk && Snap.bThreeZone && !Snap.bFlashValid)
        {
            HudText(CellX + 72.f, CellY + 29.f, TEXT("T"), 11.f, Pal.Secondary, -1, "Bold", false, 3);
        }

        // Load rail (+0, +38, 88, 4), 0-2x static load with 1.0x tick (+44, +35, 1.5, 10).
        HudBox(CellX, CellY + 38.f, 88.f, 4.f, RGB(0xffffff, 69.f / 255.f), 1);
        if (!bStale && FMath::IsFinite(Data.Tires[I].Load))
        {
            const float LoadRatio = FMath::Clamp(float(Data.Tires[I].Load), 0.f, 2.f);
            const float FillW = 44.f * LoadRatio;
            if (FillW > 0.25f)
            {
                HudBox(CellX, CellY + 38.f, FillW, 4.f, Pal.Primary, 2);
            }
        }
        HudBox(CellX + 43.5f, CellY + 35.f, 1.5f, 10.f, Pal.Primary, 3);
    }

    // Front & Rear Axle Brake Heat 14 x 14 disc+caliper symbols at (220, 36) and (220, 98), hidden when cool/invalid.
    auto DrawAxleBrakeHeatSymbol = [&](float LocalCx, float LocalCy, C MarkCol)
    {
        const float Cx = OX + LocalCx;
        const float Cy = OY + LocalCy;
        CircleFill(Cx * K, Cy * K, DrivingWingHud::BrakeBedRadius * K, RaceHud::GMeterBed, 2);
        CircleStroke(Cx * K, Cy * K, DrivingWingHud::BrakeRingRadius * K, MarkCol, DrivingWingHud::BrakeRingStroke * K, 24, 3);
        CircleFill(Cx * K, Cy * K, DrivingWingHud::BrakeHubRadius * K, MarkCol, 3);
        HudBox(Cx + DrivingWingHud::BrakeCaliperOffX, Cy + DrivingWingHud::BrakeCaliperOffY,
            DrivingWingHud::BrakeCaliperW, DrivingWingHud::BrakeCaliperH, MarkCol, 4);
    };
    if (WingCues.bFrontBrakeVisible)
    {
        DrawAxleBrakeHeatSymbol(DrivingWingHud::BrakeFrontLocalX, DrivingWingHud::BrakeFrontLocalY, WingCues.FrontBrakeColor);
    }
    if (WingCues.bRearBrakeVisible)
    {
        DrawAxleBrakeHeatSymbol(DrivingWingHud::BrakeRearLocalX, DrivingWingHud::BrakeRearLocalY, WingCues.RearBrakeColor);
    }

    // Embedded Left-Wing TireCompound Badge ([518..708, 1034..1052], zero new outer box,
    // 18 px clear of Option A Radar LeftRail at X=500, baseline Y=1048).
    {
        const FTourWeatherRuntimeTelemetry& Wx = (View && View->GetWeatherTelemetry().bValid)
            ? View->GetWeatherTelemetry()
            : Car.GetWeatherTelemetry();
        const FTireCompoundBadgeView TireBadge = EvaluateTireCompoundBadgeView(Wx, bStale);
        if (TireBadge.bVisible)
        {
            const float BX = WeatherHud::TireBadgeDesignX; // 518.f
            const float BY = WeatherHud::TireBadgeDesignY; // 1034.f
            const float BW = WeatherHud::TireBadgeDesignW; // 190.f
            const float BH = WeatherHud::TireBadgeDesignH; // 18.f
            const float PillW = TireBadge.bIsWetCompound ? 46.f : 56.f;

            HudBox(BX, BY, PillW, BH, TireBadge.CompoundFillColor, 1);
            if (TireBadge.bIsWetCompound)
            {
                HudBox(BX, BY, 2.f, BH, TireBadge.CompoundEdgeColor, 2);
            }
            HudText(BX + PillW * 0.5f + (TireBadge.bIsWetCompound ? 1.f : 0.f),
                WeatherHud::TireBadgeBaseY, TireBadge.CompoundText,
                12.5f, TireBadge.CompoundTextColor, 0, "Bold", false, 3, PillW - 6.f, 9.5f);

            if (TireBadge.bShowMismatch && !TireBadge.MismatchText.IsEmpty())
            {
                HudText(BX + BW, WeatherHud::TireBadgeBaseY, TireBadge.MismatchText,
                    12.5f, TireBadge.MismatchColor, 1, "Bold", false, 3, BW - PillW - 8.f, 9.5f);
            }
        }
    }

    // =========================================================================
    // 3. Center Cluster — GT3 28-Segment Rev Rail OR EV Bidirectional Power/Regen Bar
    // =========================================================================
    const double UpshiftRpm = Data.UpshiftRpm;
    const int32 MaxForwardGears = FMath::Max(View->TireState.Profile.NumForwardGears, 2);
    const bool bShiftAlert = !bStale && bIsGT3 && !HudV4.bCueBraking
        && (Data.Gear >= 1 && Data.Gear < MaxForwardGears)
        && (UpshiftRpm > 0. && Data.Rpm >= UpshiftRpm);
    const bool bLimiterRail = !bStale && bIsGT3 && !HudV4.bCueBraking && Data.bLimiterActive;
    const float FlashPulse = 0.72f + 0.28f * FMath::Cos(float(2.0 * UE_DOUBLE_PI * Data.HudClockS / 0.24));
    const bool bShiftFlashActive = !bStale && bIsGT3 && !HudV4.bCueBraking && (Data.ShiftFlashTimerS > 0.);

    if (!bIsGT3)
    {
        // SU7 Ultra EV bidirectional bar (251, 12, 417, 7) with 30% zero divider (x376.1 local), shared with B1.
        DrawEvBidirectionalPowerBar(OX + 251.f, OY + 12.f, 417.f, 7.f,
            HudV4.EvBarSignedFrac, HudV4.bEvPowerValid, 1);
    }
    else
    {
        const float RailRatio = bStale ? 0.f : FMath::Clamp(float(Data.Rpm / Redline), 0.f, 1.f);
        constexpr int32 RevSegCount = 28;
        for (int32 I = 0; I < RevSegCount; ++I)
        {
            C SegCol = RGB(0xffffff, 56.f / 255.f);
            if (!bStale && (float(I) + 0.5f) <= float(RevSegCount) * RailRatio)
            {
                if (bLimiterRail)
                {
                    SegCol = ScaleAlpha(Pal.Critical, FlashPulse);
                }
                else if (bShiftFlashActive)
                {
                    SegCol = Pal.Primary;
                }
                else
                {
                    // #FAF9F5 primary -> #FFBD43 amber at shift threshold -> #FF6858 critical redline.
                    SegCol = (I < 20) ? Pal.Primary : (I < 24) ? Pal.FocusAmber : Pal.Critical;
                    if (bShiftAlert) SegCol = ScaleAlpha(SegCol, FlashPulse);
                }
            }
            HudBox(OX + 251.f + 15.f * float(I), OY + 12.f, 12.f, 7.f, SegCol, 1);
        }
    }

    // =========================================================================
    // 4. Center Cluster — Stable TURN / Instruction / TARGET Cue Bed (248, 26, 424, 40)
    //    Three stable slots: 110 / 204 / 110. Model or PROTECT occupies idle center slot.
    // =========================================================================
    HudBox(OX + 248.f, OY + 26.f, 424.f, 40.f, Pal.CueBed, 1);

    // Left TURN slot (248..358, width 110): "TURN" + turn number or em-dash.
    HudText(OX + 256.f, OY + 52.f, HudV4.TurnLabel, 14.f, Pal.Secondary, -1, "Bold", false, 3, 46.f, 11.f);
    HudText(OX + 348.f, OY + 53.f, HudV4.TurnNumberText, 20.f,
        (HudV4.CuePhase == ETourBrakeCuePhase::Idle) ? Pal.Secondary : Pal.Primary,
        1, "Bold", true, 3, 44.f, 14.f);

    // Right TARGET slot (562..672, width 110): "TARGET" + speed (shares KM/H below) or em-dash.
    HudText(OX + 568.f, OY + 52.f, HudV4.TargetLabel, 14.f, Pal.Secondary, -1, "Bold", false, 3, 56.f, 11.f);
    HudText(OX + 664.f, OY + 53.f, HudV4.TargetNumberText, 20.f,
        (HudV4.CuePhase == ETourBrakeCuePhase::Idle) ? Pal.Secondary : Pal.Primary,
        1, "Bold", true, 3, 44.f, 14.f);

    // Center instruction slot (358..562, width 204, center 460 == global 960).
    if (HudV4.CuePhase == ETourBrakeCuePhase::Idle)
    {
        if (HudV4.bShowIdleProtect)
        {
            HudText(OX + 460.f, OY + 53.f, HudV4.IdleCenterText, 19.f, Pal.Caution, 0, "Bold", false, 3, 196.f, 13.f);
        }
        else if (HudV4.bShowIdleModel)
        {
            HudText(OX + 460.f, OY + 53.f, HudV4.IdleCenterText, 19.f, Pal.Primary, 0, "Bold", false, 3, 196.f, 12.f);
        }
    }
    else if (HudV4.bShowPrepareInset)
    {
        HudBox(OX + 358.f, OY + 26.f, 204.f, 40.f, Pal.CueBed, 2);
        HudBox(OX + 358.f, OY + 63.f, 204.f, 3.f, Pal.RuleTrack, 2);
        const float FillW = 204.f * FMath::Clamp(HudV4.PrepareProgress, 0.f, 1.f);
        if (FillW > 0.5f)
        {
            HudBox(OX + 358.f, OY + 63.f, FillW, 3.f, Pal.Primary, 3);
        }
        HudText(OX + 460.f, OY + 52.f, HudV4.CenterActionText, 19.f, Pal.Primary, 0, "Bold", true, 3, 194.f, 15.f);
    }
    else if (HudV4.bShowBrakeCell)
    {
        HudBox(OX + 358.f, OY + 26.f, 204.f, 40.f, Pal.BrakeCell, 2);
        HudText(OX + 460.f, OY + 55.f, HudV4.CenterActionText, 26.f, Pal.Primary, 0, "Bold", false, 3, 194.f, 16.f);

        if (HudV4.bPulseUrgentBorder)
        {
            // Pulse ONLY the 2 px white inside cell border with existing 0.24 s FlashPulse.
            const C UrgentEdge = ScaleAlpha(Pal.Primary, FlashPulse);
            HudBox(OX + 358.f, OY + 26.f, 204.f, 2.f, UrgentEdge, 4);
            HudBox(OX + 358.f, OY + 64.f, 204.f, 2.f, UrgentEdge, 4);
            HudBox(OX + 358.f, OY + 28.f,   2.f, 36.f, UrgentEdge, 4);
            HudBox(OX + 560.f, OY + 28.f,   2.f, 36.f, UrgentEdge, 4);
        }
    }

    // =========================================================================
    // 5. Center Cluster Lower Band — Assists, Gear (48px), Speed (63px @ x=960), RPM (28px) / EV
    // =========================================================================
    if (!bStale)
    {
        // ABS (248, 80, 94, 26)
        if (Assists.AbsRect.bVisible)
        {
            const FAssistHudRect& AR = Assists.AbsRect;
            if (Assists.bAbsActive)
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, Pal.AbsActiveBg, 1);
                HudBox(AR.X, AR.Y + AR.H - 2.f, FMath::Max(4.f, AR.W * Assists.AbsIntensity), 2.f, Pal.FocusAmber, 2);
                HudText(AR.X + 6.f, AR.Y + 18.f, TEXT("ABS"), 13.5f, Pal.Primary, -1, "Bold", false, 3, 34.f, 10.f);
                HudText(AR.X + AR.W - 6.f, AR.Y + 18.f, Assists.AbsValueText, 13.5f, Pal.Primary, 1, "Bold", true, 3, 50.f, 10.f);
            }
            else if (Assists.bAbsOff)
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, RGB(0xffffff, 14.f / 255.f), 1);
                const C DimCol = ScaleAlpha(Pal.Secondary, 0.55f);
                HudText(AR.X + 6.f, AR.Y + 18.f, TEXT("ABS"), 13.5f, DimCol, -1, "Bold", false, 3, 34.f, 10.f);
                HudText(AR.X + AR.W - 6.f, AR.Y + 18.f, Assists.AbsValueText, 13.5f, DimCol, 1, "Bold", true, 3, 50.f, 10.f);
            }
            else
            {
                HudBox(AR.X, AR.Y, AR.W, AR.H, RGB(0xffffff, 24.f / 255.f), 1);
                HudText(AR.X + 6.f, AR.Y + 18.f, TEXT("ABS"), 13.5f, Pal.Secondary, -1, "Bold", false, 3, 34.f, 10.f);
                HudText(AR.X + AR.W - 6.f, AR.Y + 18.f, Assists.AbsValueText, 13.5f, Pal.Primary, 1, "Bold", true, 3, 50.f, 10.f);
            }
        }

        // TC / eTCS (248, 112, 94, 26)
        if (Assists.TcRect.bVisible)
        {
            const FAssistHudRect& TR = Assists.TcRect;
            if (Assists.bTcIgnitionCutPulse)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, Pal.FocusAmber, 1);
                HudBox(TR.X, TR.Y + TR.H - 2.f, FMath::Max(6.f, TR.W * Assists.TcIntensity), 2.f, Pal.Primary, 2);
                HudText(TR.X + 6.f, TR.Y + 18.f, Assists.TcLabel, 13.5f, Pal.NormalBg, -1, "Bold", false, 3, 40.f, 10.f);
                HudText(TR.X + TR.W - 6.f, TR.Y + 18.f, Assists.TcValueText, 13.5f, Pal.NormalBg, 1, "Bold", true, 3, 44.f, 10.f);
            }
            else if (Assists.bTcActive)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, Pal.AbsActiveBg, 1);
                HudBox(TR.X, TR.Y + TR.H - 2.f, FMath::Max(4.f, TR.W * Assists.TcIntensity), 2.f, Pal.FocusAmber, 2);
                HudText(TR.X + 6.f, TR.Y + 18.f, Assists.TcLabel, 13.5f, Pal.Primary, -1, "Bold", false, 3, 40.f, 10.f);
                HudText(TR.X + TR.W - 6.f, TR.Y + 18.f, Assists.TcValueText, 13.5f, Pal.Primary, 1, "Bold", true, 3, 44.f, 10.f);
            }
            else if (Assists.bTcOff)
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, RGB(0xffffff, 14.f / 255.f), 1);
                const C DimCol = ScaleAlpha(Pal.Secondary, 0.55f);
                HudText(TR.X + 6.f, TR.Y + 18.f, Assists.TcLabel, 13.5f, DimCol, -1, "Bold", false, 3, 40.f, 10.f);
                HudText(TR.X + TR.W - 6.f, TR.Y + 18.f, Assists.TcValueText, 13.5f, DimCol, 1, "Bold", true, 3, 44.f, 10.f);
            }
            else
            {
                HudBox(TR.X, TR.Y, TR.W, TR.H, RGB(0xffffff, 24.f / 255.f), 1);
                HudText(TR.X + 6.f, TR.Y + 18.f, Assists.TcLabel, 13.5f, Pal.Secondary, -1, "Bold", false, 3, 40.f, 10.f);
                HudText(TR.X + TR.W - 6.f, TR.Y + 18.f, Assists.TcValueText, 13.5f, Pal.Primary, 1, "Bold", true, 3, 44.f, 10.f);
            }
        }
    }

    // Gear (left of speed: center local x=372, em 48) & gearbox mode (AUTO / MAN, em 14).
    const C GearCol = bStale ? Pal.Secondary
        : bShiftFlashActive ? Pal.Primary
        : bLimiterRail ? Pal.Critical
        : bShiftAlert ? Pal.FocusAmber
        : Pal.Primary;
    HudText(OX + 372.f, OY + 122.f, HudV4.GearText, 48.f, GearCol, 0, "Bold", true, 3, 48.f, 32.f);

    const C ModeCol = bStale ? Pal.Secondary
        : Assists.bManualMode ? Pal.FocusAmber
        : Assists.bManualHold ? Pal.Primary
        : Pal.Secondary;
    HudText(OX + 372.f, OY + 141.f, HudV4.GearModeText, 14.f, ModeCol, 0, "Bold", false, 3, 48.f, 10.f);

    // Mathematically centered Current Speed (x = 960, em 63) & KM/H (em 14).
    HudText(HudV4.SpeedAnchorDesignX, OY + 123.f, HudV4.SpeedText, 63.f, Pal.Primary, 0, "Bold", true, 3, 114.f, 44.f);
    HudText(HudV4.SpeedAnchorDesignX, OY + 141.f, HudV4.SpeedUnitText, 14.f, Pal.Secondary, 0, "Bold", false, 3, 114.f, 10.f);

    // Lower-right section (x = 524..672): GT3 RPM (28 px) + PROTECT / LC / NEXT GEAR / ESP, or EV SOC+kW + TV/ESP/LC.
    if (bIsGT3)
    {
        const C RpmCol = bStale ? Pal.Secondary
            : bLimiterRail ? Pal.Critical
            : bShiftAlert ? Pal.FocusAmber
            : Pal.Primary;
        const bool bHasGt3Lower = HudV4.bRightBottomIsProtect
            || (!bStale && Assists.bShowLc && Assists.LcRect.bVisible)
            || !HudV4.RightBottomText.IsEmpty()
            || (!bStale && HudV4.SuggestedGear <= 0 && Assists.bShowEsp && Assists.EspRect.bVisible);

        if (!bHasGt3Lower)
        {
            // Clean 2-line RPM readout matching HTML baseline alignment with AUTO & KM/H.
            HudText(OX + 672.f, OY + 118.f, HudV4.RightTopText, 28.f, RpmCol, 1, "Bold", true, 3, 144.f, 20.f);
            HudText(OX + 672.f, OY + 141.f, TEXT("RPM"), 14.f, Pal.Secondary, 1, "Bold", false, 3, 144.f, 11.f);
        }
        else
        {
            // Compact top line (<n> RPM) leaves clean 24 px bottom row for PROTECT / NEXT GEAR / LC / ESP.
            HudText(OX + 634.f, OY + 104.f, HudV4.RightTopText, 26.f, RpmCol, 1, "Bold", true, 3, 106.f, 18.f);
            HudText(OX + 672.f, OY + 104.f, TEXT("RPM"), 13.f, Pal.Secondary, 1, "Bold", false, 3, 36.f, 10.f);

            if (HudV4.bRightBottomIsProtect)
            {
                HudText(OX + 672.f, OY + 134.f, HudV4.RightBottomText, 15.f, Pal.Caution, 1, "Bold", false, 3, 144.f, 11.f);
            }
            else if (!bStale && Assists.bShowLc && Assists.LcRect.bVisible)
            {
                const FAssistHudRect& LCR = Assists.LcRect;
                HudBox(LCR.X, LCR.Y, LCR.W, LCR.H, Pal.FocusAmber, 1);
                HudText(LCR.X + LCR.W * 0.5f, LCR.Y + 17.f, Assists.LcText, 13.f, Pal.NormalBg, 0, "Bold", false, 3, LCR.W - 4.f, 10.f);
            }
            else if (!HudV4.RightBottomText.IsEmpty())
            {
                HudText(OX + 672.f, OY + 134.f, HudV4.RightBottomText, 15.f, Pal.Secondary, 1, "Bold", true, 3, 144.f, 11.f);
            }

            if (!bStale && !HudV4.bRightBottomIsProtect && HudV4.SuggestedGear <= 0 && Assists.bShowEsp && Assists.EspRect.bVisible)
            {
                const FAssistHudRect& ER = Assists.EspRect;
                if (Assists.bEspActive)
                {
                    const bool bEspCrest = (FMath::Sin(Data.HudClockS * 2.0 * UE_DOUBLE_PI / 0.18) >= -0.2);
                    HudBox(ER.X, ER.Y, ER.W, ER.H, bEspCrest ? Pal.FocusAmber : Pal.AbsActiveBg, 1);
                    HudText(ER.X + ER.W * 0.5f, ER.Y + 17.f, Assists.EspText, 13.f,
                        bEspCrest ? Pal.NormalBg : Pal.Primary, 0, "Bold", false, 3, ER.W - 4.f, 10.f);
                }
                else
                {
                    HudBox(ER.X, ER.Y, ER.W, ER.H, RGB(0xffffff, 24.f / 255.f), 1);
                    HudText(ER.X + ER.W * 0.5f, ER.Y + 17.f, Assists.EspText, 13.f, Pal.Secondary, 0, "Bold", false, 3, ER.W - 4.f, 10.f);
                }
            }
        }
    }
    else
    {
        const C KwCol = !HudV4.bEvPowerValid
            ? Pal.Secondary
            : (HudV4.bEvRegen ? RaceHud::RainBlue : Pal.Primary);
        if (HudV4.bEvCombinedTopRow)
        {
            // Combine SOC (left) and signed kW (right) on top row inside 148 px (524..672) above TV/ESP/LC.
            HudText(OX + 524.f, OY + 102.f, HudV4.RightTopText, 14.f, Pal.Secondary, -1, "Bold", true, 3, 66.f, 10.5f);
            HudText(OX + 672.f, OY + 102.f, HudV4.RightTopKwText, 17.f, KwCol, 1, "Bold", true, 3, 78.f, 11.5f);
        }
        else
        {
            HudText(OX + 672.f, OY + 116.f, HudV4.RightTopText, 26.f, KwCol, 1, "Bold", true, 3, 144.f, 16.f);
            HudText(OX + 672.f, OY + 141.f, HudV4.RightBottomText, 14.f, Pal.Secondary, 1, "Bold", true, 3, 144.f, 11.f);
        }

        if (!bStale)
        {
            const float BadgeEm = Assists.bShowLc ? 12.f : 13.f;
            if (Assists.bShowTv && Assists.TvRect.bVisible)
            {
                const FAssistHudRect& TVR = Assists.TvRect;
                HudBox(TVR.X, TVR.Y, TVR.W, TVR.H, Assists.bTvActive ? Pal.AbsActiveBg : RGB(0xffffff, 24.f / 255.f), 1);
                HudText(TVR.X + TVR.W * 0.5f, TVR.Y + 17.f, Assists.TvText, BadgeEm,
                    Assists.bTvActive ? Pal.FocusAmber : Pal.Secondary, 0, "Bold", true, 3, TVR.W - 4.f, 10.f);
            }
            if (Assists.bShowEsp && Assists.EspRect.bVisible)
            {
                const FAssistHudRect& ER = Assists.EspRect;
                if (Assists.bEspActive)
                {
                    const bool bEspCrest = (FMath::Sin(Data.HudClockS * 2.0 * UE_DOUBLE_PI / 0.18) >= -0.2);
                    HudBox(ER.X, ER.Y, ER.W, ER.H, bEspCrest ? Pal.FocusAmber : Pal.AbsActiveBg, 1);
                    HudText(ER.X + ER.W * 0.5f, ER.Y + 17.f, Assists.EspText, BadgeEm,
                        bEspCrest ? Pal.NormalBg : Pal.Primary, 0, "Bold", false, 3, ER.W - 4.f, 10.f);
                }
                else
                {
                    HudBox(ER.X, ER.Y, ER.W, ER.H, RGB(0xffffff, 24.f / 255.f), 1);
                    HudText(ER.X + ER.W * 0.5f, ER.Y + 17.f, Assists.EspText, BadgeEm, Pal.Secondary, 0, "Bold", false, 3, ER.W - 4.f, 10.f);
                }
            }
            if (Assists.bShowLc && Assists.LcRect.bVisible)
            {
                const FAssistHudRect& LCR = Assists.LcRect;
                HudBox(LCR.X, LCR.Y, LCR.W, LCR.H, Pal.FocusAmber, 1);
                HudText(LCR.X + LCR.W * 0.5f, LCR.Y + 17.f, Assists.LcText, BadgeEm, Pal.NormalBg, 0, "Bold", false, 3, LCR.W - 4.f, 10.f);
            }
        }
    }

    // =========================================================================
    // 6. Right Wing — 2D G-Plot, Permanent Black Pedal Sockets & Steering (688..920)
    // =========================================================================
    {
        const float GCxD = HudV4.GCenterDesignX;
        const float GCyD = HudV4.GCenterDesignY;
        const float R1 = HudV4.GInnerRadiusDesign; // 24.f
        const float R2 = HudV4.GOuterRadiusDesign; // 48.f
        const float GCx = GCxD * K;
        const float GCy = GCyD * K;

        // Depth 1: Opaque #101012 disc R2 (11.41:1 amber stem contrast even over #620F1B BrakeCue fill).
        CircleFill(GCx, GCy, R2 * K, RaceHud::GMeterBed, 1);

        // Depth 2: Inner ring (36 segs) + full crosshair #57585F at 1 px, outer ring (48 segs) #797A80 at 1.4 px.
        CircleStroke(GCx, GCy, R1 * K, RaceHud::GMeterGrid, 1.f * K, 36, 2);
        CircleStroke(GCx, GCy, R2 * K, RaceHud::GMeterOuter, 1.4f * K, 48, 2);
        Line(V((GCxD - R2) * K, GCy), V((GCxD + R2) * K, GCy), RaceHud::GMeterGrid, 1.f * K, 2);
        Line(V(GCx, (GCyD - R2) * K), V(GCx, (GCyD + R2) * K), RaceHud::GMeterGrid, 1.f * K, 2);

        // Depth 3: Four radial #B9BABE cardinal ticks (R2 + 0.6 to R2 - 4.2 at 1.6 px).
        constexpr float TickIn = 4.2f;
        constexpr float TickOut = 0.6f;
        Line(V(GCx, (GCyD - R2 - TickOut) * K), V(GCx, (GCyD - R2 + TickIn) * K), RaceHud::GMeterTick, 1.6f * K, 3);
        Line(V(GCx, (GCyD + R2 + TickOut) * K), V(GCx, (GCyD + R2 - TickIn) * K), RaceHud::GMeterTick, 1.6f * K, 3);
        Line(V((GCxD - R2 - TickOut) * K, GCy), V((GCxD - R2 + TickIn) * K, GCy), RaceHud::GMeterTick, 1.6f * K, 3);
        Line(V((GCxD + R2 + TickOut) * K, GCy), V((GCxD + R2 - TickIn) * K, GCy), RaceHud::GMeterTick, 1.6f * K, 3);

        // Live vector stem (depth 3) + Primary origin (depth 4) + Surface halo (depth 4) + FocusAmber dot (depth 5).
        // When stale/invalid, retain grid & ticks, omit stem/origin/dot, show Secondary dash with G.
        if (HudV4.bShowGDot)
        {
            const float DotX = HudV4.GDotDesignX * K;
            const float DotY = HudV4.GDotDesignY * K;
            Line(V(GCx, GCy), V(DotX, DotY), RaceHud::FocusAmber, 1.8f * K, 3);
            CircleFill(GCx, GCy, 1.5f * K, RaceHud::Primary, 4);
            CircleFill(DotX, DotY, 4.9f * K, RaceHud::Surface, 4);
            CircleFill(DotX, DotY, 3.6f * K, RaceHud::FocusAmber, 5);
        }
        HudText(GCxD, OY + 136.f, HudV4.GScalarText, 16.f,
            HudV4.bShowGDot ? Pal.Primary : Pal.Secondary, 0, "Bold", true, 3, 98.f, 12.f);
    }

    // Permanent #090909 black pedal sockets (19 x 64 rising bottom-up from y=79)
    // unified with B1's 60-deg diagonal amber ABS/TC hatch, white raw demand tick & RaceHud::ShiftBlip.
    {
        constexpr float BarTopY = OY + 15.f;
        constexpr float BarBotY = OY + 79.f;
        constexpr float BarW = 19.f;
        constexpr float BarH = 64.f;
        constexpr float BrkX = OX + 827.f;
        constexpr float ThrX = OX + 872.f;

        const float RawBrake = bStale ? 0.f
            : FMath::Clamp(bPreviewPedalOverride ? PreviewBrakeOverride : View->BrakeInput, 0.f, 1.f);
        const float RawThrottle = bStale ? 0.f
            : FMath::Clamp(bPreviewPedalOverride ? PreviewThrottleOverride : View->ThrottleInput, 0.f, 1.f);
        const double LiveTcCut = (RawThrottle > 0.01f && Data.bTcBarActive && FMath::IsFinite(Data.EffectiveThrottleRatio))
            ? FMath::Clamp(1.0 - Data.EffectiveThrottleRatio / double(RawThrottle), 0.0, 1.0)
            : 0.0;

        TourHudLayout::FTourPedalModulationInput PedalIn;
        PedalIn.RawBrakeInput = double(RawBrake);
        PedalIn.RawThrottleInput = double(RawThrottle);
        PedalIn.MeanAbsScale = Data.MeanAbsScale;
        PedalIn.TcCutFraction = LiveTcCut;
        PedalIn.ShiftBlip = Data.ShiftBlipRatio;
        PedalIn.bAbsArmed = !Assists.bAbsOff;
        PedalIn.bAbsActive = Data.bAbsBarActive;
        PedalIn.bTcArmed = !Assists.bTcOff;
        PedalIn.bTcActive = Data.bTcBarActive;
        PedalIn.bTcIgnitionCutPulse = Assists.bTcIgnitionCutPulse;
        PedalIn.bIsGT3 = bIsGT3;
        PedalIn.bStale = bStale;
        const TourHudLayout::FTourPedalModulationView PedalV = TourHudLayout::EvaluatePedalModulationView(PedalIn);

        auto YOf = [&](float Val01) -> float
        {
            return BarBotY - BarH * FMath::Clamp(Val01, 0.f, 1.f);
        };

        // --- BRK Column (left, OX + 827) ---
        HudBox(BrkX, BarTopY, BarW, BarH, Pal.PedalSocket, 1);
        if (!bStale)
        {
            const float EffY = YOf(PedalV.EffectiveBrakeHeight);
            const float RawY = YOf(PedalV.RawBrakeHeight);
            const float EffH = BarBotY - EffY;
            if (EffH >= 0.4f)
            {
                HudBox(BrkX, EffY, BarW, EffH, RaceHud::Critical, 2);
            }
            if (PedalV.bShowAbsSplit && (EffY - RawY) > 0.5f)
            {
                DrawPedalCutHatch(BrkX, RawY, BarW, EffY - RawY, 2);
            }
            if (PedalV.RawBrakeHeight > 0.005f)
            {
                const float TickY = FMath::Clamp(float(FMath::RoundToInt(RawY)), BarTopY, BarBotY - 2.f);
                HudBox(BrkX, TickY, BarW, 2.f, RaceHud::Primary, 5);
            }
        }
        HudText(BrkX + 9.5f, OY + 97.f, TEXT("BRK"), 13.5f,
            (!bStale && PedalV.bAbsActive) ? RaceHud::FocusAmber : RaceHud::Secondary, 0, "Bold", false, 3);

        // --- THR Column (right, OX + 872) ---
        HudBox(ThrX, BarTopY, BarW, BarH, Pal.PedalSocket, 1);
        if (!bStale)
        {
            const float EffY = YOf(PedalV.EffectiveThrottleHeight);
            const float RawY = YOf(PedalV.RawThrottleHeight);
            const float EffH = BarBotY - EffY;
            if (EffH >= 0.4f)
            {
                HudBox(ThrX, EffY, BarW, EffH, RaceHud::Positive, 2);
            }
            if (PedalV.bShowTcCut && (EffY - RawY) > 0.5f)
            {
                DrawPedalCutHatch(ThrX, RawY, BarW, EffY - RawY, 2);
            }
            if (PedalV.bShowShiftBlip)
            {
                const float BlipTopY = YOf(PedalV.BlipTop);
                const float BlipBotY = YOf(PedalV.BlipBottom);
                const float BlipH = FMath::Max(2.f, BlipBotY - BlipTopY);
                const float ClampedBlipY = FMath::Clamp(BlipTopY, BarTopY, BarBotY - BlipH);
                HudBox(ThrX, ClampedBlipY, BarW, BlipH, RaceHud::ShiftBlip, 4);
            }
            if (PedalV.RawThrottleHeight > 0.005f)
            {
                const float TickY = FMath::Clamp(float(FMath::RoundToInt(RawY)), BarTopY, BarBotY - 2.f);
                HudBox(ThrX, TickY, BarW, 2.f, RaceHud::Primary, 5);
            }
        }
        HudText(ThrX + 9.5f, OY + 97.f, TEXT("THR"), 13.5f,
            (!bStale && PedalV.bTcActive) ? RaceHud::FocusAmber
                : ((!bStale && PedalV.bShowShiftBlip) ? RaceHud::ShiftBlip : RaceHud::Secondary),
            0, "Bold", false, 3);
    }

    // Steering rail (820, 109, 80, 3), pure white cursor (5 x 11), signed degrees (860, 136, em 16).
    HudBox(OX + 820.f, OY + 109.f, 80.f, 3.f, RGB(0xffffff, 112.f / 255.f), 1);
    if (!bStale && FMath::IsFinite(Data.SteerDeg))
    {
        const float OffsetPx = FMath::Clamp(float(Data.SteerDeg), -37.f, 37.f);
        HudBox(OX + 857.5f + OffsetPx, OY + 105.f, 5.f, 11.f, Pal.Primary, 2);
    }
    const FString SteerStr = bStale ? FString(TEXT("\u2014\u00B0")) : TourHudLayout::FormatSignedSteerDeg(Data.SteerDeg);
    HudText(OX + 860.f, OY + 136.f, SteerStr, 16.f, Pal.Primary, 0, "Bold", true, 3, 86.f, 12.f);
    }

    // =========================================================================
    // 7. Spectate-Only Focus Driver & AI Personality Archetype Tag (Bot Item 315)
    //    Strictly hidden in normal manual Race / Qualifying (zero Race HUD clutter).
    // =========================================================================
    const TourRace::FDriverIdentity& FocusId = View->GetDriverIdentity();
    const FTourHudRect SpecRect = TourHudLayout::ComputeSpectateFocusBadgeRect(
        Car.Settings.bHud, Car.IsSpectatorSession(), FocusId.Role == TourRace::ECarRole::AI,
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect, Car.IsRaceResultsOpen());
    if (SpecRect.bVisible && !Car.IsPauseMenuOpen())
    {
        const FString DriverStr = TourHudLayout::FormatSpectateFocusDriverName(
            FocusId.DisplayName, FocusId.Archetype, FocusId.DisplayNameZh);
        const FString TagStr = TourHudLayout::FormatSpectateFocusArchetypeTag(FocusId.Archetype, FocusId.bCustomDriverDNA);
        const FString SepStr = TEXT("  \u00B7  ");

        constexpr float EmPx = 15.f;
        FHudFontMetricsEntry& Entry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, EmPx, FName("Bold"));
        const float DriverW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(DriverStr)).X) / K;
        const float SepW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(SepStr)).X) / K;
        const float TagW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(TagStr)).X) / K;
        const float ContentW = DriverW + SepW + TagW;
        const float PillW = FMath::Clamp(ContentW + 46.f, 340.f, 540.f);
        const float PillH = TourHudLayout::SpectateFocusDesignH;
        const float PillX = 960.f - PillW * 0.5f;
        const float PillY = TourHudLayout::SpectateFocusDesignY;

        // P1.2-C: Dynamically sized spectate focus badge; redundant FScopedClip pruned.
        HudBox(PillX, PillY, PillW, PillH, RaceHud::Surface, 0);
        HudRuleH(PillX, PillY, PillW, RaceHud::Rule, 1);
        HudRuleH(PillX, PillY + PillH - 1.f, PillW, RaceHud::Rule, 1);
        HudRuleV(PillX, PillY, PillH, RaceHud::Rule, 1);
        HudRuleV(PillX + PillW - 1.f, PillY, PillH, RaceHud::Rule, 1);
        HudBox(PillX, PillY, 4.f, PillH, RaceHud::FocusAmber, 2);

        const float StartX = PillX + (PillW - ContentW) * 0.5f + 2.f;
        const float BaseY = PillY + 23.f;
        HudText(StartX, BaseY, DriverStr, EmPx, RaceHud::Primary, -1, "Bold", false, 3, DriverW + 8.f, 11.f);
        HudText(StartX + DriverW, BaseY, SepStr, EmPx, RaceHud::Secondary, -1, "Bold", false, 3, SepW + 6.f, 11.f);
        HudText(StartX + DriverW + SepW, BaseY, TagStr, EmPx, RaceHud::FocusAmber, -1, "Bold", false, 3, TagW + 8.f, 11.f);
    }

    // =========================================================================
    // 8. Spectate TV Broadcast Zone Badge (shared helper with ellipsis guard)
    // =========================================================================
    DrawTvCameraZoneBadge(Car, /*bPreviewTvBadge=*/false);
}

void FPanel::DrawTvCameraZoneBadge(const ATourDriver& Car, bool bPreviewTvBadge) const
{
    const bool bTvActive = Car.IsTvBroadcastCameraActive() || bPreviewTvBadge;
    const FString RawZone = Car.IsTvBroadcastCameraActive()
        ? Car.GetTvDirector().GetActiveHudZoneLabel()
        : (bPreviewTvBadge ? FString(TEXT("LA SOURCE")) : FString());
    const bool bAutoBattle = Car.IsTvBroadcastCameraActive() ? Car.IsTvAutoBattleEnabled() : bPreviewTvBadge;
    const bool bManualHold = Car.IsTvBroadcastCameraActive() ? Car.IsTvManualOverrideHoldActive() : false;

    const FSpectateCameraBadgeView Badge = EvaluateSpectateCameraBadgeView(
        Car.Settings.bHud,
        Car.IsSpectatorSession() || bPreviewTvBadge,
        bTvActive,
        bAutoBattle,
        bManualHold,
        RawZone,
        Car.GetChaseCameraView(),
        Car.IsInMenu(),
        Car.IsSettingsOpen(),
        Car.IsPauseMenuOpen(),
        Car.IsRaceResultsOpen(),
        Car.bInspect);
    if (!Badge.bVisible)
    {
        return;
    }

    constexpr float K = TourHudLayout::DesignToSlate;
    constexpr float EmPx = 15.5f;
    FHudFontMetricsEntry& Entry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, EmPx, FName("Bold"));
    const float ModeW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(Badge.ModeText)).X) / K;
    const float RawZoneW = Badge.ZoneText.IsEmpty()
        ? 0.f
        : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(Badge.ZoneText)).X) / K);

    // Strictly bounded to 388 x 36 @ (32, 1020) BottomLeft (0 overlap with Lower-Third at X=564).
    constexpr float MaxPillW = BroadcastHud::CameraBadgeMaxW;     // 388.f
    constexpr float PillH    = BroadcastHud::CameraBadgeDesignH;  // 36.f
    constexpr float PillX    = BroadcastHud::CameraBadgeDesignX;  // 32.f
    constexpr float PillY    = BroadcastHud::CameraBadgeDesignY;  // 1020.f
    constexpr float PadL     = 19.f;                              // 4 px bar + 15 px inner pad
    constexpr float PadR     = 15.f;
    constexpr float DivGapL  = 12.f;
    constexpr float DivGapR  = 12.f;
    const float FixedW = ModeW + (Badge.ZoneText.IsEmpty() ? 0.f : (DivGapL + 1.f + DivGapR));
    const float MaxZoneW = FMath::Max(48.f, (MaxPillW - PadL - PadR) - FixedW);

    FString ZoneDisplay = Badge.ZoneText;
    float ZoneW = RawZoneW;
    if (!ZoneDisplay.IsEmpty() && ZoneW > MaxZoneW)
    {
        FHudFontMetricsEntry& MinZoneEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, 12.f, FName("Bold"));
        if (float(FHudFontMetricsCache::MeasureCoreView(*Measure, MinZoneEntry, FStringView(ZoneDisplay)).X) / K > MaxZoneW)
        {
            while (ZoneDisplay.Len() > 3 &&
                   float(FHudFontMetricsCache::MeasureCoreView(*Measure, MinZoneEntry, FStringView(ZoneDisplay + TEXT("..."))).X) / K > MaxZoneW)
            {
                ZoneDisplay.LeftChopInline(1, EAllowShrinking::No);
            }
            ZoneDisplay += TEXT("...");
        }
        ZoneW = MaxZoneW;
    }

    const float ContentW = ModeW + (ZoneDisplay.IsEmpty() ? 0.f : (DivGapL + 1.f + DivGapR + ZoneW));
    const float PillW = FMath::Clamp(ContentW + PadL + PadR, 92.f, MaxPillW);

    const FPanel TvP = WithHudAnchor(EHudAnchor::BottomLeft);
    TvP.HudBox(PillX, PillY, PillW, PillH, RaceHud::Surface, 0);
    TvP.HudRuleH(PillX, PillY, PillW, RaceHud::Rule, 1);
    TvP.HudRuleH(PillX, PillY + PillH - 1.f, PillW, RaceHud::Rule, 1);
    TvP.HudRuleV(PillX, PillY, PillH, RaceHud::Rule, 1);
    TvP.HudRuleV(PillX + PillW - 1.f, PillY, PillH, RaceHud::Rule, 1);
    TvP.HudBox(PillX, PillY, 4.f, PillH, Badge.AccentBarColor, 2);

    float CursorX = PillX + PadL;
    const float TextY = PillY + 24.f;
    TvP.HudText(CursorX, TextY, Badge.ModeText, EmPx, Badge.ModeColor, -1, "Bold", false, 3, ModeW + 6.f, 11.5f);
    CursorX += ModeW;
    if (!ZoneDisplay.IsEmpty())
    {
        CursorX += DivGapL;
        TvP.HudRuleV(CursorX, PillY + 9.f, PillH - 18.f, RGB(0x636369, 1.f), 2);
        CursorX += 1.f + DivGapR;
        TvP.HudText(CursorX, TextY, ZoneDisplay, EmPx, RaceHud::Primary, -1, "Bold", false, 3, ZoneW + 4.f, 12.f);
    }
}

void FPanel::DrawFinishOverlays(const ATourDriver& Car) const
{
    if (!Car.Settings.bHud || Car.IsInMenu() || Car.IsSettingsOpen() || Car.bInspect) return;

    const bool bStartLightsVisible = TourHudLayout::ComputeStartLightsRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Car.GetStartSequence().Phase, Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect).bVisible;
    if (bStartLightsVisible) return;

    constexpr float K = TourHudLayout::DesignToSlate;
    const TourRace::FFinishPresentationState& Finish = Car.GetFinishPresentation();
    const TourRace::FQualifyingPbBannerState& QualiPb = Car.GetQualifyingPbBanner();

    auto DrawCheckeredFlagIcon = [](const FPanel& Target, float Fx, float Fy, float Fw, float Fh)
    {
        constexpr int32 Cols = 4;
        constexpr int32 Rows = 3;
        const float CellW = Fw / float(Cols);
        const float CellH = Fh / float(Rows);
        for (int32 R = 0; R < Rows; ++R)
        {
            for (int32 Col = 0; Col < Cols; ++Col)
            {
                const bool bWhite = ((R + Col) % 2) == 0;
                Target.HudBox(Fx + float(Col) * CellW, Fy + float(R) * CellH, CellW + 0.25f, CellH + 0.25f,
                    bWhite ? RaceHud::Primary : RaceHud::Socket, 2);
            }
        }
        Target.HudRuleH(Fx, Fy, Fw, RaceHud::NeutralBar, 3);
        Target.HudRuleH(Fx, Fy + Fh - 1.f, Fw, RaceHud::NeutralBar, 3);
        Target.HudRuleV(Fx, Fy, Fh, RaceHud::NeutralBar, 3);
        Target.HudRuleV(Fx + Fw - 1.f, Fy, Fh, RaceHud::NeutralBar, 3);
    };

    auto SplitHeadline = [](const FString& FullText, FString& OutMain, FString& OutRight)
    {
        int32 SepIdx = INDEX_NONE;
        if (FullText.FindChar(TEXT('\u00B7'), SepIdx))
        {
            OutMain = FullText.Left(SepIdx).TrimEnd();
            OutRight = FullText.Mid(SepIdx + 1).TrimStart();
        }
        else
        {
            OutMain = FullText;
            OutRight.Reset();
        }
    };

    // 1. Qualifying Non-Blocking 2.0 s Personal Best Badge (100% English-only in-race HUD).
    if (!Finish.IsActive() && !Finish.bLeaderFinishedBannerActive && QualiPb.bActive && QualiPb.Alpha > 0.01f)
    {
        const FPanel PB = WithOpacityOffset(QualiPb.Alpha, (1.f - QualiPb.Alpha) * -6.f);
        const FString Text = TourRace::FormatQualifyingPbBannerText(QualiPb.BestLapTimeS);
        FString MainText, TimeTag;
        SplitHeadline(Text, MainText, TimeTag);

        constexpr float Em = 20.f;
        FHudFontMetricsEntry& FontEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, Em, FName("Bold"));
        const float MainW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, FontEntry, FStringView(MainText)).X) / K;
        const float RightW = TimeTag.IsEmpty() ? 0.f : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, FontEntry, FStringView(TimeTag)).X) / K);
        const float PillW = FMath::Clamp(MainW + RightW + 84.f, 340.f, 520.f);
        const float BX = 960.f - PillW * 0.5f;
        const float BY = TourHudLayout::AlertDesignY;
        const float BH = 52.f;
        const C VioletAccent = RGB(0xc084fc, 1.f);

        PB.HudBox(BX, BY, PillW, BH, RaceHud::Surface, 0);
        PB.HudBox(BX, BY, 4.f, BH, VioletAccent, 2);
        PB.HudRuleH(BX, BY, PillW, ScaleAlpha(VioletAccent, 0.55f), 2);
        if (TimeTag.IsEmpty())
        {
            PB.HudText(960.f, BY + 34.f, MainText, Em, VioletAccent, 0, "Bold", false, 3, PillW - 36.f, 13.f);
        }
        else
        {
            PB.HudText(BX + 22.f, BY + 34.f, MainText, Em, VioletAccent, -1, "Bold", false, 3, PillW - 140.f, 13.f);
            PB.HudText(BX + PillW - 20.f, BY + 34.f, TimeTag, Em, RaceHud::Primary, 1, "Bold", true, 3, 128.f, 13.f);
        }
        return;
    }

    // 2. Spectate Non-Blocking Leader-Finished Banner while focused car finishes (100% English-only).
    if (!Finish.IsActive() && Finish.bLeaderFinishedBannerActive)
    {
        const FString Text = TourRace::FormatSpectateLeaderFinishedBannerText();
        FString MainText, RightTag;
        SplitHeadline(Text, MainText, RightTag);

        constexpr float Em = 19.f;
        FHudFontMetricsEntry& FontEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, Em, FName("Bold"));
        const float MainW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, FontEntry, FStringView(MainText)).X) / K;
        const float RightW = RightTag.IsEmpty() ? 0.f : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, FontEntry, FStringView(RightTag)).X) / K);
        const float PillW = FMath::Clamp(MainW + RightW + 124.f, 420.f, 580.f);
        const float BX = 960.f - PillW * 0.5f;
        const float BY = TourHudLayout::CheckeredBannerDesignY;
        const float BH = TourHudLayout::CheckeredBannerDesignH;

        {
            HudBox(BX, BY, PillW, BH, RaceHud::Surface, 0);
            HudRuleH(BX, BY, PillW, RaceHud::FocusAmber, 2);
            DrawCheckeredFlagIcon(*this, BX + 20.f, BY + 15.f, 32.f, 26.f);
            HudText(BX + 70.f, BY + 36.f, MainText, Em, RaceHud::FocusAmber, -1, "Bold", false, 3, PillW - 220.f, 13.f);
            if (!RightTag.IsEmpty())
            {
                HudText(BX + PillW - 20.f, BY + 36.f, RightTag, Em, RaceHud::Primary, 1, "Bold", false, 3, 210.f, 13.f);
            }
        }

        if (Finish.LeaderWaitElapsedS >= TourRace::FinishConstants::SkipUnlockS)
        {
            const float HintW = 176.f;
            const float HintH = 34.f;
            const float HintX = 960.f - HintW * 0.5f;
            const float HintY = BY + BH + 10.f;
            HudBox(HintX, HintY, HintW, HintH, ScaleAlpha(RaceHud::Surface, 0.90f), 0);
            HudRuleH(HintX, HintY, HintW, RaceHud::Rule, 1);
            const TourInput::FPromptItem SkipItem{
                TourInput::IsGamepad() ? ETourGlyph::PadA : ETourGlyph::KeyEnter,
                ETourGlyph::Count,
                TourRace::FormatFinishSkipLabel(),
                false
            };
            TourInput::DrawPromptStripSlate(
                *this, MakeArrayView(&SkipItem, 1),
                (HintX + 10.f) * K, (HintY + HintH * 0.5f) * K, (HintW - 20.f) * K,
                RaceHud::Primary, 11.5f, 0.84f, 8.f, true, false, 3);
        }
        return;
    }

    if (!Finish.IsActive()) return;

    // 3. Choreographed Checkered Flag Banner (100% English-only, independent of DrivingHudAlpha).
    const float BY = TourHudLayout::CheckeredBannerDesignY; // 70.f
    const float BH = TourHudLayout::CheckeredBannerDesignH; // 56.f
    if (Finish.BannerAlpha > 0.01f)
    {
        const FPanel BP = WithOpacityOffset(Finish.BannerAlpha, (1.f - Finish.BannerAlpha) * -6.f);
        const bool bSpectate = Finish.bSpectateMode;
        const FString FullBanner = TourHudLayout::FormatCheckeredBannerText(bSpectate, Finish.CrossingRank);
        FString MainText, RightTag;
        SplitHeadline(FullBanner, MainText, RightTag);

        constexpr float BannerEm = 22.f;
        FHudFontMetricsEntry& BannerFontEntry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, BannerEm, FName("Bold"));
        const float MainW = float(FHudFontMetricsCache::MeasureCoreView(*Measure, BannerFontEntry, FStringView(MainText)).X) / K;
        const float RightW = RightTag.IsEmpty() ? 0.f : (float(FHudFontMetricsCache::MeasureCoreView(*Measure, BannerFontEntry, FStringView(RightTag)).X) / K);
        const float PillW = FMath::Clamp(MainW + RightW + 124.f,
            TourHudLayout::CheckeredBannerDesignW, TourHudLayout::AlertDesignMaxW);
        const float BX = 960.f - PillW * 0.5f;
        const bool bWinHighlight = !bSpectate && (Finish.CrossingRank <= 1);
        const C AccentCol = bWinHighlight ? RaceHud::FocusAmber : RaceHud::Primary;

        BP.HudBox(BX, BY, PillW, BH, RaceHud::Surface, 0);

        // Top amber/white expanding hairline flourish (0.00 -> 0.35 s).
        const float TopLineFrac = FMath::Clamp(float(Finish.TotalElapsedS / 0.35), 0.f, 1.f);
        BP.HudBox(BX + PillW * 0.5f * (1.f - TopLineFrac), BY, PillW * TopLineFrac, 2.f, AccentCol, 3);

        DrawCheckeredFlagIcon(BP, BX + 20.f, BY + 15.f, 32.f, 26.f);

        // Smooth 2 px bottom progress indicator.
        const float RemainFrac = FMath::Clamp(1.f - Finish.BannerProgress, 0.f, 1.f);
        BP.HudBox(BX, BY + BH - 2.f, PillW, 2.f, RaceHud::Rule, 2);
        if (RemainFrac > 0.01f)
        {
            BP.HudBox(BX + PillW * 0.5f * (1.f - RemainFrac), BY + BH - 2.f, PillW * RemainFrac, 2.f, AccentCol, 3);
        }

        if (RightTag.IsEmpty())
        {
            BP.HudText(BX + 70.f, BY + 36.f, MainText, BannerEm, RaceHud::Primary, -1, "Bold", false, 3, PillW - 90.f, 14.f);
        }
        else
        {
            BP.HudText(BX + 70.f, BY + 36.f, MainText, BannerEm, RaceHud::Primary, -1, "Bold", false, 3, PillW - 148.f, 14.f);
            BP.HudText(BX + PillW - 20.f, BY + 36.f, RightTag, BannerEm, AccentCol, 1, "Bold", true, 3, 92.f, 14.f);
        }
    }

    // 4. Single-Device English Skip Prompt ([ENTER] SKIP / [A] SKIP) or Manual Cooldown Prompt ([ENTER] RESULTS / [A] RESULTS).
    if (Finish.SkipHintAlpha > 0.01f && !Car.IsPauseMenuOpen())
    {
        const bool bManual = Finish.IsManualCooldown();
        const FPanel HP = WithOpacityOffset(Finish.SkipHintAlpha);
        const float HintW = bManual ? 286.f : 176.f;
        const float HintH = 34.f;
        const float HintX = 960.f - HintW * 0.5f;
        const float HintY = bManual
            ? FMath::Lerp(BY, BY + BH + 10.f, FMath::Clamp(Finish.BannerAlpha, 0.f, 1.f))
            : (BY + BH + 10.f);

        HP.HudBox(HintX, HintY, HintW, HintH, ScaleAlpha(RaceHud::Surface, 0.90f), 0);
        HP.HudRuleH(HintX, HintY, HintW, bManual ? RaceHud::FocusAmber : RaceHud::Rule, 1);

        const ETourGlyph ActionGlyph = TourInput::IsGamepad() ? ETourGlyph::PadA : ETourGlyph::KeyEnter;
        if (bManual)
        {
            HP.HudText(HintX + 14.f, HintY + 22.f, TourRace::FormatManualCooldownTagLabel(),
                12.5f, RaceHud::FocusAmber, -1, "Bold", false, 2, 118.f, 10.f);
            HP.HudRuleV(HintX + 134.f, HintY + 7.f, HintH - 14.f, RaceHud::Rule, 2);
            const TourInput::FPromptItem ResultsItem{
                ActionGlyph, ETourGlyph::Count, TourRace::FormatManualCooldownResultsLabel(), false
            };
            TourInput::DrawPromptStripSlate(
                HP, MakeArrayView(&ResultsItem, 1),
                (HintX + 142.f) * K, (HintY + HintH * 0.5f) * K, (HintW - 152.f) * K,
                RaceHud::Primary, 11.5f, 0.84f, 8.f, true, false, 3);
        }
        else
        {
            const TourInput::FPromptItem SkipItem{
                ActionGlyph, ETourGlyph::Count, TourRace::FormatFinishSkipLabel(), false
            };
            TourInput::DrawPromptStripSlate(
                HP, MakeArrayView(&SkipItem, 1),
                (HintX + 10.f) * K, (HintY + HintH * 0.5f) * K, (HintW - 20.f) * K,
                RaceHud::Primary, 11.5f, 0.84f, 8.f, true, false, 3);
        }
    }
}
}
