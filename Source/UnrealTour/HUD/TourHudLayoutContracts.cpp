#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourManual.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../Menu/TourCircuitDiagram.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"
#include "../Vehicle/Physics/TourBrakeSurface.h"

namespace TourHudLayout
{
ETourBrakeHeatCueState StepBrakeHeatCueHysteresis(
    ETourBrakeHeatCueState CurrentState,
    double DiscTempC,
    bool bDiscValid,
    bool bStale)
{
    if (bStale || !bDiscValid || !FMath::IsFinite(DiscTempC))
    {
        return ETourBrakeHeatCueState::Cool;
    }
    if (DiscTempC >= BrakeHeatRedEnterC)
    {
        return ETourBrakeHeatCueState::Red;
    }
    switch (CurrentState)
    {
        case ETourBrakeHeatCueState::Red:
            if (DiscTempC >= BrakeHeatRedExitC) return ETourBrakeHeatCueState::Red;
            if (DiscTempC >= BrakeHeatAmberExitC) return ETourBrakeHeatCueState::Amber;
            return ETourBrakeHeatCueState::Cool;
        case ETourBrakeHeatCueState::Amber:
            return (DiscTempC >= BrakeHeatAmberExitC)
                ? ETourBrakeHeatCueState::Amber
                : ETourBrakeHeatCueState::Cool;
        case ETourBrakeHeatCueState::Cool:
        default:
            return (DiscTempC >= BrakeHeatAmberEnterC)
                ? ETourBrakeHeatCueState::Amber
                : ETourBrakeHeatCueState::Cool;
    }
}

void ComputeOrderWindow(int32 TotalRows, int32 FocusRowIndex, int32& OutStartIndex, int32& OutDisplayCount)
{
    if (TotalRows <= 0)
    {
        OutStartIndex = 0;
        OutDisplayCount = 0;
        return;
    }
    OutDisplayCount = FMath::Min(TotalRows, MaxOrderRows);
    if (TotalRows <= MaxOrderRows)
    {
        OutStartIndex = 0;
        return;
    }
    const int32 ClampedFocus = FMath::Clamp(FocusRowIndex, 0, TotalRows - 1);
    OutStartIndex = FMath::Clamp(ClampedFocus - 3, 0, TotalRows - MaxOrderRows);
}

FTourHudRect ComputeOrderRect(
    bool bHudVisible, bool bMultiCar, int32 TotalRows,
    bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FTourHudRect Out;
    const int32 DisplayCount = bMultiCar ? FMath::Clamp(TotalRows, 0, MaxOrderRows) : 0;
    if (!bHudVisible || DisplayCount <= 0 || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    Out.X = LeftRailX;
    Out.Y = LeftRailTopY;
    Out.W = LeftRailW;
    Out.H = OrderHeaderH + float(DisplayCount) * OrderRowH;
    Out.bVisible = true;
    return Out;
}

FTourHudRect ComputeLeftFooterRect(
    bool bHudVisible, bool bMultiCar, int32 TotalRows, bool bFooterVisible,
    bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FTourHudRect Out;
    if (!bHudVisible || !bFooterVisible || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    const FTourHudRect Order = ComputeOrderRect(bHudVisible, bMultiCar, TotalRows, bInMenu, bSettingsOpen, bInspect);
    Out.X = LeftRailX;
    Out.Y = Order.bVisible ? (Order.Y + Order.H + LeftRailGap) : LeftRailTopY;
    Out.W = LeftRailW;
    Out.H = LeftFooterH;
    Out.bVisible = true;
    return Out;
}

FTourHudRect ComputeCheckeredBannerRect(
    bool bHudVisible, bool bCheckeredBannerActive,
    bool bInMenu, bool bSettingsOpen, bool bInspect,
    bool bStartLightsVisible, bool bResultsOpen)
{
    FTourHudRect Out;
    if (!bHudVisible || !bCheckeredBannerActive || bStartLightsVisible || bResultsOpen || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    Out.X = CheckeredBannerX;
    Out.Y = CheckeredBannerY;
    Out.W = CheckeredBannerW;
    Out.H = CheckeredBannerH;
    Out.bVisible = true;
    return Out;
}

FTourHudRect ComputeAlertBannerRect(
    bool bHudVisible, bool bAlertActive,
    bool bStartLightsVisible, bool bCheckeredBannerActive, bool bResultsOpen,
    bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FTourHudRect Out;
    if (!bHudVisible || !bAlertActive || bStartLightsVisible || bCheckeredBannerActive || bResultsOpen
        || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    Out.X = AlertBannerX;
    Out.Y = AlertBannerY;
    Out.W = AlertBannerW;
    Out.H = AlertBannerH;
    Out.bVisible = true;
    return Out;
}

FTourTimingRow3Layout ComputeTimingRow3Layout(
    double TotalPenaltyS, bool bQualifyingMode, bool bNextLapInvalid, int32 TrackLimitWarnings)
{
    FTourTimingRow3Layout Out;
    // Timing footer band: (1528, 136, 360, 32), right edge 1888, 16 px padding -> x = 1544..1872.
    Out.BestLabelRect = {1544.f, 141.f, 54.f, 22.f, true};

    if (FMath::IsFinite(TotalPenaltyS) && TotalPenaltyS > 0.05)
    {
        Out.bShowPenalty = true;
        Out.RightBadgeText = FormatPenaltySecondsDetailed(TotalPenaltyS);
        Out.RightBadgeRect = {1790.f, 141.f, 82.f, 22.f, true};
        Out.BestValueRect = {1602.f, 141.f, 180.f, 22.f, true};
    }
    else if (bQualifyingMode && bNextLapInvalid)
    {
        Out.bShowNextLapInvalid = true;
        Out.RightBadgeText = NextLapInvalidLabel();
        Out.RightBadgeRect = {1738.f, 141.f, 134.f, 22.f, true};
        Out.BestValueRect = {1602.f, 141.f, 130.f, 22.f, true};
    }
    else if (!bQualifyingMode && TrackLimitWarnings > 0)
    {
        const int32 ClampedStrikes = FMath::Clamp(TrackLimitWarnings, 1, TourRaceRules::WarningStrikeLimit);
        Out.bShowTrackLimitStrikes = true;
        Out.bFinalStrikeWarning = (TrackLimitWarnings >= TourRaceRules::WarningStrikeLimit);
        Out.RightBadgeText = FString::Printf(TEXT("TL %d/%d"), ClampedStrikes, TourRaceRules::WarningStrikeLimit);
        Out.RightBadgeRect = {1800.f, 141.f, 72.f, 22.f, true};
        Out.BestValueRect = {1602.f, 141.f, 190.f, 22.f, true};
    }
    else
    {
        Out.BestValueRect = {1602.f, 141.f, 270.f, 22.f, true};
    }
    return Out;
}

FTourStandingsPenaltyLayout ComputeStandingsRowPenaltyLayout(
    float RowY, double TotalPenaltyS)
{
    FTourStandingsPenaltyLayout Out;
    const float RowH = OrderRowDesignH; // 38.f
    if (FMath::IsFinite(TotalPenaltyS) && TotalPenaltyS > 0.05)
    {
        Out.bShowPenalty = true;
        Out.PenaltyText = FormatPenaltySecondsCompact(TotalPenaltyS);
        Out.DriverCodeRect = {116.f, RowY, 44.f, RowH, true};
        Out.PenaltyPillRect = {164.f, RowY + 10.f, 38.f, 18.f, true};
        Out.GapRect = {206.f, RowY, 80.f, RowH, true};
    }
    else
    {
        Out.DriverCodeRect = {116.f, RowY, 54.f, RowH, true};
        Out.PenaltyPillRect = {0.f, 0.f, 0.f, 0.f, false};
        Out.GapRect = {176.f, RowY, 110.f, RowH, true};
    }
    return Out;
}

FTourHudAlert EvaluateActiveAlert(
    bool bWrongWay, bool bIsGT3, bool bStale,
    double BrakeFadeMin, bool bBrakeWarning,
    bool bWheelLockHeld, bool bRecovering,
    bool bLapInvalidAlertActive,
    bool bQualifyingMode,
    bool bFinalLapBannerActive,
    const TourRaceRules::FStewardEvent* StewardEvent)
{
    return EvaluateActiveAlert(
        bWrongWay, bIsGT3, bStale,
        BrakeFadeMin, bBrakeWarning,
        bWheelLockHeld, bRecovering,
        bLapInvalidAlertActive,
        bQualifyingMode,
        bFinalLapBannerActive,
        StewardEvent,
        nullptr);
}

FTourHudAlert EvaluateActiveAlert(
    bool bWrongWay, bool bIsGT3, bool bStale,
    double BrakeFadeMin, bool bBrakeWarning,
    bool bWheelLockHeld, bool bRecovering,
    bool bLapInvalidAlertActive,
    bool bQualifyingMode,
    bool bFinalLapBannerActive,
    const TourRaceRules::FStewardEvent* StewardEvent,
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals,
    const FTourFastestLapToast* FastestLapToast)
{
    (void)bIsGT3;
    using TourCircuitSignals::EFiaFlagState;
    constexpr float FullBlink = TourCircuitSignals::FConfig::BlinkHighValue;

    const bool bHasSteward = (StewardEvent != nullptr) && StewardEvent->IsActive();
    const bool bHasLiveSignals = (LiveSignals != nullptr)
        && LiveSignals->bValid
        && !LiveSignals->bInMenuShowcase
        && !LiveSignals->bStartHoldActive
        && (LiveSignals->GlobalFlag != EFiaFlagState::Checkered)
        && (LiveSignals->FocusCarFlag != EFiaFlagState::Checkered);
    const float LiveBlink01 = (bHasLiveSignals && FMath::IsFinite(LiveSignals->BlinkPhase01))
        ? FMath::Clamp(LiveSignals->BlinkPhase01, 0.f, 1.f)
        : FullBlink;

    // Priority 1: Wrong Way (Critical Red) — Owner rule: 100% English-only on in-race HUD.
    if (bWrongWay)
    {
        return {ETourHudAlertKind::WrongWay,
            TEXT("WRONG WAY"),
            ETourHudAlertTone::Critical, true, false, EFiaFlagState::Off, FullBlink};
    }
    // Priority 2: Brake Fade / Brake Temp (Critical Red — GT3 & SU7 Ultra EV parity via named threshold).
    if (!bStale && FMath::IsFinite(BrakeFadeMin) && BrakeFadeMin < BrakeFadeAlertThreshold)
    {
        return {ETourHudAlertKind::BrakeFade,
            TEXT("BRAKE FADE"),
            ETourHudAlertTone::Critical, true, false, EFiaFlagState::Off, FullBlink};
    }
    if (!bStale && bBrakeWarning)
    {
        return {ETourHudAlertKind::BrakeTemp,
            TEXT("BRAKE TEMP"),
            ETourHudAlertTone::Critical, true, false, EFiaFlagState::Off, FullBlink};
    }
    // Priority 3: FIA Local Double Yellow / Single Yellow (RFC Section 3.2, 100% English-only)
    if (bHasLiveSignals
        && (LiveSignals->FocusCarFlag == EFiaFlagState::DoubleYellow
            || LiveSignals->FocusCarFlag == EFiaFlagState::Yellow))
    {
        const bool bDouble = (LiveSignals->FocusCarFlag == EFiaFlagState::DoubleYellow);
        const int32 SecNum = int32(LiveSignals->FocusCarFlagSector);
        const bool bHasSector = (SecNum >= 1 && SecNum <= TourCircuitSignals::SectorCount);
        const FString Headline = bDouble
            ? (bHasSector ? FString::Printf(TEXT("DOUBLE YELLOW \u00B7 S%d"), SecNum) : FString(TEXT("DOUBLE YELLOW")))
            : (bHasSector ? FString::Printf(TEXT("YELLOW FLAG \u00B7 S%d"), SecNum) : FString(TEXT("YELLOW FLAG")));
        return {
            bDouble ? ETourHudAlertKind::DoubleYellowFlag : ETourHudAlertKind::YellowFlag,
            Headline,
            ETourHudAlertTone::FiaYellow,
            false,
            false,
            LiveSignals->FocusCarFlag,
            LiveBlink01
        };
    }
    // Priority 4: Track Limit Penalty (CORNER CUT · +5.0s / TRACK LIMIT · +3.0s / +5.0s)
    if (bHasSteward && StewardEvent->IsPenalty())
    {
        const bool bSevere = (StewardEvent->Verdict == TourRaceRules::EStewardVerdict::SevereCutPenalty5s);
        return {ETourHudAlertKind::TrackLimitPenalty,
            TourRaceRules::FormatVerdictHeadline(*StewardEvent),
            bSevere ? ETourHudAlertTone::Critical : ETourHudAlertTone::Caution,
            bSevere, false, EFiaFlagState::Off, FullBlink};
    }
    // Priority 5: Final Lap (FINAL LAP, unified Focus Amber)
    if (bFinalLapBannerActive)
    {
        return {ETourHudAlertKind::FinalLap,
            FinalLapLabel(),
            ETourHudAlertTone::Lime, false, false, EFiaFlagState::Off, FullBlink};
    }
    // Priority 6: FIA Blue Flag (lapped car or qualifying out-lap yield, 100% English-only)
    if (bHasLiveSignals && (LiveSignals->FocusCarFlag == EFiaFlagState::Blue || LiveSignals->bFocusCarBlueFlag))
    {
        return {ETourHudAlertKind::BlueFlag,
            TEXT("BLUE FLAG"),
            ETourHudAlertTone::FiaBlue, false, false, EFiaFlagState::Blue, FullBlink};
    }
    // Priority 7: Track Limit Warning (1/3, 2/3, 3/3 Final Warning with B&W Flag)
    if (bHasSteward && StewardEvent->IsWarning())
    {
        const bool bFinalWarn = (StewardEvent->Verdict == TourRaceRules::EStewardVerdict::Warning3Final);
        return {ETourHudAlertKind::TrackLimitWarning,
            TourRaceRules::FormatVerdictHeadline(*StewardEvent),
            ETourHudAlertTone::Caution, false, bFinalWarn, EFiaFlagState::Off, FullBlink};
    }
    // Priority 8: Wheel Lock / Recovery
    if (!bStale && bWheelLockHeld)
    {
        return {ETourHudAlertKind::WheelLock,
            TEXT("LOCK"),
            ETourHudAlertTone::Caution, false, false, EFiaFlagState::Off, FullBlink};
    }
    if (bRecovering)
    {
        return {ETourHudAlertKind::Recovery,
            TEXT("RECOVERY"),
            ETourHudAlertTone::Caution, false, false, EFiaFlagState::Off, FullBlink};
    }
    // Priority 9: FIA Slippery Surface (3.0 s dry->wet toast) / Green Flag Clear (1.8 s post-yellow toast)
    if (bHasLiveSignals)
    {
        const bool bSlipperyActive = (LiveSignals->FocusCarFlag == EFiaFlagState::SurfaceSlippery)
            || (FMath::IsFinite(LiveSignals->SlipperyToastRemainS) && LiveSignals->SlipperyToastRemainS > 0.f);
        if (bSlipperyActive)
        {
            return {ETourHudAlertKind::SlipperySurface,
                TEXT("SLIPPERY SURFACE"),
                ETourHudAlertTone::FiaYellow, false, false, EFiaFlagState::SurfaceSlippery, FullBlink};
        }
        const bool bGreenClearActive = (LiveSignals->FocusCarFlag == EFiaFlagState::Green)
            || (FMath::IsFinite(LiveSignals->GreenClearToastRemainS) && LiveSignals->GreenClearToastRemainS > 0.f);
        if (bGreenClearActive)
        {
            return {ETourHudAlertKind::GreenFlagClear,
                TEXT("GREEN FLAG \u00B7 CLEAR"),
                ETourHudAlertTone::FiaGreen, false, false, EFiaFlagState::Green, FullBlink};
        }
    }
    // Priority 10: Lap Invalid / Next Lap Invalid (Qualifying only) & Off Track · No Time Gained
    if (bQualifyingMode)
    {
        if (bHasSteward && StewardEvent->IsQualifyingInvalid())
        {
            return {ETourHudAlertKind::LapInvalid,
                TourRaceRules::FormatVerdictHeadline(*StewardEvent),
                ETourHudAlertTone::Caution, false, false, EFiaFlagState::Off, FullBlink};
        }
        if (bLapInvalidAlertActive)
        {
            return {ETourHudAlertKind::LapInvalid,
                TEXT("LAP INVALID"),
                ETourHudAlertTone::Caution, false, false, EFiaFlagState::Off, FullBlink};
        }
    }
    if (bHasSteward && StewardEvent->Verdict == TourRaceRules::EStewardVerdict::OffTrackNoGain)
    {
        return {ETourHudAlertKind::OffTrackNoGain,
            TourRaceRules::FormatVerdictHeadline(*StewardEvent),
            ETourHudAlertTone::Neutral, false, false, EFiaFlagState::Off, FullBlink};
    }
    // Priority 11: Live Overall Fastest Lap (Purple #C084FC) — strictly below all FIA Flags, Penalties & Safety Alerts.
    if (FastestLapToast != nullptr && FastestLapToast->bActive && FastestLapToast->RemainingS > 0.f
        && FMath::IsFinite(FastestLapToast->LapTimeS) && FastestLapToast->LapTimeS > 1.0)
    {
        const int32 TotalMs = FMath::Max(1, FMath::RoundToInt(FastestLapToast->LapTimeS * 1000.0));
        const FString TimeStr = FString::Printf(TEXT("%d:%02d.%03d"), TotalMs / 60000, (TotalMs / 1000) % 60, TotalMs % 1000);
        const FString CodeClean = FastestLapToast->DriverCode.TrimStartAndEnd().ToUpper();
        const FString Headline = CodeClean.IsEmpty()
            ? FString::Printf(TEXT("FASTEST LAP \u00B7 %s"), *TimeStr)
            : FString::Printf(TEXT("FASTEST LAP %s \u00B7 %s"), *CodeClean, *TimeStr);
        return {ETourHudAlertKind::FastestLap,
            Headline,
            ETourHudAlertTone::FiaPurple, false, false, EFiaFlagState::Off, FullBlink};
    }
    return {};
}

FTourHudStripRect ComputeInstrumentStripRect(
    float VirtualW, float VirtualH,
    bool bHudVisible, bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FTourHudStripRect Out;
    if (!bHudVisible || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    if (VirtualW < SafeFrameW || VirtualH < SafeFrameH)
    {
        VirtualW = FMath::Max(VirtualW, SafeFrameW);
        VirtualH = FMath::Max(VirtualH, SafeFrameH);
    }
    Out.X = StripX;
    Out.Y = StripY;
    Out.W = StripW;
    Out.H = StripH;
    Out.LeftWingX = StripX;
    Out.LeftWingW = LeftWingW;
    Out.CenterClusterX = CenterClusterX;
    Out.CenterClusterW = CenterClusterW;
    Out.RightWingX = RightWingX;
    Out.RightWingW = RightWingW;
    Out.bVisible = true;
    return Out;
}

int32 ComputeSuggestedTargetGear(
    bool bIsGT3,
    double TargetKph,
    int32 CurrentGear,
    double WheelRadiusM,
    double FinalDrive,
    const double (&GearRatios)[6],
    double RedlineRpm)
{
    if (!bIsGT3 || CurrentGear <= 1) return 0;
    if (!FMath::IsFinite(TargetKph) || TargetKph <= 0.) return 0;
    if (!FMath::IsFinite(WheelRadiusM) || WheelRadiusM <= 0.) return 0;
    if (!FMath::IsFinite(FinalDrive) || FinalDrive <= 0.) return 0;
    if (!FMath::IsFinite(RedlineRpm) || RedlineRpm <= 0.) return 0;

    const double WheelRpm = (TargetKph / 3.6) * 60.0 / (2.0 * UE_DOUBLE_PI * WheelRadiusM);
    const double MaxRpm = 0.90 * RedlineRpm;
    for (int32 Gear = 1; Gear <= 6; ++Gear)
    {
        const double Ratio = GearRatios[Gear - 1];
        if (!FMath::IsFinite(Ratio) || Ratio <= 0.) return 0;
        const double EngineRpm = WheelRpm * FinalDrive * Ratio;
        if (EngineRpm <= MaxRpm)
        {
            return (Gear < CurrentGear) ? Gear : 0;
        }
    }
    return 0;
}

ETourBrakeCuePhase EvaluateBrakeCuePhase(
    bool bVisible,
    const TourDrive::FBrakeCue& Cue,
    double SpeedKph,
    float BrakeInput,
    bool bAbsActive)
{
    if (!bVisible || Cue.Turn <= 0 || !FMath::IsFinite(Cue.TargetKph) || Cue.TargetKph <= 0. || !FMath::IsFinite(Cue.MarginM))
    {
        return ETourBrakeCuePhase::Idle;
    }
    if (Cue.bBrake)
    {
        const bool bResponding = (BrakeInput >= 0.20f) || bAbsActive;
        if (bResponding)
        {
            return ETourBrakeCuePhase::BrakeResponding;
        }
        // Pillar 4: reserve pulsing BrakeUrgent strictly for genuine late braking
        // (MarginM < UrgentLateMarginM = -8.0 m without braking); on-time cue uses crisp BrakeOptimal.
        return (Cue.MarginM < TourBrakePlanner::BrakeCueCalibration::UrgentLateMarginM)
            ? ETourBrakeCuePhase::BrakeUrgent
            : ETourBrakeCuePhase::BrakeOptimal;
    }
    const double SpeedMps = FMath::IsFinite(SpeedKph) ? FMath::Max(0., SpeedKph / 3.6) : 0.;
    const double HorizonM = (Cue.PrepareHorizonM > 1.0 && FMath::IsFinite(Cue.PrepareHorizonM))
        ? Cue.PrepareHorizonM
        : FMath::Clamp(
            TourBrakePlanner::BrakeCueCalibration::PrepareTimeHorizonS * SpeedMps,
            TourBrakePlanner::BrakeCueCalibration::PrepareHorizonMinM,
            TourBrakePlanner::BrakeCueCalibration::PrepareHorizonMaxM);
    if (Cue.MarginM > HorizonM)
    {
        return ETourBrakeCuePhase::Idle;
    }
    const double SpeedExcessKph = TourBrakePlanner::BrakeCueCalibration::BrakeSpeedExcessMps * 3.6;
    if (Cue.MarginM > 0. && FMath::IsFinite(SpeedKph) && SpeedKph > Cue.TargetKph + SpeedExcessKph)
    {
        return ETourBrakeCuePhase::Prepare;
    }
    return ETourBrakeCuePhase::Advisory;
}

float ComputeBrakePrepareProgress(
    const TourDrive::FBrakeCue& Cue,
    double SpeedKph)
{
    if (Cue.Turn <= 0 || !FMath::IsFinite(Cue.MarginM))
    {
        return 0.f;
    }
    if (Cue.bBrake || Cue.MarginM <= 0.)
    {
        return 1.f;
    }
    const double SpeedMps = FMath::IsFinite(SpeedKph) ? FMath::Max(0., SpeedKph / 3.6) : 0.;
    const double HorizonM = (Cue.PrepareHorizonM > 1.0 && FMath::IsFinite(Cue.PrepareHorizonM))
        ? Cue.PrepareHorizonM
        : FMath::Clamp(
            TourBrakePlanner::BrakeCueCalibration::PrepareTimeHorizonS * SpeedMps,
            TourBrakePlanner::BrakeCueCalibration::PrepareHorizonMinM,
            TourBrakePlanner::BrakeCueCalibration::PrepareHorizonMaxM);
    return FMath::Clamp(float(1.0 - Cue.MarginM / FMath::Max(1.0, HorizonM)), 0.f, 1.f);
}

FString FormatSignedSteerDeg(double SteerDeg)
{
    if (!FMath::IsFinite(SteerDeg)) return TEXT("\u2014\u00B0");
    const int32 Rounded = FMath::RoundToInt(SteerDeg);
    if (Rounded > 0) return FString::Printf(TEXT("+%d\u00B0"), Rounded);
    if (Rounded < 0) return FString::Printf(TEXT("-%d\u00B0"), -Rounded);
    return TEXT("0\u00B0");
}

FTourHudV4Palette GetHudV4Palette()
{
    FTourHudV4Palette Out;
    Out.NormalBg      = FLinearColor::FromSRGBColor(FColor( 21,  21,  23, 255)); // #151517
    Out.HeaderBg      = FLinearColor::FromSRGBColor(FColor( 35,  35,  38, 255)); // #232326
    Out.RuleBorder    = FLinearColor::FromSRGBColor(FColor( 65,  65,  68, 255)); // #414144
    Out.PedalSocket   = FLinearColor::FromSRGBColor(FColor(  9,   9,   9, 255)); // #090909
    Out.PrepareStartBg = FLinearColor::FromSRGBColor(FColor( 48,  23,  28, 255)); // #30171C (Option A p=0.0)
    Out.PrepareMidBg   = FLinearColor::FromSRGBColor(FColor( 73,  20,  28, 255)); // #49141C (Option A p=0.5)
    Out.PrepareBg      = Out.PrepareMidBg;                                        // #49141C (Option A mid alias)
    Out.BrakeBg        = FLinearColor::FromSRGBColor(FColor( 98,  15,  27, 255)); // #620F1B (Option A p=1.0 / Optimal / Responding)
    Out.BrakeUrgentBg  = FLinearColor::FromSRGBColor(FColor(108,  16,  29, 255)); // #6C101D (Option A BrakeUrgent M < -8 m)
    Out.BrakeCell     = FLinearColor::FromSRGBColor(FColor(212,  34,  48, 255)); // #D42230
    Out.Primary       = FLinearColor::FromSRGBColor(FColor(250, 249, 245, 255)); // #FAF9F5
    Out.Secondary     = FLinearColor::FromSRGBColor(FColor(193, 191, 185, 255)); // #C1BFB9
    Out.PendingSector = FLinearColor::FromSRGBColor(FColor(101, 101, 104, 255)); // #656568
    Out.FocusAmber    = FLinearColor::FromSRGBColor(FColor(255, 189,  67, 255)); // #FFBD43
    Out.Positive      = FLinearColor::FromSRGBColor(FColor(145, 206, 115, 255)); // #91CE73
    Out.Caution       = FLinearColor::FromSRGBColor(FColor(255, 188, 135, 255)); // #FFBC87
    Out.Critical      = FLinearColor::FromSRGBColor(FColor(255, 104,  88, 255)); // #FF6858
    Out.AbsActiveBg   = FLinearColor::FromSRGBColor(FColor(110,  70,  20, 255)); // #6E4614
    Out.RuleTrack     = FLinearColor::FromSRGBColor(FColor(255, 255, 255,  64)); // #FFFFFF40
    Out.GRings        = FLinearColor::FromSRGBColor(FColor(255, 255, 255, 117)); // #FFFFFF75
    Out.GCrosshair    = FLinearColor::FromSRGBColor(FColor(255, 255, 255, 101)); // #FFFFFF65
    Out.CueBed        = FLinearColor::FromSRGBColor(FColor(  0,   0,   0,  68)); // #00000044
    Out.MapRibbon     = FLinearColor::FromSRGBColor(FColor(222, 221, 215, 255)); // #DEDDD7
    Out.StartRedLens  = FLinearColor::FromSRGBColor(FColor(229,  37,  42, 255)); // #E5252A
    return Out;
}

FLinearColor SelectHudV4BackgroundColor(ETourBrakeCuePhase Phase, float PrepareProgress)
{
    const FTourHudV4Palette Pal = GetHudV4Palette();
    switch (Phase)
    {
        case ETourBrakeCuePhase::Prepare:
        {
            // Owner-approved Option A (Wine Red Progressive): piecewise linear interpolation in linear RGB
            // across p=0.0 (#30171C) -> p=0.5 (#49141C) -> p=1.0 (#620F1B).
            const float P = FMath::IsFinite(PrepareProgress) ? FMath::Clamp(PrepareProgress, 0.f, 1.f) : 0.f;
            FLinearColor Out = (P <= 0.5f)
                ? FMath::Lerp(Pal.PrepareStartBg, Pal.PrepareMidBg, P * 2.f)
                : FMath::Lerp(Pal.PrepareMidBg, Pal.BrakeBg, (P - 0.5f) * 2.f);
            Out.A = 1.f;
            return Out;
        }
        case ETourBrakeCuePhase::BrakeUrgent:
            return Pal.BrakeUrgentBg;
        case ETourBrakeCuePhase::BrakeOptimal:
        case ETourBrakeCuePhase::BrakeResponding:
            return Pal.BrakeBg;
        case ETourBrakeCuePhase::Idle:
        case ETourBrakeCuePhase::Advisory:
        default:
            return Pal.NormalBg;
    }
}

FString FormatV4TurnNumber(int32 Turn)
{
    if (Turn <= 0) return FString();
    return FString::Printf(TEXT("%02d"), Turn);
}

FString FormatV4PrepareAction(double MarginM)
{
    // Owner rule: No Chinese text anywhere on the in-race HUD.
    if (!FMath::IsFinite(MarginM))
    {
        return TEXT("BRAKE IN -- m");
    }
    const int32 DistM = FMath::Max(1, FMath::CeilToInt(MarginM));
    return FString::Printf(TEXT("BRAKE IN %d m"), DistM);
}

FString FormatV4TargetKph(double TargetKph)
{
    if (!FMath::IsFinite(TargetKph) || TargetKph <= 0.0) return TEXT("\u2014");
    return FString::FromInt(FMath::RoundToInt32(TargetKph));
}

FString FormatV4NextGear(int32 SuggestedGear)
{
    if (SuggestedGear <= 0) return FString();
    return FString::Printf(TEXT("NEXT GEAR  %d"), SuggestedGear);
}

FTourPedalModulationView EvaluatePedalModulationView(const FTourPedalModulationInput& In)
{
    FTourPedalModulationView Out;
    if (In.bStale)
    {
        return Out;
    }

    auto SanitizeUnit = [](double V, double Fallback) -> double
    {
        return FMath::IsFinite(V) ? FMath::Clamp(V, 0.0, 1.0) : Fallback;
    };

    const double RawBrake = SanitizeUnit(In.RawBrakeInput, 0.0);
    const double RawThrottle = SanitizeUnit(In.RawThrottleInput, 0.0);
    const double AbsScale = SanitizeUnit(In.MeanAbsScale, 1.0);
    const double TcCut = SanitizeUnit(In.TcCutFraction, 0.0);
    const double ShiftBlip = In.bIsGT3 ? SanitizeUnit(In.ShiftBlip, 0.0) : 0.0;

    // 1. BRK bar: raw pedal demand vs ABS-modulated hydraulic output.
    Out.RawBrakeHeight = float(RawBrake);
    const bool bAbsLive = In.bAbsArmed && In.bAbsActive && (RawBrake > 0.01);
    Out.bAbsActive = bAbsLive;
    const double EffBrake = bAbsLive ? FMath::Clamp(RawBrake * AbsScale, 0.0, RawBrake) : RawBrake;
    Out.EffectiveBrakeHeight = float(EffBrake);
    Out.AbsGhostBottom = Out.EffectiveBrakeHeight;
    Out.AbsGhostTop = Out.RawBrakeHeight;
    Out.bShowAbsSplit = bAbsLive && ((Out.RawBrakeHeight - Out.EffectiveBrakeHeight) > 0.012f);

    // 2. THR bar: post-TC delivered green vs amber TCS cut segment.
    Out.RawThrottleHeight = float(RawThrottle);
    const bool bTcLive = In.bTcArmed && In.bTcActive && (RawThrottle > 0.01);
    Out.bTcActive = bTcLive;
    Out.bTcIgnitionCutPulse = bTcLive && In.bIsGT3 && In.bTcIgnitionCutPulse;
    const double EffThrottle = bTcLive ? FMath::Clamp(RawThrottle * (1.0 - TcCut), 0.0, RawThrottle) : RawThrottle;
    Out.EffectiveThrottleHeight = float(EffThrottle);
    Out.TcCutBottom = Out.EffectiveThrottleHeight;
    Out.TcCutTop = Out.RawThrottleHeight;
    Out.bShowTcCut = bTcLive && ((Out.RawThrottleHeight - Out.EffectiveThrottleHeight) > 0.010f);

    // 3. GT3 downshift auto-blip transient bar on THR column.
    constexpr float BlipMinVisible = 0.02f;
    const float BlipHeight = float(ShiftBlip);
    if (In.bIsGT3 && BlipHeight > BlipMinVisible && BlipHeight > Out.EffectiveThrottleHeight + 0.005f)
    {
        Out.bShowShiftBlip = true;
        Out.BlipBottom = Out.EffectiveThrottleHeight;
        Out.BlipTop = BlipHeight;
    }

    return Out;
}

FString FormatLapHeader(int32 CurrentLap, int32 TotalLaps)
{
    if (TotalLaps > 0)
    {
        const int32 ClampedLap = FMath::Clamp(CurrentLap, 1, TotalLaps);
        return FString::Printf(TEXT("LAP %d / %d"), ClampedLap, TotalLaps);
    }
    const int32 SafeLap = FMath::Max(1, CurrentLap);
    return FString::Printf(TEXT("LAP %02d"), SafeLap);
}

FString FormatPenaltySecondsDetailed(double TotalPenaltyS)
{
    if (!FMath::IsFinite(TotalPenaltyS) || TotalPenaltyS <= 0.05) return FString();
    return FString::Printf(TEXT("+%.1fs"), TotalPenaltyS);
}

FString FormatPenaltySecondsCompact(double TotalPenaltyS)
{
    if (!FMath::IsFinite(TotalPenaltyS) || TotalPenaltyS <= 0.05) return FString();
    const int32 Rounded = FMath::RoundToInt(TotalPenaltyS);
    if (FMath::Abs(TotalPenaltyS - double(Rounded)) < 0.05)
    {
        return FString::Printf(TEXT("+%ds"), FMath::Max(1, Rounded));
    }
    return FString::Printf(TEXT("+%.1fs"), TotalPenaltyS);
}

FString FormatCheckeredBannerText(bool bSpectate, int32 Rank)
{
    if (bSpectate)
    {
        return TEXT("CHECKERED FLAG \u00B7 FINISH");
    }
    const int32 SafeRank = FMath::Max(1, Rank);
    return FString::Printf(TEXT("CHECKERED FLAG \u00B7 P%d"), SafeRank);
}

const TCHAR* FinalLapLabel()
{
    return TEXT("FINAL LAP");
}

const TCHAR* NextLapInvalidLabel()
{
    return TEXT("NEXT LAP INVALID");
}

const TCHAR* BestLapLabel()
{
    return TEXT("BEST");
}

const TCHAR* RecoverToTrackActionLabel()
{
    return TEXT("RECOVER TO TRACK");
}

const TCHAR* BrakeTurnLabel()
{
    return TEXT("TURN");
}

const TCHAR* BrakeTargetLabel()
{
    return TEXT("TARGET");
}

const TCHAR* BrakeCueLabel()
{
    return TEXT("BRAKE");
}

const TCHAR* OverRevProtectLabel()
{
    return TEXT("PROTECT");
}

const TCHAR* StandingsGapLabel()
{
    return TEXT("GAP");
}

const TCHAR* SpectateModeLabel()
{
    return TEXT("SPECTATE");
}

const TCHAR* ExitSpectateLabel()
{
    return TEXT("EXIT");
}

const TCHAR* ExitAutoDriveLabel()
{
    return TEXT("EXIT AI");
}

FTourHudRect ComputeSpectateFocusBadgeRect(
    bool bHudVisible, bool bSpectateMode, bool bIsAiView,
    bool bInMenu, bool bSettingsOpen, bool bInspect, bool bResultsOpen)
{
    if (!bHudVisible || !bSpectateMode || !bIsAiView || bInMenu || bSettingsOpen || bInspect || bResultsOpen)
    {
        return {};
    }
    return FTourHudRect{
        SpectateFocusDesignX * DesignToSlate,
        SpectateFocusDesignY * DesignToSlate,
        SpectateFocusDesignW * DesignToSlate,
        SpectateFocusDesignH * DesignToSlate,
        true
    };
}

FString FormatStandingsDriverCode(const TourRace::FDriverIdentity& Identity)
{
    // Owner rule: No Chinese text on the in-race HUD (always use crisp English 3-letter broadcast codes).
    if (Identity.Role == TourRace::ECarRole::Human)
    {
        return FString(TEXT("PLY"));
    }
    return Identity.ShortCode;
}

FString FormatSpectateFocusDriverName(
    const FString& DisplayName, TourAI::EDriverArchetype /*Archetype*/, const FString& /*DisplayNameZh*/)
{
    // Owner rule: No Chinese text on the in-race HUD (always render English uppercase driver name).
    return DisplayName.TrimStartAndEnd().ToUpper();
}

FString FormatSpectateFocusArchetypeTag(TourAI::EDriverArchetype Archetype, bool bCustomDriverDNA)
{
    // Owner rule: No Chinese text on the in-race HUD (always render English archetype tags).
    if (bCustomDriverDNA)
    {
        return FString(TEXT("CUSTOM"));
    }
    using TourAI::EDriverArchetype;
    switch (Archetype)
    {
    case EDriverArchetype::PrecisionPace:     return FString(TEXT("U-MOMENTUM"));
    case EDriverArchetype::ApexHunter:        return FString(TEXT("V-BRAKER"));
    case EDriverArchetype::DefensiveWall:     return FString(TEXT("IRON WALL"));
    case EDriverArchetype::QualifyingCharger: return FString(TEXT("CHARGER"));
    case EDriverArchetype::TireWhisperer:     return FString(TEXT("TIRE CARE"));
    case EDriverArchetype::SwitchbackArtist:  return FString(TEXT("SWITCHBACK"));
    case EDriverArchetype::Opportunist:       return FString(TEXT("OPPORTUNIST"));
    case EDriverArchetype::Balanced:
    default:                                  return FString(TEXT("STRATEGIST"));
    }
}

FString FormatSpectateFocusLine(
    const FString& DisplayName, TourAI::EDriverArchetype Archetype, bool bCustomDriverDNA,
    const FString& DisplayNameZh)
{
    const FString DriverStr = FormatSpectateFocusDriverName(DisplayName, Archetype, DisplayNameZh);
    const FString TagStr = FormatSpectateFocusArchetypeTag(Archetype, bCustomDriverDNA);
    return FString::Printf(TEXT("%s  \u00B7  %s"), *DriverStr, *TagStr);
}
}

namespace TourUI
{
FEvPowerRailView EvaluateEvPowerRailView(double DcKw, bool bStale)
{
    FEvPowerRailView Out;
    const bool bValid = !bStale && FMath::IsFinite(DcKw);
    const double Kw = bValid ? DcKw : 0.0;
    const int32 Rounded = FMath::RoundToInt32(Kw);
    constexpr double DrivePeakKw = TourUltra::FSpec::PeakW * 0.001; // 1330 kW
    constexpr double RegenPeakKw = (TourUltra::FSpec::PeakRegenW * TourUltra::FSpec::RegenEfficiency) * 0.001; // 320 kW
    Out.bValid = bValid;
    Out.RoundedKw = Rounded;
    Out.bRegen = bValid && (Rounded < 0);
    if (!bValid || Rounded == 0)
    {
        Out.SignedFrac = 0.f;
    }
    else
    {
        Out.SignedFrac = FMath::Clamp(float(Kw / (Rounded < 0 ? RegenPeakKw : DrivePeakKw)), -1.f, 1.f);
    }
    return Out;
}

bool ShouldShowWheelWaterLiftCue(double HydroplaneFactor, bool bHydroplaneValid, bool bStale)
{
    return !bStale
        && bHydroplaneValid
        && FMath::IsFinite(HydroplaneFactor)
        && HydroplaneFactor >= 0.0
        && HydroplaneFactor <= 1.0
        && (HydroplaneFactor > TourBrakeSurface::Constants::HydroplaneWarnFactor);
}

FDrivingLeftWingCuesView EvaluateDrivingLeftWingCuesView(const FTourTelemetry& Data)
{
    FDrivingLeftWingCuesView Out;
    const bool bStale = Data.IsStale();
    constexpr float OX = TourHudLayout::StripDesignX;
    constexpr float OY = TourHudLayout::StripDesignY;

    for (int32 I = 0; I < 4; ++I)
    {
        const float CellX = OX + DrivingWingHud::CellOriginLocalX + DrivingWingHud::CellPitchX * float(I % 2);
        const float CellY = OY + DrivingWingHud::CellOriginLocalY + DrivingWingHud::CellPitchY * float(I / 2);

        const auto& Tyre = Data.Tires[I];
        const bool bUsable = !bStale && Tyre.bUsageValid && FMath::IsFinite(Tyre.Usage);
        Out.bUsageValid[I] = bUsable;
        Out.RibFillHeightPx[I] = bUsable
            ? FMath::RoundToInt(double(DrivingWingHud::RibHeightDesign) * FMath::Clamp(Tyre.Usage, 0.0, 1.0))
            : 0;

        const auto& Snap = Data.TireDisplay[I];
        const bool bLift = ShouldShowWheelWaterLiftCue(Snap.HydroplaneFactor, Snap.bHydroplaneValid, bStale);
        Out.bWaterLiftVisible[I] = bLift;
        Out.WaterLiftBedRectsDesign[I] = {
            CellX + DrivingWingHud::WaterLiftOffsetX,
            CellY + DrivingWingHud::WaterLiftOffsetY,
            DrivingWingHud::WaterLiftW,
            DrivingWingHud::WaterLiftH,
            bLift
        };
    }

    Out.FrontBrakeState = TourHudLayout::StepBrakeHeatCueHysteresis(
        Data.BrakeHeatFrontState, Data.BrakeDiscFrontC, Data.bBrakeDiscFrontValid, bStale);
    Out.RearBrakeState = TourHudLayout::StepBrakeHeatCueHysteresis(
        Data.BrakeHeatRearState, Data.BrakeDiscRearC, Data.bBrakeDiscRearValid, bStale);
    Out.bFrontBrakeVisible = (Out.FrontBrakeState != ETourBrakeHeatCueState::Cool);
    Out.bRearBrakeVisible = (Out.RearBrakeState != ETourBrakeHeatCueState::Cool);
    Out.FrontBrakeColor = (Out.FrontBrakeState == ETourBrakeHeatCueState::Red) ? RaceHud::Critical : RaceHud::FocusAmber;
    Out.RearBrakeColor = (Out.RearBrakeState == ETourBrakeHeatCueState::Red) ? RaceHud::Critical : RaceHud::FocusAmber;

    constexpr float BrkD = DrivingWingHud::BrakeBedRadius * 2.f;
    Out.FrontBrakeBoundsDesign = {
        OX + DrivingWingHud::BrakeFrontLocalX - DrivingWingHud::BrakeBedRadius,
        OY + DrivingWingHud::BrakeFrontLocalY - DrivingWingHud::BrakeBedRadius,
        BrkD, BrkD, Out.bFrontBrakeVisible
    };
    Out.RearBrakeBoundsDesign = {
        OX + DrivingWingHud::BrakeRearLocalX - DrivingWingHud::BrakeBedRadius,
        OY + DrivingWingHud::BrakeRearLocalY - DrivingWingHud::BrakeBedRadius,
        BrkD, BrkD, Out.bRearBrakeVisible
    };
    return Out;
}

bool ShouldShowWeatherStrip(const FTourWeatherRuntimeTelemetry& Weather)
{
    const float SafeWet = FMath::IsFinite(Weather.TrackWetness) ? Weather.TrackWetness : 0.f;
    if (Weather.SelectedPreset == ETourWeather::Clear
        && Weather.CurrentState == ETourResolvedWeatherState::Clear
        && !Weather.bDynamicActive
        && SafeWet <= 0.005f)
    {
        return false;
    }
    return true;
}

FTourHudRect ComputeWeatherStripRect(
    bool bHudVisible,
    const FTourWeatherRuntimeTelemetry& Weather,
    bool bInMenu, bool bSettingsOpen, bool bInspect, bool bResultsOpen)
{
    if (!bHudVisible || bInMenu || bSettingsOpen || bInspect || bResultsOpen || !ShouldShowWeatherStrip(Weather))
    {
        return {};
    }
    return FTourHudRect{
        WeatherHud::StripX,
        WeatherHud::StripY,
        WeatherHud::StripW,
        WeatherHud::StripH,
        true
    };
}

FWeatherStripView EvaluateWeatherStripView(const FTourWeatherRuntimeTelemetry& Weather)
{
    FWeatherStripView Out;
    Out.bVisible = ShouldShowWeatherStrip(Weather);
    Out.CurrentState = Weather.CurrentState;
    Out.bIsRainState = TourAtmosphere::IsRainWeatherState(Weather.CurrentState);

    const float SafeWet = FMath::IsFinite(Weather.TrackWetness) ? FMath::Clamp(Weather.TrackWetness, 0.f, 1.f) : 0.f;
    const float SafeDepth = FMath::IsFinite(Weather.WaterDepthMm) ? FMath::Clamp(Weather.WaterDepthMm, 0.f, 12.f) : 0.f;
    Out.WetnessProgress01 = SafeWet;
    Out.WetnessTier = TourAtmosphere::ClassifyTrackWetness(SafeWet, SafeDepth);

    // Strictly English-only left segment state token (ZERO CJK under any UI locale).
    switch (Weather.CurrentState)
    {
        case ETourResolvedWeatherState::Cloudy:    Out.StateText = TEXT("CLOUDY");   break;
        case ETourResolvedWeatherState::Overcast:  Out.StateText = TEXT("OVERCAST"); break;
        case ETourResolvedWeatherState::LightRain: Out.StateText = TEXT("LT RAIN");  break;
        case ETourResolvedWeatherState::HeavyRain: Out.StateText = TEXT("HVY RAIN"); break;
        case ETourResolvedWeatherState::Clear:
        default:                                   Out.StateText = TEXT("CLEAR");    break;
    }
    Out.StateColor = RaceHud::Primary;
    Out.AccentBarColor = Out.bIsRainState ? RaceHud::RainBlue : RaceHud::Rule;

    // Strictly English-only center segment wetness tier + water depth readout.
    switch (Out.WetnessTier)
    {
        case ETourTrackWetnessTier::Damp:
            Out.WetnessText = TEXT("DAMP");
            Out.WetnessColor = RaceHud::DampBlue;
            break;
        case ETourTrackWetnessTier::Wet:
            Out.WetnessText = (SafeDepth >= 0.05f)
                ? FString::Printf(TEXT("WET %.1fMM"), SafeDepth)
                : FString(TEXT("WET"));
            Out.WetnessColor = RaceHud::RainBlue;
            break;
        case ETourTrackWetnessTier::Soaked:
            Out.WetnessText = (SafeDepth >= 0.05f)
                ? FString::Printf(TEXT("SOAKED %.1fMM"), SafeDepth)
                : FString(TEXT("SOAKED"));
            Out.WetnessColor = RaceHud::Caution;
            break;
        case ETourTrackWetnessTier::Dry:
        default:
            Out.WetnessText = TEXT("DRY");
            Out.WetnessColor = RaceHud::Secondary;
            break;
    }

    // Strictly English-only right segment: dynamic forecast arrow when transitioning, else track temp.
    if (Weather.bDynamicActive && Weather.Trend != ETourWeatherTrend::Steady)
    {
        Out.bShowingForecast = true;
        Out.RightColor = RaceHud::FocusAmber;
        if (Weather.Trend == ETourWeatherTrend::Worsening)
        {
            switch (Weather.ForecastState)
            {
                case ETourResolvedWeatherState::HeavyRain: Out.RightText = TEXT("\u2192 HVY");  break;
                case ETourResolvedWeatherState::Overcast:  Out.RightText = TEXT("\u2192 OVRC"); break;
                case ETourResolvedWeatherState::Cloudy:    Out.RightText = TEXT("\u2192 CLDY"); break;
                case ETourResolvedWeatherState::LightRain:
                default:                                   Out.RightText = TEXT("\u2192 RAIN"); break;
            }
        }
        else
        {
            switch (Weather.ForecastState)
            {
                case ETourResolvedWeatherState::Clear:     Out.RightText = TEXT("\u2192 CLR"); break;
                case ETourResolvedWeatherState::LightRain: Out.RightText = TEXT("\u2197 LT");  break;
                case ETourResolvedWeatherState::Cloudy:
                case ETourResolvedWeatherState::Overcast:
                default:                                   Out.RightText = TEXT("\u2197 DRY"); break;
            }
        }
    }
    else
    {
        Out.bShowingForecast = false;
        Out.RightColor = RaceHud::Secondary;
        const int32 TrackTempInt = FMath::IsFinite(Weather.TrackTempC) ? FMath::RoundToInt(Weather.TrackTempC) : 25;
        Out.RightText = FString::Printf(TEXT("TRK %d\u00B0C"), TrackTempInt);
    }

    Out.StripRectDesign     = {WeatherHud::StripDesignX,     WeatherHud::StripDesignY, WeatherHud::StripDesignW,     WeatherHud::StripDesignH, Out.bVisible};
    Out.LeftSegRectDesign   = {WeatherHud::LeftSegDesignX,   WeatherHud::StripDesignY, WeatherHud::LeftSegDesignW,   WeatherHud::StripDesignH, Out.bVisible};
    Out.CenterSegRectDesign = {WeatherHud::CenterSegDesignX, WeatherHud::StripDesignY, WeatherHud::CenterSegDesignW, WeatherHud::StripDesignH, Out.bVisible};
    Out.RightSegRectDesign  = {WeatherHud::RightSegDesignX,  WeatherHud::StripDesignY, WeatherHud::RightSegDesignW,  WeatherHud::StripDesignH, Out.bVisible};
    return Out;
}

FTireCompoundBadgeView EvaluateTireCompoundBadgeView(const FTourWeatherRuntimeTelemetry& Weather, bool bStale)
{
    FTireCompoundBadgeView Out;
    Out.bVisible = !bStale;
    Out.bIsWetCompound = (Weather.ActiveCompound == ETourTireCompound::Wet);
    Out.CompoundText = Out.bIsWetCompound ? TEXT("WET") : TEXT("SLICK");
    Out.CompoundTextColor = Out.bIsWetCompound ? RaceHud::RainBlue : RaceHud::Primary;
    Out.CompoundFillColor = Out.bIsWetCompound
        ? ScaleAlpha(RaceHud::RainBlue, 0.16f)
        : RGB(0xffffff, 22.f / 255.f);
    Out.CompoundEdgeColor = Out.bIsWetCompound ? RaceHud::RainBlue : FLinearColor(0.f, 0.f, 0.f, 0.f);
    Out.MismatchColor = RaceHud::Caution;

    if (!bStale && Weather.bCompoundMismatch)
    {
        Out.bShowMismatch = true;
        Out.MismatchText = Out.bIsWetCompound ? TEXT("HOT WET") : TEXT("LOW GRIP");
    }

    Out.BadgeRectDesign = {
        WeatherHud::TireBadgeDesignX,
        WeatherHud::TireBadgeDesignY,
        WeatherHud::TireBadgeDesignW,
        WeatherHud::TireBadgeDesignH,
        Out.bVisible
    };
    return Out;
}

const TCHAR* WindVectorToCardinal16(const FVector2D& WorldWindMps)
{
    if (!FMath::IsFinite(WorldWindMps.X) || !FMath::IsFinite(WorldWindMps.Y))
    {
        return TEXT("");
    }
    if (WorldWindMps.SizeSquared() <= 1.e-8)
    {
        return TEXT("");
    }
    // World coordinates: +X = East, -Y = North, +Y = South, -X = West.
    // Clockwise bearing from North: 0 deg = N (0, -1), 90 deg = E (+1, 0), 180 deg = S (0, +1), 270 deg = W (-1, 0).
    double BearingDeg = FMath::RadiansToDegrees(FMath::Atan2(WorldWindMps.X, -WorldWindMps.Y));
    if (BearingDeg < 0.0)
    {
        BearingDeg += 360.0;
    }
    static constexpr const TCHAR* Cardinals[16] = {
        TEXT("N"),   TEXT("NNE"), TEXT("NE"),  TEXT("ENE"),
        TEXT("E"),   TEXT("ESE"), TEXT("SE"),  TEXT("SSE"),
        TEXT("S"),   TEXT("SSW"), TEXT("SW"),  TEXT("WSW"),
        TEXT("W"),   TEXT("WNW"), TEXT("NW"),  TEXT("NNW"),
    };
    const int32 Sector = FMath::RoundToInt(BearingDeg / 22.5) & 15;
    return Cardinals[Sector];
}

FMinimapWindView EvaluateMinimapWindView(
    TourTrackRegistry::ETourCircuitId TrackId,
    const FTourWeatherRuntimeTelemetry& Weather)
{
    FMinimapWindView Out;
    Out.bVisible = true;
    Out.NorthLabel = TEXT("N");
    Out.FooterRectDesign = {
        MinimapWindHud::FooterDesignX,
        MinimapWindHud::FooterDesignY,
        MinimapWindHud::FooterDesignW,
        MinimapWindHud::FooterDesignH,
        true
    };
    Out.CompassRectDesign = {
        MinimapWindHud::DialCenterDesignX - MinimapWindHud::DialRadiusDesign - 2.f,
        MinimapWindHud::DialCenterDesignY - MinimapWindHud::DialRadiusDesign - 2.f,
        (MinimapWindHud::DialRadiusDesign + 2.f) * 2.f,
        (MinimapWindHud::DialRadiusDesign + 2.f) * 2.f,
        true
    };
    Out.WindSegRectDesign = {
        MinimapWindHud::WindSegDesignX,
        MinimapWindHud::FooterDesignY,
        MinimapWindHud::WindSegDesignW,
        MinimapWindHud::FooterDesignH,
        true
    };
    Out.WeatherSegRectDesign = {
        MinimapWindHud::WeatherSegDesignX,
        MinimapWindHud::FooterDesignY,
        MinimapWindHud::WeatherSegDesignW,
        MinimapWindHud::FooterDesignH,
        true
    };
    Out.TrackFitRectDesign = {
        MinimapWindHud::TrackFitDesignX,
        MinimapWindHud::TrackFitDesignY,
        MinimapWindHud::TrackFitDesignW,
        MinimapWindHud::TrackFitDesignH,
        true
    };

    // Ambient weather + track surface/forecast state (strictly motorsport English, 0 CJK under any locale).
    Out.WeatherState = Weather.CurrentState;
    Out.bIsRainState = TourAtmosphere::IsRainWeatherState(Weather.CurrentState);
    const float SafeWet = FMath::IsFinite(Weather.TrackWetness) ? FMath::Clamp(Weather.TrackWetness, 0.f, 1.f) : 0.f;
    const float SafeDepth = FMath::IsFinite(Weather.WaterDepthMm) ? FMath::Clamp(Weather.WaterDepthMm, 0.f, 12.f) : 0.f;
    Out.WetnessProgress01 = SafeWet;
    Out.WetnessTier = TourAtmosphere::ClassifyTrackWetness(SafeWet, SafeDepth);

    switch (Weather.CurrentState)
    {
        case ETourResolvedWeatherState::Cloudy:    Out.WeatherText = TEXT("CLOUDY");   break;
        case ETourResolvedWeatherState::Overcast:  Out.WeatherText = TEXT("OVERCAST"); break;
        case ETourResolvedWeatherState::LightRain: Out.WeatherText = TEXT("LT RAIN");  break;
        case ETourResolvedWeatherState::HeavyRain: Out.WeatherText = TEXT("HVY RAIN"); break;
        case ETourResolvedWeatherState::Clear:
        default:                                   Out.WeatherText = TEXT("CLEAR");    break;
    }
    Out.WeatherColor = Out.bIsRainState ? RaceHud::Primary : RaceHud::Secondary;

    if (Weather.bDynamicActive && Weather.Trend != ETourWeatherTrend::Steady)
    {
        Out.bShowingForecast = true;
        Out.SurfaceColor = RaceHud::FocusAmber;
        if (Weather.Trend == ETourWeatherTrend::Worsening)
        {
            switch (Weather.ForecastState)
            {
                case ETourResolvedWeatherState::HeavyRain: Out.SurfaceText = TEXT("> HVY");  break;
                case ETourResolvedWeatherState::Overcast:  Out.SurfaceText = TEXT("> OVRC"); break;
                case ETourResolvedWeatherState::Cloudy:    Out.SurfaceText = TEXT("> CLDY"); break;
                case ETourResolvedWeatherState::LightRain:
                default:                                   Out.SurfaceText = TEXT("> RAIN"); break;
            }
        }
        else
        {
            switch (Weather.ForecastState)
            {
                case ETourResolvedWeatherState::Clear:     Out.SurfaceText = TEXT("> CLR"); break;
                case ETourResolvedWeatherState::LightRain: Out.SurfaceText = TEXT("> LT");  break;
                case ETourResolvedWeatherState::Cloudy:
                case ETourResolvedWeatherState::Overcast:
                default:                                   Out.SurfaceText = TEXT("> DRY"); break;
            }
        }
    }
    else
    {
        Out.bShowingForecast = false;
        switch (Out.WetnessTier)
        {
            case ETourTrackWetnessTier::Damp:
                Out.SurfaceText = TEXT("DAMP");
                Out.SurfaceColor = RaceHud::DampBlue;
                break;
            case ETourTrackWetnessTier::Wet:
                Out.SurfaceText = (SafeDepth >= 0.05f)
                    ? FString::Printf(TEXT("WET %.1fMM"), SafeDepth)
                    : FString(TEXT("WET"));
                Out.SurfaceColor = RaceHud::RainBlue;
                break;
            case ETourTrackWetnessTier::Soaked:
                Out.SurfaceText = (SafeDepth >= 0.05f)
                    ? FString::Printf(TEXT("SOAK %.1fMM"), SafeDepth)
                    : FString(TEXT("SOAKED"));
                Out.SurfaceColor = RaceHud::Caution;
                break;
            case ETourTrackWetnessTier::Dry:
            default:
            {
                if (Weather.bValid && FMath::IsFinite(Weather.TrackTempC))
                {
                    const int32 TrackTempInt = FMath::RoundToInt(Weather.TrackTempC);
                    Out.SurfaceText = FString::Printf(TEXT("TRK %d\u00B0C"), TrackTempInt);
                }
                else
                {
                    Out.SurfaceText = TEXT("DRY");
                }
                Out.SurfaceColor = RaceHud::Secondary;
                break;
            }
        }
    }

    // World North is (0, -1) in UnrealTour (+X=East, +Y=South / -Y=North).
    // Apply exact same circuit DiagramRotationDeg as minimap polyline (-90 deg Monza -> North at 3 o'clock).
    const FVector2D RotNorth = TourMenu::RotateWorldVectorToDiagram(TrackId, FVector2D(0.0, -1.0));
    Out.DiagramNorthDir = RotNorth.GetSafeNormal(1.e-6);
    if (Out.DiagramNorthDir.IsNearlyZero(1.e-4))
    {
        Out.DiagramNorthDir = FVector2D(0.0, -1.0);
    }

    const bool bVecFinite = FMath::IsFinite(Weather.WindWorldMps.X) && FMath::IsFinite(Weather.WindWorldMps.Y);
    const FVector2D WorldWind = bVecFinite
        ? FVector2D(double(Weather.WindWorldMps.X), double(Weather.WindWorldMps.Y))
        : FVector2D::ZeroVector;
    const double VecSpeedMps = WorldWind.Size();
    const double ReportedSpeedMps = (FMath::IsFinite(Weather.WindSpeedMps) && Weather.WindSpeedMps > 0.f)
        ? double(Weather.WindSpeedMps)
        : 0.0;
    const double SpeedMps = (ReportedSpeedMps > 0.0) ? ReportedSpeedMps : VecSpeedMps;
    const double GustAlpha = FMath::IsFinite(Weather.WindGustAlpha)
        ? FMath::Clamp(double(Weather.WindGustAlpha), 0.0, 1.0)
        : 0.0;

    Out.SpeedKph = FMath::Max(0, FMath::RoundToInt(SpeedMps * 3.6));
    Out.bCalm = (SpeedMps < double(MinimapWindHud::CalmSpeedThresholdMps));
    if (Out.bCalm)
    {
        Out.bGust = false;
        Out.bShowArrow = false;
        Out.DiagramWindDir = FVector2D::ZeroVector;
        Out.TitleText = TEXT("WIND");
        Out.CardinalText.Reset();
        Out.SpeedText = TEXT("CALM");
        Out.WindReadoutText = TEXT("CALM");
        Out.TitleColor = RaceHud::Secondary;
        Out.ArrowColor = RaceHud::Secondary;
        Out.SpeedColor = RaceHud::Secondary;
        Out.TopBorderColor = RaceHud::Rule;
        return Out;
    }

    // Wind vector arrow points in the blowing direction (downwind vector +WindWorldMps).
    if (VecSpeedMps > 1.e-4)
    {
        const FVector2D RotWind = TourMenu::RotateWorldVectorToDiagram(TrackId, WorldWind);
        Out.DiagramWindDir = RotWind.GetSafeNormal(1.e-6);
        Out.bShowArrow = !Out.DiagramWindDir.IsNearlyZero(1.e-4);
        Out.CardinalText = WindVectorToCardinal16(WorldWind);
    }
    else
    {
        Out.bShowArrow = false;
        Out.DiagramWindDir = FVector2D::ZeroVector;
        Out.CardinalText.Reset();
    }

    Out.bGust = (GustAlpha >= double(MinimapWindHud::GustAlphaThreshold))
        || (SpeedMps >= double(MinimapWindHud::GustSpeedThresholdMps));
    Out.TitleText = Out.bGust ? TEXT("GUST") : TEXT("WIND");
    Out.SpeedText = FString::Printf(TEXT("%d KM/H"), Out.SpeedKph);
    Out.WindReadoutText = Out.CardinalText.IsEmpty()
        ? Out.SpeedText
        : FString::Printf(TEXT("%s %s"), *Out.CardinalText, *Out.SpeedText);
    Out.TitleColor = Out.bGust ? RaceHud::FocusAmber : RaceHud::Secondary;
    Out.ArrowColor = Out.bGust ? RaceHud::FocusAmber : RaceHud::Primary;
    Out.SpeedColor = Out.bGust ? RaceHud::FocusAmber : RaceHud::Primary;
    Out.TopBorderColor = Out.bGust ? RaceHud::FocusAmber : RaceHud::Rule;
    return Out;
}

FDamageHudView EvaluateDamageHudView(const FTourTelemetry& Data)
{
    FDamageHudView Out;
    const bool bStale = Data.IsStale();
    constexpr float OX = TourHudLayout::StripDesignX; // 500.f
    constexpr float OY = TourHudLayout::StripDesignY; // 904.f

    Out.ChipRectDesign = {
        DamageHud::ChipDesignX,
        DamageHud::ChipDesignY,
        DamageHud::ChipDesignW,
        DamageHud::ChipDesignH,
        false
    };

    for (int32 I = 0; I < 4; ++I)
    {
        const float CellX = OX + 18.f + 102.f * float(I % 2);
        const float CellY = OY + 20.f + 62.f * float(I / 2);
        Out.CornerNotchRectsDesign[I] = {
            CellX + DamageHud::CornerNotchOffsetX,
            CellY + DamageHud::CornerNotchOffsetY,
            DamageHud::CornerNotchWidth,
            DamageHud::CornerNotchHeight,
            false
        };
        Out.CornerColors[I] = RaceHud::Secondary;
    }

    if (bStale)
    {
        return Out;
    }

    const FTourDamageTelemetry& Dmg = Data.Damage;
    const float FrontAero = FMath::IsFinite(Dmg.FrontAero) ? FMath::Clamp(Dmg.FrontAero, 0.f, 1.f) : 0.f;
    const float RearAero = FMath::IsFinite(Dmg.RearAero) ? FMath::Clamp(Dmg.RearAero, 0.f, 1.f) : 0.f;
    const float SteerBiasAbs = FMath::IsFinite(Dmg.SteerBiasDeg) ? FMath::Abs(Dmg.SteerBiasDeg) : 0.f;
    const bool bAeroDamaged = (FrontAero > DamageHud::DamageActiveEpsilon) || (RearAero > DamageHud::DamageActiveEpsilon);

    bool bAnyCorner = false;
    bool bAnyCornerBoolFlag = false;
    float MaxSev = FMath::Max(FrontAero, RearAero);

    for (int32 I = 0; I < 4; ++I)
    {
        const float SuspVal = FMath::IsFinite(Dmg.CornerSusp[I])
            ? FMath::Clamp(Dmg.CornerSusp[I], 0.f, 1.f)
            : 0.f;
        const bool bFlag = Data.TireDisplay[I].bDamaged;
        const bool bCornerHit = bFlag || (SuspVal > DamageHud::DamageActiveEpsilon);
        Out.bCornerDamaged[I] = bCornerHit;
        Out.CornerSeverity[I] = (SuspVal > DamageHud::DamageActiveEpsilon)
            ? SuspVal
            : (bFlag ? 0.50f : 0.f);
        if (bCornerHit)
        {
            bAnyCorner = true;
            if (bFlag) bAnyCornerBoolFlag = true;
            MaxSev = FMath::Max(MaxSev, Out.CornerSeverity[I]);
        }
    }

    const bool bHasDamage = Dmg.bAnyDamaged || bAnyCorner || bAeroDamaged || Dmg.bRecovering;
    if (!bHasDamage)
    {
        return Out;
    }

    Out.bVisible = true;
    Out.bRecovering = Dmg.bRecovering;
    Out.MaxSeverity = MaxSev;
    Out.bCritical = !Out.bRecovering && (MaxSev >= DamageHud::SevereDamageThreshold || bAnyCornerBoolFlag);
    Out.ChipRectDesign.bVisible = true;

    for (int32 I = 0; I < 4; ++I)
    {
        if (Out.bCornerDamaged[I])
        {
            Out.CornerNotchRectsDesign[I].bVisible = true;
            if (Out.bRecovering)
            {
                Out.CornerColors[I] = RaceHud::FocusAmber;
            }
            else if (Out.CornerSeverity[I] >= DamageHud::SevereDamageThreshold || Data.TireDisplay[I].bDamaged)
            {
                Out.CornerColors[I] = RaceHud::Critical;
            }
            else
            {
                Out.CornerColors[I] = RaceHud::Caution;
            }
        }
    }

    // Strictly 100% English-only status badge & subsystem tokens (ZERO CJK under any locale).
    if (Out.bRecovering)
    {
        Out.TagText = TEXT("REPAIR");
        Out.AccentColor = RaceHud::FocusAmber;
        Out.TagTextColor = RaceHud::FocusAmber;
        Out.TagFillColor = ScaleAlpha(RaceHud::FocusAmber, 0.16f);
        Out.DetailColor = RaceHud::FocusAmber;
    }
    else
    {
        Out.TagText = TEXT("DMG");
        Out.AccentColor = Out.bCritical ? RaceHud::Critical : RaceHud::Caution;
        Out.TagTextColor = Out.AccentColor;
        Out.TagFillColor = ScaleAlpha(Out.AccentColor, 0.18f);
        Out.DetailColor = Out.bCritical ? RaceHud::Primary : RaceHud::Caution;
    }

    static const TCHAR* CornerCodes[4] = {TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR")};
    FString CornerList;
    for (int32 I = 0; I < 4; ++I)
    {
        if (Out.bCornerDamaged[I])
        {
            if (!CornerList.IsEmpty()) CornerList += TEXT(" ");
            CornerList += CornerCodes[I];
        }
    }

    TArray<FString, TInlineAllocator<3>> Parts;
    if (!CornerList.IsEmpty())
    {
        Parts.Add(CornerList);
    }
    if (bAeroDamaged)
    {
        Parts.Add(TEXT("AERO"));
    }
    else if (Parts.IsEmpty() && SteerBiasAbs >= 0.5f)
    {
        Parts.Add(TEXT("ALIGN"));
    }

    if (!Parts.IsEmpty())
    {
        Out.DetailText = FString::Join(Parts, TEXT(" \u00B7 "));
    }
    else
    {
        Out.DetailText = Out.bRecovering ? TEXT("AUTO") : TEXT("CHASSIS");
    }

    return Out;
}

void EvaluateFocusSectorPaceStates(
    int32 ActiveSector1Based,
    const FContinuousDeltaSnapshot& DeltaSnap,
    const double (&SessionBestSectorS)[TourCircuitSignals::SectorCount],
    ESectorPaceState (&OutPace)[TourCircuitSignals::SectorCount])
{
    const int32 CurIdx = FMath::Clamp(ActiveSector1Based, 1, TourCircuitSignals::SectorCount) - 1;
    constexpr double SectorEqualEpsS = 0.002;
    for (int32 I = 0; I < TourCircuitSignals::SectorCount; ++I)
    {
        if (I == CurIdx)
        {
            OutPace[I] = ESectorPaceState::Active;
        }
        else if (I > CurIdx)
        {
            OutPace[I] = ESectorPaceState::Pending;
        }
        else
        {
            const double CurS = DeltaSnap.CurrentSectorS[I];
            if (FMath::IsFinite(CurS) && CurS >= TourRace::FLiveRaceAwarenessTracker::MinValidLapTimeS)
            {
                const double SessBestS = SessionBestSectorS[I];
                const double PbS = DeltaSnap.BestSectorS[I];
                const double RefS = DeltaSnap.RefSectorS[I];
                if (FMath::IsFinite(SessBestS) && SessBestS >= TourRace::FLiveRaceAwarenessTracker::MinValidLapTimeS
                    && CurS <= SessBestS + SectorEqualEpsS)
                {
                    OutPace[I] = ESectorPaceState::SessionBest;
                }
                else if ((FMath::IsFinite(PbS) && PbS >= TourRace::FLiveRaceAwarenessTracker::MinValidLapTimeS
                        && CurS <= PbS + SectorEqualEpsS)
                    || (FMath::IsFinite(RefS) && RefS >= TourRace::FLiveRaceAwarenessTracker::MinValidLapTimeS
                        && CurS < RefS - 0.001))
                {
                    OutPace[I] = ESectorPaceState::PersonalBest;
                }
                else
                {
                    OutPace[I] = ESectorPaceState::CompletedSlow;
                }
            }
            else
            {
                OutPace[I] = ESectorPaceState::Pending;
            }
        }
    }
}

FTourSectorBarsView EvaluateSectorBarsView(
    int32 ActiveSector1Based,
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals,
    const ESectorPaceState* SectorPace)
{
    using TourCircuitSignals::EFiaFlagState;
    FTourSectorBarsView Out;
    const int32 ClampedSector = FMath::Clamp(ActiveSector1Based, 1, TourCircuitSignals::SectorCount);
    const bool bLiveValid = (LiveSignals != nullptr)
        && LiveSignals->bValid
        && !LiveSignals->bInMenuShowcase
        && !LiveSignals->bStartHoldActive;
    const float RawBlink01 = (bLiveValid && FMath::IsFinite(LiveSignals->BlinkPhase01))
        ? FMath::Clamp(LiveSignals->BlinkPhase01, 0.f, 1.f)
        : TourCircuitSignals::FConfig::BlinkHighValue;
    const float YellowPulseAlpha = FMath::Clamp(
        RawBlink01, LiveSignalHud::YellowPulseMinAlpha, LiveSignalHud::YellowPulseMaxAlpha);

    for (int32 I = 0; I < TourCircuitSignals::SectorCount; ++I)
    {
        FTourSectorBarView& Bar = Out.Bars[I];
        Bar.RectDesign = {
            LiveSignalHud::SectorBarBaseDesignX + float(I) * LiveSignalHud::SectorBarPitchDesignX,
            LiveSignalHud::SectorBarDesignY,
            LiveSignalHud::SectorBarDesignW,
            LiveSignalHud::SectorBarDesignH,
            true
        };
        Bar.PaceState = SectorPace ? SectorPace[I]
            : ((I == ClampedSector - 1) ? ESectorPaceState::Active : ESectorPaceState::Pending);

        const EFiaFlagState SectorFlag = bLiveValid ? LiveSignals->SectorFlags[I] : EFiaFlagState::Off;
        if (SectorFlag == EFiaFlagState::Yellow || SectorFlag == EFiaFlagState::DoubleYellow)
        {
            Bar.bYellowActive = true;
            Bar.bDoubleYellow = (SectorFlag == EFiaFlagState::DoubleYellow);
            Bar.PulseAlpha = YellowPulseAlpha;
            Bar.Color = ScaleAlpha(RaceHud::FiaYellow, YellowPulseAlpha);
        }
        else
        {
            Bar.bYellowActive = false;
            Bar.bDoubleYellow = false;
            Bar.PulseAlpha = 1.f;
            if (SectorPace != nullptr)
            {
                switch (SectorPace[I])
                {
                    case ESectorPaceState::SessionBest:   Bar.Color = RaceHud::FastestPurple; break;
                    case ESectorPaceState::PersonalBest:  Bar.Color = RaceHud::Positive;      break;
                    case ESectorPaceState::CompletedSlow: Bar.Color = RaceHud::Caution;       break;
                    case ESectorPaceState::Active:        Bar.Color = RaceHud::Primary;       break;
                    case ESectorPaceState::Pending:
                    default:
                        Bar.Color = (I < ClampedSector - 1) ? RaceHud::Secondary : RaceHud::Pending;
                        break;
                }
            }
            else
            {
                Bar.Color = (I == ClampedSector - 1) ? RaceHud::Primary
                    : (I < ClampedSector - 1) ? RaceHud::Secondary
                    : RaceHud::Pending;
            }
        }
    }
    return Out;
}

FDeltaBarView EvaluateDeltaBarView(
    const FContinuousDeltaSnapshot& Snap,
    bool bHudVisible,
    bool bLapValid,
    bool bGridHold,
    bool bStartLightsVisible,
    bool bRecoveryPromptVisible,
    bool bInMenu,
    bool bSettingsOpen,
    bool bInspect,
    bool bResultsOpen)
{
    FDeltaBarView Out;
    Out.HeaderRectDesign = {DeltaBarHud::HeaderDesignX, DeltaBarHud::HeaderDesignY, DeltaBarHud::HeaderDesignW, DeltaBarHud::HeaderDesignH, false};
    Out.BarRectDesign    = {DeltaBarHud::BarDesignX,    DeltaBarHud::BarDesignY,    DeltaBarHud::BarDesignW,    DeltaBarHud::BarDesignH,    false};
    Out.TotalRectDesign  = {DeltaBarHud::TotalDesignX,  DeltaBarHud::TotalDesignY,  DeltaBarHud::TotalDesignW,  DeltaBarHud::TotalDesignH,  false};

    if (!bHudVisible || !bLapValid || bGridHold || bStartLightsVisible || bRecoveryPromptVisible
        || bInMenu || bSettingsOpen || bInspect || bResultsOpen
        || !Snap.bHasReference || !Snap.bDeltaValid || !FMath::IsFinite(Snap.FullLapDeltaS))
    {
        return Out;
    }

    Out.bVisible = true;
    Out.HeaderRectDesign.bVisible = true;
    Out.BarRectDesign.bVisible = true;
    Out.TotalRectDesign.bVisible = true;
    Out.DeltaS = Snap.FullLapDeltaS;
    Out.PredictedLapS = (FMath::IsFinite(Snap.PredictedLapS) && Snap.PredictedLapS > 0.01)
        ? Snap.PredictedLapS
        : FMath::Max(0.0, Snap.ReferenceLapS + Snap.FullLapDeltaS);

    // Left = Red (+slower -> negative SignedBarNorm), Right = Green (-faster -> positive SignedBarNorm).
    const double ClampedNorm = FMath::Clamp(-Out.DeltaS / DeltaBarHud::FullScaleSeconds, -1.0, 1.0);
    Out.SignedBarNorm = float(ClampedNorm);
    Out.bFaster = (Out.DeltaS < -DeltaBarHud::NeutralDeadbandS);
    Out.bSlower = (Out.DeltaS >  DeltaBarHud::NeutralDeadbandS);

    if (Out.bFaster)
    {
        Out.BarColor = RaceHud::Positive;
        Out.DeltaTextColor = RaceHud::Positive;
        Out.DeltaText = FString::Printf(TEXT("\u2212%.3f"), -Out.DeltaS);
    }
    else if (Out.bSlower)
    {
        Out.BarColor = RaceHud::Critical;
        Out.DeltaTextColor = RaceHud::Critical;
        Out.DeltaText = FString::Printf(TEXT("+%.3f"), Out.DeltaS);
    }
    else
    {
        Out.BarColor = RaceHud::Primary;
        Out.DeltaTextColor = RaceHud::Primary;
        Out.DeltaText = TEXT("+0.000");
    }

    Out.LabelText = TEXT("DELTA");
    if (Out.PredictedLapS > 0.01)
    {
        const int32 TotalTenths = FMath::Max(1, FMath::RoundToInt(Out.PredictedLapS * 100.0));
        const int32 Min = TotalTenths / 6000;
        const int32 Sec = (TotalTenths / 100) % 60;
        const int32 Hundredths = TotalTenths % 100;
        Out.PredText = FString::Printf(TEXT("PRED %d:%02d.%02d"), Min, Sec, Hundredths);
    }
    else
    {
        Out.PredText = TEXT("PRED \u2014");
    }
    return Out;
}

FString FormatTimingSectorDeltaLabel(int32 Sector1Based)
{
    const int32 Clamped = FMath::Clamp(Sector1Based, 1, TourCircuitSignals::SectorCount);
    return FString::Printf(TEXT("S%d DELTA"), Clamped);
}

FMinimapSectorVisuals EvaluateMinimapSectorVisuals(
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals)
{
    using TourCircuitSignals::EFiaFlagState;
    FMinimapSectorVisuals Out;
    const bool bLiveValid = (LiveSignals != nullptr)
        && LiveSignals->bValid
        && !LiveSignals->bInMenuShowcase
        && !LiveSignals->bStartHoldActive;
    if (!bLiveValid)
    {
        return Out;
    }
    const float RawBlink01 = FMath::IsFinite(LiveSignals->BlinkPhase01)
        ? FMath::Clamp(LiveSignals->BlinkPhase01, 0.f, 1.f)
        : TourCircuitSignals::FConfig::BlinkHighValue;
    Out.YellowPulseAlpha = FMath::Clamp(
        RawBlink01, LiveSignalHud::YellowPulseMinAlpha, LiveSignalHud::YellowPulseMaxAlpha);
    for (int32 I = 0; I < TourCircuitSignals::SectorCount; ++I)
    {
        const EFiaFlagState Flag = LiveSignals->SectorFlags[I];
        if (Flag == EFiaFlagState::Yellow || Flag == EFiaFlagState::DoubleYellow)
        {
            Out.bSectorYellow[I] = true;
            Out.bSectorDoubleYellow[I] = (Flag == EFiaFlagState::DoubleYellow);
        }
    }
    return Out;
}
}
