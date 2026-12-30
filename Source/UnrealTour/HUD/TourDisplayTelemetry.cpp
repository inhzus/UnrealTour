#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourManual.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../Menu/TourCircuitDiagram.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"
#include "../Vehicle/Physics/TourBrakeSurface.h"

void FTourTelemetry::FTire::Update(double Dt, double LoadRatio, double GripUsed, double SlipRadians)
{
    const double SafeLoad = FMath::IsFinite(LoadRatio) ? FMath::Clamp(LoadRatio, 0., 2.) : 0.;
    const double SafeGrip = FMath::IsFinite(GripUsed) ? FMath::Clamp(GripUsed, 0., 1.5) : 0.;
    const double SafeSlip = FMath::IsFinite(SlipRadians) ? FMath::Abs(SlipRadians) : 0.;
    const double SafeDt = (FMath::IsFinite(Dt) && Dt > 0.) ? FMath::Min(Dt, 0.25) : 0.;

    Load += (SafeLoad - Load) * (1. - FMath::Exp(-SafeDt * 14.));
    const double Scrub = SafeGrip * .72 + SafeSlip * 4.;
    const double Target = FMath::Clamp(Scrub * SafeLoad, 0., 1.);
    Heat += (Target - Heat) * (1. - FMath::Exp(-SafeDt * (Target > Heat ? 1.6 : .33)));

    // High-dynamic-range live tyre utilization [0..1] combining friction-circle grip demand
    // and dynamic vertical load transfer (0 = unloaded/coasting, ~1.0 = limit corner/brake/traction).
    // Fast asymmetric smoothing (~55 ms rise / ~83 ms fall) keeps weight-transfer & ABS/TC vivid without flicker.
    const double UsageRaw = (SafeLoad > 1.e-3)
        ? FMath::Clamp(
            SafeGrip * (0.30 + 0.65 * SafeLoad)
            + FMath::Clamp(SafeSlip * 0.65, 0., 0.15) * FMath::Min(SafeLoad, 1.0),
            0., 1.)
        : 0.;
    if (!bUsageValid)
    {
        Usage = UsageRaw;
        bUsageValid = true;
    }
    else if (SafeDt > 0.)
    {
        const double Rate = (UsageRaw >= Usage) ? 18.0 : 12.0;
        Usage += (UsageRaw - Usage) * (1. - FMath::Exp(-SafeDt * Rate));
    }
}

void FTourTelemetry::UpdateGear(double SignedKph, float Throttle)
{
    // Nominal road speeds at the limiter. Downshift hysteresis prevents
    // flicker if the car holds a speed very close to a change point.
    // Shared presentation tach for the dash and audio. The EV uses no ratios.
    constexpr double Limit[]={61.,101.,143.,184.,226.,275.,365.};
    constexpr int32 TopGear=UE_ARRAY_COUNT(Limit);
    const double Kph=FMath::Abs(SignedKph);
    if (Kph<.8 && Throttle<.04f) Gear=0;
    else if (SignedKph<-.8) Gear=-1;
    else
    {
        Gear=FMath::Max(1,Gear);
        while (Gear<TopGear && Kph>=Limit[Gear-1]) ++Gear;
        while (Gear>1 && Kph<(Gear==TopGear ? 245. : Limit[Gear-2]*.89)) --Gear;
    }
    const double Ratio=Gear>0 ? Kph/Limit[Gear-1] : Gear<0 ? Kph/58. : 0.;
    Rpm=FMath::Clamp(Ratio*Redline,950.+1400.*Throttle,Redline);
}

void FTourTelemetry::FTireDisplaySnapshot::ResetThermalHistory()
{
    DisplayTempC = 0.;
    DisplayTempIntC = 0;
    TextRefreshAccumS = 0.;
    bTempSeeded = false;
}

void FTourTelemetry::FTireDisplaySnapshot::UpdateThermalDisplay(
    double Dt, bool bThermalEnabled, bool bUseThreeZone,
    double InInnerC, double InMidC, double InOuterC,
    double InFlashC, bool bInFlashValid,
    double InOptLowC, double InOptHighC)
{
    bThreeZone = bUseThreeZone;
    const bool bOptValid = FMath::IsFinite(InOptLowC) && FMath::IsFinite(InOptHighC) && (InOptHighC > InOptLowC + 2.0);
    OptimalLowC = bOptValid ? InOptLowC : 75.;
    OptimalHighC = bOptValid ? InOptHighC : 105.;

    if (!bThermalEnabled)
    {
        TempInnerC = TempMidC = TempOuterC = FlashTempC = 0.;
        bThermalValid = false;
        bFlashValid = false;
        ResetThermalHistory();
        return;
    }

    const bool bTreadOk = bUseThreeZone
        ? (FMath::IsFinite(InInnerC) && FMath::IsFinite(InMidC) && FMath::IsFinite(InOuterC))
        : FMath::IsFinite(InMidC);

    TempInnerC = bTreadOk ? (bUseThreeZone ? InInnerC : InMidC) : 0.;
    TempMidC = bTreadOk ? InMidC : 0.;
    TempOuterC = bTreadOk ? (bUseThreeZone ? InOuterC : InMidC) : 0.;
    bFlashValid = bUseThreeZone && bInFlashValid && FMath::IsFinite(InFlashC);
    FlashTempC = bFlashValid ? InFlashC : 0.;
    bThermalValid = bTreadOk || bFlashValid;

    if (!bThermalValid)
    {
        ResetThermalHistory();
        return;
    }

    const double TargetC = bUseThreeZone
        ? (bFlashValid ? FlashTempC : ((TempInnerC + TempMidC + TempOuterC) / 3.0))
        : TempMidC;

    if (!bTempSeeded)
    {
        DisplayTempC = TargetC;
        DisplayTempIntC = FMath::RoundToInt32(TargetC);
        TextRefreshAccumS = 0.;
        bTempSeeded = true;
        return;
    }

    if (Dt > 0. && Dt <= 0.25)
    {
        const double TauS = (TargetC >= DisplayTempC) ? 0.045 : 0.120;
        DisplayTempC += (TargetC - DisplayTempC) * (1.0 - FMath::Exp(-Dt / TauS));
        TextRefreshAccumS += Dt;
        if (TextRefreshAccumS >= 0.100)
        {
            TextRefreshAccumS = FMath::Fmod(TextRefreshAccumS, 0.100);
            DisplayTempIntC = FMath::RoundToInt32(DisplayTempC);
        }
    }
}

void FTourTelemetry::ResetHudVisualHistory()
{
    bHudAccelInit = false;
    PrevWorldVelMps = FVector::ZeroVector;
    HudLatG = 0.;
    HudLongG = 0.;
    AbsHoldTimerS = 0.;
    TcHoldTimerS = 0.;
    WheelLockHoldTimerS = 0.;
    LapInvalidAlertTimerS = 0.;
    bPrevLapValid = true;
    ShiftFlashTimerS = 0.;
    MeanAbsScale = 1.;
    EffectiveBrakeRatio = 0.;
    EffectiveThrottleRatio = 0.;
    ShiftBlipRatio = 0.;
    bAbsBarActive = false;
    bTcBarActive = false;
    bBrakeDiscFrontValid = false;
    bBrakeDiscRearValid = false;
    BrakeHeatFrontState = ETourBrakeHeatCueState::Cool;
    BrakeHeatRearState = ETourBrakeHeatCueState::Cool;
    for (auto& Snap : TireDisplay)
    {
        Snap.ResetThermalHistory();
        Snap.HydroplaneFactor = 0.;
        Snap.bHydroplaneValid = false;
    }
}

void FTourTelemetry::UpdateBrakeHeatHysteresis(bool bStale)
{
    BrakeHeatFrontState = TourHudLayout::StepBrakeHeatCueHysteresis(
        BrakeHeatFrontState, BrakeDiscFrontC, bBrakeDiscFrontValid, bStale);
    BrakeHeatRearState = TourHudLayout::StepBrakeHeatCueHysteresis(
        BrakeHeatRearState, BrakeDiscRearC, bBrakeDiscRearValid, bStale);
}

void FTourTelemetry::UpdateHudAccel(double Dt, const FVector& WorldVelMps, const FVector& Forward)
{
    const bool bFiniteVel = FMath::IsFinite(WorldVelMps.X) && FMath::IsFinite(WorldVelMps.Y) && FMath::IsFinite(WorldVelMps.Z);
    const bool bFiniteFwd = FMath::IsFinite(Forward.X) && FMath::IsFinite(Forward.Y);
    if (!bFiniteVel || !bFiniteFwd || Dt <= 0. || Dt > 0.25)
    {
        if (Dt > 0.25 || !bFiniteVel || !bFiniteFwd)
        {
            bHudAccelInit = false;
        }
        return;
    }

    if (!bHudAccelInit)
    {
        PrevWorldVelMps = WorldVelMps;
        bHudAccelInit = true;
        return;
    }

    // World-space finite difference first, then unrotate by chassis horizontal yaw
    // (matches TourChaseCamera pre-clamp calculation without modifying camera tuning).
    const FVector WorldAccelG = (WorldVelMps - PrevWorldVelMps) / (9.81 * Dt);
    PrevWorldVelMps = WorldVelMps;

    const double HeadingDeg = FMath::RadiansToDegrees(FMath::Atan2(Forward.Y, Forward.X));
    const FVector LocalG = FRotator(0., HeadingDeg, 0.).UnrotateVector(WorldAccelG);
    const double RawLongG = FMath::IsFinite(LocalG.X) ? LocalG.X : 0.;
    const double RawLatG = FMath::IsFinite(LocalG.Y) ? LocalG.Y : 0.;

    // 45 ms exponential low-pass filter so dot and numeric readout share the same source.
    // Dead GTrail/GPeakBuf 30 Hz loops removed (V4 HUD renders live dot + scalar G only).
    constexpr double TauS = 0.045;
    const double Alpha = 1. - FMath::Exp(-Dt / TauS);
    HudLongG += (RawLongG - HudLongG) * Alpha;
    HudLatG += (RawLatG - HudLatG) * Alpha;
}

void FTourTelemetry::UpdateAidHold(double Dt, bool bAbsArmed, bool bAbsRawActive, bool bTcArmed, bool bTcRawActive)
{
    constexpr double HoldDurationS = 0.120;
    const double SafeDt = (Dt > 0. && Dt <= 0.25) ? Dt : 0.;

    if (bAbsRawActive)
    {
        AbsHoldTimerS = HoldDurationS;
        AbsState = ETourAidState::Active;
    }
    else if (!bAbsArmed)
    {
        AbsHoldTimerS = 0.;
        AbsState = ETourAidState::Off;
    }
    else
    {
        AbsHoldTimerS = FMath::Max(0., AbsHoldTimerS - SafeDt);
        AbsState = AbsHoldTimerS > 0. ? ETourAidState::Active : ETourAidState::Armed;
    }

    if (bTcRawActive)
    {
        TcHoldTimerS = HoldDurationS;
        TcState = ETourAidState::Active;
    }
    else if (!bTcArmed)
    {
        TcHoldTimerS = 0.;
        TcState = ETourAidState::Off;
    }
    else
    {
        TcHoldTimerS = FMath::Max(0., TcHoldTimerS - SafeDt);
        TcState = TcHoldTimerS > 0. ? ETourAidState::Active : ETourAidState::Armed;
    }
}

void FTourTelemetry::UpdateAlertTimers(double Dt, bool bWheelLockedRaw, bool bLapValid, double LapElapsedS)
{
    constexpr double LockHoldDurationS = 0.150;
    constexpr double LapInvalidDurationS = 2.500;
    const double SafeDt = (Dt > 0. && Dt <= 0.25) ? Dt : 0.;

    if (bWheelLockedRaw)
    {
        WheelLockHoldTimerS = LockHoldDurationS;
    }
    else
    {
        WheelLockHoldTimerS = FMath::Max(0., WheelLockHoldTimerS - SafeDt);
    }

    if (!bLapValid)
    {
        if (bPrevLapValid && LapElapsedS > 0.)
        {
            LapInvalidAlertTimerS = LapInvalidDurationS;
        }
        else
        {
            LapInvalidAlertTimerS = FMath::Max(0., LapInvalidAlertTimerS - SafeDt);
        }
    }
    else
    {
        LapInvalidAlertTimerS = 0.;
    }
    bPrevLapValid = bLapValid;
}

void FTourTelemetry::UpdateShiftFlash(double Dt, bool bIsGT3, int32 DisplayGear)
{
    constexpr double FlashDurationS = 0.100;
    const double SafeDt = (Dt > 0. && Dt <= 0.25) ? Dt : 0.;
    if (!bIsGT3)
    {
        ShiftFlashTimerS = 0.;
        PrevDisplayGear = DisplayGear;
        return;
    }
    if (bHasValidSample && DisplayGear != PrevDisplayGear && PrevDisplayGear != 0 && DisplayGear > 0)
    {
        ShiftFlashTimerS = FlashDurationS;
    }
    else
    {
        ShiftFlashTimerS = FMath::Max(0., ShiftFlashTimerS - SafeDt);
    }
    PrevDisplayGear = DisplayGear;
}

void FTourTelemetry::ResetRun()
{
    Recorded=0;
    PreviousTime=PreviousBin=0.;
    Sector=1;
    Delta.Reset();
    Gear=0;
    Rpm=950.;
    LongitudinalG=LateralG=0.;
    SignedSpeedKph=0.;
    SteerDeg=0.;
    DriveKW=0.;
    DCKW=0.;
    BatterySocPct=0.;
    bManualShiftMode=false;
    bManualShiftHold=false;
    AbsState=ETourAidState::Off;
    TcState=ETourAidState::Off;
    ShiftBlip=0.;
    MeanAbsScale=1.;
    EffectiveBrakeRatio=0.;
    EffectiveThrottleRatio=0.;
    ShiftBlipRatio=0.;
    bAbsBarActive=false;
    bTcBarActive=false;
    PrevDisplayGear=0;
    bHasValidSample=false;
    SampleStaleS=0.;
    HudClockS=0.;
    BrakeDiscFrontC=40.;
    BrakeDiscRearC=40.;
    bBrakeDiscFrontValid=false;
    bBrakeDiscRearValid=false;
    BrakeHeatFrontState=ETourBrakeHeatCueState::Cool;
    BrakeHeatRearState=ETourBrakeHeatCueState::Cool;
    for (auto& Tire : Tires) Tire=FTire();
    for (auto& Snap : TireDisplay) Snap=FTireDisplaySnapshot();
    ResetHudVisualHistory();
    TourUI::ResetContinuousDeltaSnapshot(*this);
}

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

uint64 FSlowHudDirtyKey::ComputeHash() const
{
    uint64 H = 14695981039346656037ULL;
    auto Mix = [&H](uint64 V)
    {
        H ^= V;
        H *= 1099511628211ULL;
    };
    Mix(TrackId);
    Mix(uint64(StandingsCount) | (uint64(GapMode) << 8) | (uint64(FocusCarIndex) << 16) | (uint64(FastestLapCarIndex) << 24));
    Mix(uint64(MfdPinnedPage) | (uint64(MfdSelectedRow) << 8) | (uint64(MfdAlphaStep) << 16) | (uint64(MfdTcTier) << 24) | (uint64(MfdAbsMode) << 32));
    Mix(uint64(uint16(MfdBrakeBiasDeciPct)) | (uint64(PerfOverlayMode) << 16) | (uint64(uint16(PerfFpsInt)) << 24) | (uint64(uint16(PerfMsTenths)) << 40));
    Mix(uint64(WeatherState) | (uint64(WeatherWetnessTier) << 8) | (uint64(WeatherWetnessPct) << 16)
        | (uint64(WeatherForecastState) << 24) | (uint64(uint16(WeatherWaterDepthTenthsMm)) << 32)
        | (uint64(uint16(WeatherTrackTempC)) << 48));
    Mix(uint64(uint16(WindSpeedKph)) | (uint64(uint16(WindHeadingDeg)) << 16)
        | (uint64(SectorYellowMask) << 32) | (uint64(SafeZonePctInt) << 40)
        | (uint64(FlagsMask) << 48) | (uint64(VisibilityFlagsMask) << 56));
    Mix(StandingsSignature);
    Mix(MfdContentSignature);
    Mix(PerfDetailedSignature);
    return H;
}

bool FSlowHudDirtyKey::operator==(const FSlowHudDirtyKey& O) const
{
    return TrackId == O.TrackId
        && StandingsCount == O.StandingsCount
        && GapMode == O.GapMode
        && FocusCarIndex == O.FocusCarIndex
        && FastestLapCarIndex == O.FastestLapCarIndex
        && MfdPinnedPage == O.MfdPinnedPage
        && MfdSelectedRow == O.MfdSelectedRow
        && MfdAlphaStep == O.MfdAlphaStep
        && MfdBrakeBiasDeciPct == O.MfdBrakeBiasDeciPct
        && MfdTcTier == O.MfdTcTier
        && MfdAbsMode == O.MfdAbsMode
        && PerfOverlayMode == O.PerfOverlayMode
        && PerfFpsInt == O.PerfFpsInt
        && PerfMsTenths == O.PerfMsTenths
        && WeatherState == O.WeatherState
        && WeatherWetnessTier == O.WeatherWetnessTier
        && WeatherWetnessPct == O.WeatherWetnessPct
        && WeatherForecastState == O.WeatherForecastState
        && WeatherWaterDepthTenthsMm == O.WeatherWaterDepthTenthsMm
        && WeatherTrackTempC == O.WeatherTrackTempC
        && WindSpeedKph == O.WindSpeedKph
        && WindHeadingDeg == O.WindHeadingDeg
        && SectorYellowMask == O.SectorYellowMask
        && SafeZonePctInt == O.SafeZonePctInt
        && FlagsMask == O.FlagsMask
        && VisibilityFlagsMask == O.VisibilityFlagsMask
        && StandingsSignature == O.StandingsSignature
        && MfdContentSignature == O.MfdContentSignature
        && PerfDetailedSignature == O.PerfDetailedSignature;
}

FSlowHudDirtyKey CaptureSlowHudDirtyKey(
    const ATourDriver& Car,
    const ATourDriver* View,
    bool bUseBroadcastHud)
{
    if (!View) View = &Car;
    FSlowHudDirtyKey Key;
    auto FnvMix = [](uint64& Hash, uint64 Val)
    {
        Hash ^= Val;
        Hash *= 1099511628211ULL;
    };

    Key.TrackId = uint32(Car.ActiveTrackId());
    const auto& Rows = Car.GetStandings();
    Key.StandingsCount = uint8(FMath::Min(Rows.Num(), 255));
    Key.GapMode = uint8(GetStandingsGapMode());
    Key.FocusCarIndex = uint8(FMath::Clamp(Car.GetFocusCarIndex(), 0, 255));

    uint64 RowSig = 14695981039346656037ULL;
    for (const auto& R : Rows)
    {
        if (R.bHasFastestLap)
        {
            Key.FastestLapCarIndex = uint8(FMath::Clamp(R.CarIndex, 0, 254));
        }
        const int32 GapDeci = FMath::IsFinite(R.GapToLeaderS) ? FMath::RoundToInt(R.GapToLeaderS * 10.0) : 0;
        const int32 PenDeci = FMath::IsFinite(R.TotalPenaltyS) ? FMath::RoundToInt(R.TotalPenaltyS * 10.0) : 0;
        const uint8 TrendBits = uint8(EvaluateGapTrend(R.GapTrendSecPerSec, R.bHasGapTrend));
        const uint8 LapsDownByte = uint8(FMath::Clamp(R.LapsBehind, 0, 63));
        const uint64 Packed = (uint64(uint8(R.CarIndex)) << 0)
            | (uint64(uint8(R.Rank)) << 8)
            | (uint64(uint16(GapDeci)) << 16)
            | (uint64(uint16(PenDeci)) << 32)
            | (uint64(R.bRecovering ? 1u : 0u) << 48)
            | (uint64(R.bHasFastestLap ? 1u : 0u) << 49)
            | (uint64(TrendBits & 0x3u) << 50)
            | (uint64(LapsDownByte) << 52);
        FnvMix(RowSig, Packed);
    }
    Key.StandingsSignature = RowSig;

    const EMfdPage PinnedPage = GetMfdPinnedPage();
    Key.MfdPinnedPage = uint8(PinnedPage);
    Key.MfdSelectedRow = uint8(View->Instruments.Mfd.SelectedRow);
    Key.MfdAlphaStep = uint8(FMath::Clamp(FMath::RoundToInt(View->Instruments.Mfd.ActiveAlpha * 32.f), 0, 32));
    Key.MfdBrakeBiasDeciPct = int16(FMath::RoundToInt(View->Instruments.Mfd.BrakeBiasFrontPct * 10.f));
    Key.MfdTcTier = uint8(FMath::Clamp(View->Instruments.Mfd.TcTierIndex, 0, 3));
    Key.MfdAbsMode = uint8(FMath::Clamp(View->Instruments.Mfd.AbsModeIndex, 0, 4));

    // HUD 2.3A: Hash active MFD Pages 2 (Tyres & Brakes), 3 (Relative), and 4 (Stint) state
    // so dual STourInvalidationPanel (Perf 2.3B) invalidates promptly on real telemetry changes.
    {
        const bool bMfdAutoElec = View->Instruments.Mfd.bValid && View->Instruments.Mfd.bVisible
            && View->Instruments.Mfd.ActiveAlpha > 0.01f;
        const EMfdPage EffMfdPage = bMfdAutoElec ? EMfdPage::Electronics : PinnedPage;
        uint64 MfdSig = 14695981039346656037ULL;
        if (!bUseBroadcastHud && !Car.IsSpectatorSession() && EffMfdPage != EMfdPage::Off)
        {
            const FTourTelemetry& Tel = View->Instruments;
            const bool bTelStale = Tel.IsStale();
            FnvMix(MfdSig, uint64(EffMfdPage) | (bTelStale ? 0x100ULL : 0ULL));
            if (EffMfdPage == EMfdPage::TyresBrakes)
            {
                for (int32 W = 0; W < 4; ++W)
                {
                    const auto& Snap = Tel.TireDisplay[W];
                    const int32 TempInt = (!bTelStale && Snap.bThermalValid && FMath::IsFinite(Snap.DisplayTempC))
                        ? FMath::RoundToInt32(Snap.DisplayTempC) : -999;
                    const int32 PsiTenths = (!bTelStale && FMath::IsFinite(Snap.PressureKPa) && Snap.PressureKPa > 10.0)
                        ? FMath::RoundToInt32(Snap.PressureKPa * MfdHud::KPaToPsi * 10.0) : -1;
                    const int32 LifePct = (!bTelStale && FMath::IsFinite(Snap.Wear))
                        ? FMath::Clamp(FMath::RoundToInt((1.0 - FMath::Clamp(Snap.Wear, 0.0, 1.0)) * 100.0), 0, 100) : 0;
                    const bool bAqua = ShouldShowWheelWaterLiftCue(Snap.HydroplaneFactor, Snap.bHydroplaneValid, bTelStale);
                    const uint64 CornerBits = (uint64(uint16(TempInt)) << 0)
                        | (uint64(uint16(PsiTenths)) << 16)
                        | (uint64(uint8(LifePct)) << 32)
                        | (uint64(Snap.bDamaged ? 1u : 0u) << 40)
                        | (uint64(bAqua ? 1u : 0u) << 41);
                    FnvMix(MfdSig, CornerBits);
                }
                const int32 FrontDiscInt = (!bTelStale && FMath::IsFinite(Tel.BrakeDiscFrontC))
                    ? FMath::RoundToInt32(Tel.BrakeDiscFrontC) : -999;
                const int32 RearDiscInt = (!bTelStale && Tel.bBrakeDiscRearValid && FMath::IsFinite(Tel.BrakeDiscRearC))
                    ? FMath::RoundToInt32(Tel.BrakeDiscRearC) : -999;
                const int32 PadInt = (!bTelStale && FMath::IsFinite(Tel.BrakePadFrontC))
                    ? FMath::RoundToInt32(Tel.BrakePadFrontC) : -999;
                const int32 FluidInt = (!bTelStale && FMath::IsFinite(Tel.BrakeFluidC))
                    ? FMath::RoundToInt32(Tel.BrakeFluidC) : -999;
                const int32 FadePct = (!bTelStale && FMath::IsFinite(Tel.BrakeFadeMin))
                    ? FMath::Clamp(FMath::RoundToInt(Tel.BrakeFadeMin * 100.0), 0, 100) : 100;
                FnvMix(MfdSig, (uint64(uint16(FrontDiscInt)) << 0) | (uint64(uint16(RearDiscInt)) << 16)
                    | (uint64(uint16(PadInt)) << 32) | (uint64(uint16(FluidInt)) << 48));
                FnvMix(MfdSig, uint64(uint8(FadePct)) | (Tel.bBrakeWarning ? 0x100ULL : 0ULL)
                    | (uint64(Tel.BrakeHeatFrontState) << 9) | (uint64(Tel.BrakeHeatRearState) << 11));
            }
            else if (EffMfdPage == EMfdPage::Relative)
            {
                for (const auto& R : Rows)
                {
                    // Quantize track station to 5 m (~0.1 s at 180 kph) + lap count for live relative order/gaps.
                    const int32 StationBucket = FMath::IsFinite(R.StationM) ? FMath::RoundToInt(R.StationM * 0.2) : 0;
                    const uint64 RelBits = (uint64(uint8(R.CarIndex)) << 0)
                        | (uint64(uint8(R.Rank)) << 8)
                        | (uint64(uint16(R.LapCount)) << 16)
                        | (uint64(uint32(StationBucket)) << 32);
                    FnvMix(MfdSig, RelBits);
                }
            }
            else if (EffMfdPage == EMfdPage::Stint)
            {
                const FContinuousDeltaSnapshot DSnap = GetContinuousDeltaSnapshot(Tel);
                auto TimeCenti = [](double Sec) -> uint32
                {
                    return (FMath::IsFinite(Sec) && Sec > 0.01) ? uint32(FMath::RoundToInt(Sec * 100.0)) : 0u;
                };
                FnvMix(MfdSig, (uint64(uint16(View->Lap.Count + 1)) << 0)
                    | (uint64(uint16(Car.GetActiveLapGoal())) << 16)
                    | (uint64(TimeCenti(View->Lap.Best)) << 32));
                FnvMix(MfdSig, (uint64(TimeCenti(View->Lap.Last)) << 0)
                    | (uint64(TimeCenti(DSnap.PredictedLapS)) << 32));
                FnvMix(MfdSig, (uint64(TimeCenti(DSnap.BestSectorS[0])) << 0)
                    | (uint64(TimeCenti(DSnap.BestSectorS[1])) << 32));
                FnvMix(MfdSig, uint64(TimeCenti(DSnap.BestSectorS[2])));
                const int32 SocInt = (!bTelStale && FMath::IsFinite(Tel.BatterySocPct))
                    ? FMath::Clamp(FMath::RoundToInt32(Tel.BatterySocPct), 0, 100) : -1;
                const int32 FrontAeroPct = FMath::RoundToInt(FMath::Clamp(Tel.Damage.FrontAero, 0.f, 1.f) * 20.f);
                const int32 RearAeroPct  = FMath::RoundToInt(FMath::Clamp(Tel.Damage.RearAero, 0.f, 1.f) * 20.f);
                uint32 SuspBits = 0u;
                for (int32 W = 0; W < 4; ++W)
                {
                    SuspBits |= (uint32(FMath::RoundToInt(FMath::Clamp(Tel.Damage.CornerSusp[W], 0.f, 1.f) * 15.f)) & 0xFu) << (W * 4);
                }
                const int32 PenDeci = FMath::RoundToInt(FMath::Max(0.0, View->GetTotalPenaltySeconds()) * 10.0);
                FnvMix(MfdSig, (uint64(uint8(SocInt)) << 0) | (uint64(uint8(FrontAeroPct)) << 8)
                    | (uint64(uint8(RearAeroPct)) << 16) | (uint64(uint16(SuspBits)) << 24)
                    | (uint64(Tel.Damage.bAnyDamaged ? 1u : 0u) << 40)
                    | (uint64(Tel.Damage.bRecovering ? 1u : 0u) << 41)
                    | (uint64(uint8(FMath::Clamp(View->GetPenaltyLedger().WarningCount, 0, 15))) << 42)
                    | (uint64(uint16(PenDeci)) << 48));
            }
        }
        Key.MfdContentSignature = MfdSig;
    }

    Key.PerfOverlayMode = uint8(Car.Settings.PerfOverlay);
    const TourPerf::FTourPerfOverlayStats& PerfS = Car.GetPerfOverlayStats();
    Key.PerfFpsInt = PerfS.bHasValidTiming ? int16(FMath::RoundToInt(PerfS.FpsSmoothed)) : -1;
    Key.PerfMsTenths = PerfS.bHasValidTiming ? int16(FMath::RoundToInt(PerfS.FrameTimeMs * 10.f)) : -1;
    {
        uint64 PerfSig = 14695981039346656037ULL;
        if (Car.Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off)
        {
            const int32 Low1Int = PerfS.bHasValidTiming ? FMath::RoundToInt(PerfS.FpsOnePercentLow) : -1;
            const int32 OutFpsInt = (PerfS.FrameGenMultiplier >= 2 && PerfS.OutputFpsEstimate > 0.f)
                ? FMath::RoundToInt(PerfS.OutputFpsEstimate) : 0;
            FnvMix(PerfSig, (uint64(uint16(Low1Int)) << 0) | (uint64(uint16(OutFpsInt)) << 16)
                | (uint64(uint8(FMath::Clamp(PerfS.FrameGenMultiplier, 0, 8))) << 32));
            if (Car.Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Detailed)
            {
                const int32 GtTenths = PerfS.bHasValidTiming ? FMath::RoundToInt(PerfS.GameThreadMs * 10.f) : -1;
                const int32 RtTenths = PerfS.bHasValidTiming ? FMath::RoundToInt(PerfS.RenderThreadMs * 10.f) : -1;
                const int32 RhiTenths = PerfS.bHasValidTiming ? FMath::RoundToInt(PerfS.RhiThreadMs * 10.f) : -1;
                const int32 GpuTenths = PerfS.bHasValidTiming ? FMath::RoundToInt(PerfS.GpuTimeMs * 10.f) : -1;
                FnvMix(PerfSig, (uint64(uint16(GtTenths)) << 0) | (uint64(uint16(RtTenths)) << 16)
                    | (uint64(uint16(RhiTenths)) << 32) | (uint64(uint16(GpuTenths)) << 48));
                const int32 GpuUtilInt = (PerfS.bGpuUtilValid && PerfS.GpuUtilPercent >= 0.f)
                    ? FMath::RoundToInt(PerfS.GpuUtilPercent) : -1;
                const int32 VramBucket = (PerfS.bVramValid && PerfS.VramUsedMb >= 0.f)
                    ? FMath::RoundToInt(PerfS.VramUsedMb / 16.f) : -1;
                const int32 VramBudgetBucket = (PerfS.bVramValid && PerfS.VramBudgetMb > 0.f)
                    ? FMath::RoundToInt(PerfS.VramBudgetMb / 16.f) : -1;
                FnvMix(PerfSig, (uint64(uint16(GpuUtilInt)) << 0) | (uint64(uint16(VramBucket)) << 16)
                    | (uint64(uint16(VramBudgetBucket)) << 32));
                for (int32 CIdx = 0; CIdx < UE_ARRAY_COUNT(PerfS.ModeTag) && PerfS.ModeTag[CIdx] != TEXT('\0'); ++CIdx)
                {
                    FnvMix(PerfSig, uint64(PerfS.ModeTag[CIdx]));
                }
            }
        }
        Key.PerfDetailedSignature = PerfSig;
    }

    const FTourWeatherRuntimeTelemetry& Wx = View->GetWeatherTelemetry().bValid
        ? View->GetWeatherTelemetry()
        : Car.GetWeatherTelemetry();
    const FMinimapWindView WindV = EvaluateMinimapWindView(Car.ActiveTrackId(), Wx);
    Key.WeatherState = uint8(WindV.WeatherState);
    Key.WeatherWetnessTier = uint8(WindV.WetnessTier);
    Key.WeatherWetnessPct = uint8(FMath::Clamp(FMath::RoundToInt(WindV.WetnessProgress01 * 100.f), 0, 100));
    Key.WeatherForecastState = uint8(Wx.ForecastState);
    Key.WeatherWaterDepthTenthsMm = (Wx.bValid && FMath::IsFinite(Wx.WaterDepthMm))
        ? int16(FMath::Clamp(FMath::RoundToInt(Wx.WaterDepthMm * 10.f), 0, 999)) : 0;
    Key.WeatherTrackTempC = Wx.bValid && FMath::IsFinite(Wx.TrackTempC) ? int16(FMath::RoundToInt(Wx.TrackTempC)) : 0;
    Key.WindSpeedKph = int16(FMath::Clamp(WindV.SpeedKph, 0, 999));
    // Quantize wind direction to 5-degree steps so rotating wind dial invalidates even at constant wind speed.
    if (WindV.bShowArrow && FMath::IsFinite(WindV.DiagramWindDir.X) && FMath::IsFinite(WindV.DiagramWindDir.Y))
    {
        const double Deg = FMath::RadiansToDegrees(FMath::Atan2(WindV.DiagramWindDir.Y, WindV.DiagramWindDir.X));
        Key.WindHeadingDeg = int16(FMath::RoundToInt(Deg / 5.0) * 5);
    }
    else
    {
        Key.WindHeadingDeg = 0;
    }

    // Minimap FIA Yellow blinking now renders on DrawFastDynamicHud (HUD 2.3A), keeping SectorYellowMask
    // populated for contract parity while slow rail never invalidates on 2 Hz BlinkPhase01 pulses.
    const FMinimapSectorVisuals SecVis = EvaluateMinimapSectorVisuals(&Car.GetLiveCircuitSignals());
    uint8 YellowMask = 0;
    for (int32 S = 0; S < TourCircuitSignals::SectorCount; ++S)
    {
        const uint8 Bits = SecVis.bSectorDoubleYellow[S] ? 2u : (SecVis.bSectorYellow[S] ? 1u : 0u);
        YellowMask |= uint8(Bits << (S * 2));
    }
    Key.SectorYellowMask = YellowMask;
    Key.SafeZonePctInt = uint8(FMath::Clamp(FMath::RoundToInt(Car.Settings.HudSafeZoneMarginPct * 100.0), 0, 20));
    Key.FlagsMask = (Car.Settings.bHud ? 0x01u : 0u)
        | (bUseBroadcastHud ? 0x02u : 0u)
        | (Car.IsSpectatorSession() ? 0x04u : 0u)
        | (Car.bAutoDrive ? 0x08u : 0u)
        | (WindV.bGust ? 0x10u : 0u)
        | (WindV.bShowingForecast ? 0x20u : 0u);
    const bool bGridHold = Car.IsStartHoldActive() && Car.GetRaceElapsedSeconds() <= 0.01;
    Key.VisibilityFlagsMask = (bGridHold ? 0x01u : 0u)
        | (Car.IsInMenu() ? 0x02u : 0u)
        | (Car.IsSettingsOpen() ? 0x04u : 0u)
        | (Car.IsPauseMenuOpen() ? 0x08u : 0u)
        | (Car.IsRaceResultsOpen() ? 0x10u : 0u)
        | (Car.bInspect ? 0x20u : 0u)
        | (TourInput::IsGamepad() ? 0x40u : 0u);
    return Key;
}

namespace
{
    FCriticalSection GContinuousDeltaMutex;
    TMap<const FTourTelemetry*, FContinuousDeltaSnapshot> GContinuousDeltaMap;
    constexpr int32 MaxContinuousDeltaEntries = 64;
    EStandingsGapMode GStandingsGapMode = EStandingsGapMode::GapToLeader;

    FString FormatShortClockHud(double Seconds)
    {
        if (!FMath::IsFinite(Seconds) || Seconds <= 0.001)
        {
            return FString(TEXT("\u2014"));
        }
        const int32 TotalMs = FMath::Max(1, FMath::RoundToInt(Seconds * 1000.0));
        const int32 Min = TotalMs / 60000;
        const int32 Sec = (TotalMs / 1000) % 60;
        const int32 Ms = TotalMs % 1000;
        return FString::Printf(TEXT("%d:%02d.%03d"), Min, Sec, Ms);
    }

    FString FormatSectorTimeShort(double Seconds)
    {
        if (!FMath::IsFinite(Seconds) || Seconds <= 0.001)
        {
            return FString(TEXT("\u2014"));
        }
        if (Seconds >= 60.0)
        {
            return FormatShortClockHud(Seconds);
        }
        return FString::Printf(TEXT("%.3f"), Seconds);
    }
}

FContinuousDeltaSnapshot GetContinuousDeltaSnapshot(const FTourTelemetry& Telemetry)
{
    FScopeLock Lock(&GContinuousDeltaMutex);
    if (const FContinuousDeltaSnapshot* Found = GContinuousDeltaMap.Find(&Telemetry))
    {
        return *Found;
    }
    return FContinuousDeltaSnapshot();
}

void ResetContinuousDeltaSnapshot(const FTourTelemetry& Telemetry)
{
    FScopeLock Lock(&GContinuousDeltaMutex);
    GContinuousDeltaMap.Remove(&Telemetry);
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

EStandingsGapMode GetStandingsGapMode()
{
    return GStandingsGapMode;
}

void SetStandingsGapMode(EStandingsGapMode Mode)
{
    GStandingsGapMode = Mode;
}

EStandingsGapMode ToggleStandingsGapMode()
{
    GStandingsGapMode = (GStandingsGapMode == EStandingsGapMode::GapToLeader)
        ? EStandingsGapMode::IntervalToAhead
        : EStandingsGapMode::GapToLeader;
    return GStandingsGapMode;
}

const TCHAR* StandingsModeHeaderLabel(EStandingsGapMode Mode)
{
    return (Mode == EStandingsGapMode::IntervalToAhead) ? TEXT("INT") : TourHudLayout::StandingsGapLabel();
}

FString FormatStandingsRowGapOrInt(
    const TArray<TourRace::FCarStanding>& Rows,
    int32 RowIndex,
    EStandingsGapMode Mode,
    bool bGridHold)
{
    if (!Rows.IsValidIndex(RowIndex))
    {
        return FString(TEXT("\u2014"));
    }
    const TourRace::FCarStanding& R = Rows[RowIndex];
    if (bGridHold || R.Rank == 1 || RowIndex == 0)
    {
        return FString(TEXT("\u2014"));
    }
    if (Mode == EStandingsGapMode::IntervalToAhead)
    {
        const TourRace::FCarStanding& Prev = Rows[RowIndex - 1];
        const int32 DeltaLaps = R.LapsBehind - Prev.LapsBehind;
        if (DeltaLaps > 0)
        {
            return FString::Printf(TEXT("+%dL"), DeltaLaps);
        }
        const double IntervalS = FMath::Max(0.0, R.GapToLeaderS - Prev.GapToLeaderS);
        return FString::Printf(TEXT("+%.3f"), IntervalS);
    }
    if (R.LapsBehind > 0)
    {
        return FString::Printf(TEXT("+%dL"), R.LapsBehind);
    }
    return FString::Printf(TEXT("+%.3f"), FMath::Max(0.0, R.GapToLeaderS));
}

FPauseRaceSummaryView EvaluatePauseRaceSummary(const FPauseRaceSummaryInput& In)
{
    FPauseRaceSummaryView Out;
    const int32 SafeLap = FMath::Max(1, In.CurrentLap);
    if (In.TotalLaps > 0)
    {
        const int32 ClampedLap = FMath::Clamp(SafeLap, 1, In.TotalLaps);
        Out.LapText = TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7B2C %d/%d \u5708"), ClampedLap, In.TotalLaps)
            : FString::Printf(TEXT("LAP %d/%d"), ClampedLap, In.TotalLaps);
    }
    else
    {
        Out.LapText = TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7B2C %d \u5708"), SafeLap)
            : FString::Printf(TEXT("LAP %02d"), SafeLap);
    }

    if (In.bMultiCar && In.TotalCars > 1)
    {
        const int32 SafeRank = FMath::Clamp(In.Rank, 1, In.TotalCars);
        Out.RankText = TourLoc::IsChinese()
            ? FString::Printf(TEXT("P%d/%d"), SafeRank, In.TotalCars)
            : FString::Printf(TEXT("P%d / %d"), SafeRank, In.TotalCars);
    }
    else
    {
        Out.RankText = TourLoc::Pick(TEXT("SOLO"), TEXT("\u5355\u8F66"));
    }

    const FString BestStr = (FMath::IsFinite(In.BestLapS) && In.BestLapS > 0.01)
        ? FormatShortClockHud(In.BestLapS)
        : FString(TEXT("\u2014"));
    Out.BestLapText = TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u6700\u5FEB %s"), *BestStr)
        : FString::Printf(TEXT("BEST %s"), *BestStr);

    if (In.bDamageRecovering)
    {
        Out.DamageText = TourLoc::Pick(TEXT("REPAIR"), TEXT("\u4FEE\u590D\u4E2D"));
        Out.DamageColor = RaceHud::FocusAmber;
    }
    else if (In.bHasDamage)
    {
        Out.DamageText = TourLoc::Pick(TEXT("DAMAGE"), TEXT("\u8F66\u635F"));
        Out.DamageColor = In.bDamageCritical ? RaceHud::Critical : RaceHud::Caution;
    }
    else
    {
        Out.DamageText = TourLoc::Pick(TEXT("OK"), TEXT("\u5B8C\u597D"));
        Out.DamageColor = RaceHud::Positive;
    }
    return Out;
}

FRaceResultsStewardSummary EvaluateRaceResultsStewardSummary(
    const TourRaceRules::FCarPenaltyLedger* Ledger,
    const TourRace::FCarRaceResult* RefRow)
{
    FRaceResultsStewardSummary Out;
    const int32 Warnings = Ledger ? Ledger->WarningCount : (RefRow ? RefRow->WarningCount : 0);
    const int32 Penalties = Ledger ? Ledger->PenaltyCount : (RefRow ? RefRow->PenaltyCount : 0);
    const int32 SevereCuts = Ledger ? Ledger->SevereCutCount : 0;
    const double PenaltyS = (Ledger && Ledger->TotalPenaltyS > 0.05)
        ? Ledger->TotalPenaltyS
        : (RefRow ? RefRow->TotalPenaltyS : 0.0);

    if (PenaltyS <= 0.05 && Warnings <= 0 && SevereCuts <= 0)
    {
        Out.bClean = true;
        Out.bHasPenalty = false;
        Out.AccentColor = MenuA2::EmeraldText;
        Out.SummaryText = TourLoc::Pick(
            TEXT("STEWARD  \u00B7  CLEAN RACE (0 WARNINGS)"),
            TEXT("\u8D5B\u4F1A\u5224\u7F5A  \u00B7  \u96F6\u8FDD\u89C4\u5B8C\u8D5B"));
        return Out;
    }

    Out.bClean = false;
    Out.bHasPenalty = (PenaltyS > 0.05);
    Out.AccentColor = Out.bHasPenalty ? MenuA2::WarnAmber : MenuA2::Brass;

    TArray<FString, TInlineAllocator<3>> Parts;
    if (SevereCuts > 0)
    {
        Parts.Add(TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u5207\u5F2F\u91CD\u7F5A \u00D7%d"), SevereCuts)
            : FString::Printf(TEXT("CORNER CUT \u00D7%d"), SevereCuts));
    }
    if (Warnings > 0)
    {
        Parts.Add(TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u8D5B\u9053\u9650\u5236\u8B66\u544A %d \u6B21"), Warnings)
            : FString::Printf(TEXT("TRACK LIMITS %d"), Warnings));
    }
    if (PenaltyS > 0.05)
    {
        Parts.Add(TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7D2F\u8BA1\u7F5A\u65F6 +%.1fs"), PenaltyS)
            : FString::Printf(TEXT("PENALTY +%.1fs (%d)"), PenaltyS, FMath::Max(1, Penalties)));
    }
    const FString Prefix = TourLoc::Pick(TEXT("STEWARD"), TEXT("\u8D5B\u4F1A\u5224\u7F5A"));
    Out.SummaryText = FString::Printf(TEXT("%s  \u00B7  %s"), *Prefix, *FString::Join(Parts, TEXT("  \u00B7  ")));
    return Out;
}

FString FormatRaceResultsBestSectorsLine(const double (&BestSectorsS)[3])
{
    const FString S1 = FormatSectorTimeShort(BestSectorsS[0]);
    const FString S2 = FormatSectorTimeShort(BestSectorsS[1]);
    const FString S3 = FormatSectorTimeShort(BestSectorsS[2]);
    const TCHAR* Prefix = TourLoc::Pick(TEXT("BEST SECTORS"), TEXT("\u6700\u4F73\u8D5B\u6BB5"));
    return FString::Printf(TEXT("%s   S1 %s   S2 %s   S3 %s"), Prefix, *S1, *S2, *S3);
}

// =========================================================================
// HUD & UI 2.0 Wave 2: Single-Slot 100% English D-Pad MFD + GTWC Broadcast
// =========================================================================
namespace
{
    EMfdPage GMfdPinnedPage = EMfdPage::Off;
    bool GSpectateBroadcastHudEnabled = true;

    const TCHAR* FormatTcTierShort(int32 TcTierIndex)
    {
        switch (FMath::Clamp(TcTierIndex, 0, 3))
        {
            case 0: return TEXT("OFF");
            case 1: return TEXT("LOW");
            case 2: return TEXT("MED");
            case 3: return TEXT("HIGH");
            default: return TEXT("LOW");
        }
    }

    const TCHAR* FormatAbsShortName(int32 AbsModeIndex)
    {
        switch (FMath::Clamp(AbsModeIndex, 0, 4))
        {
            case 0: return TEXT("0 OFF");
            case 1: return TEXT("1 COMP");
            case 2: return TEXT("2 WEAK");
            case 3: return TEXT("3 DEF");
            case 4: return TEXT("4 STR");
            default: return TEXT("3 DEF");
        }
    }

    int32 ResolveCarRacingNumber(const TourRace::FDriverIdentity& Id, int32 CarIndex)
    {
        return ResolveHudCarRacingNumber(Id, CarIndex);
    }

    FString FormatMfdClockShort(double Seconds)
    {
        if (!FMath::IsFinite(Seconds) || Seconds <= 0.01)
        {
            return FString(TEXT("\u2014"));
        }
        const int32 Ms = FMath::Max(0, FMath::RoundToInt(Seconds * 1000.0));
        return FString::Printf(TEXT("%d:%02d.%03d"), Ms / 60000, (Ms / 1000) % 60, Ms % 1000);
    }

    FString FormatMfdSectorShort(double Seconds)
    {
        if (!FMath::IsFinite(Seconds) || Seconds <= 0.01)
        {
            return FString(TEXT("\u2014"));
        }
        return FString::Printf(TEXT("%.2f"), Seconds);
    }
}

EMfdPage GetMfdPinnedPage()
{
    return GMfdPinnedPage;
}

void SetMfdPinnedPage(EMfdPage Page)
{
    const int32 Raw = int32(Page);
    GMfdPinnedPage = (Raw >= 0 && Raw < int32(EMfdPage::Count)) ? Page : EMfdPage::Off;
}

EMfdPage CycleMfdPage(int32 Delta)
{
    const int32 Count = int32(EMfdPage::Count);
    const int32 Step = (Delta >= 0) ? 1 : -1;
    const int32 Next = (int32(GMfdPinnedPage) + Step + Count) % Count;
    GMfdPinnedPage = EMfdPage(Next);
    return GMfdPinnedPage;
}

const TCHAR* MfdPageTitle(EMfdPage Page)
{
    switch (Page)
    {
        case EMfdPage::Electronics: return TEXT("ELECTRONICS");
        case EMfdPage::TyresBrakes: return TEXT("TYRES & BRAKES");
        case EMfdPage::Relative:    return TEXT("RELATIVE");
        case EMfdPage::Stint:       return TEXT("STINT");
        case EMfdPage::Off:
        default:                    return TEXT("OFF");
    }
}

const TCHAR* MfdPageShortTab(EMfdPage Page)
{
    switch (Page)
    {
        case EMfdPage::Electronics: return TEXT("ELC");
        case EMfdPage::TyresBrakes: return TEXT("TYR");
        case EMfdPage::Relative:    return TEXT("REL");
        case EMfdPage::Stint:       return TEXT("STN");
        case EMfdPage::Off:
        default:                    return TEXT("OFF");
    }
}

FMfdEffectivePageView EvaluateMfdEffectivePage(
    EMfdPage PinnedPage,
    const FTourMfdTelemetry& Mfd,
    bool bHudVisible,
    bool bSpectateMode,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bInspect)
{
    FMfdEffectivePageView Out;
    if (!bHudVisible || bSpectateMode || bInMenu || bSettingsOpen || bPauseOpen || bResultsOpen || bInspect)
    {
        return Out;
    }

    const float LiveAlpha = (Mfd.bValid && Mfd.bVisible && FMath::IsFinite(Mfd.ActiveAlpha))
        ? FMath::Clamp(Mfd.ActiveAlpha, 0.f, 1.f)
        : 0.f;
    const bool bAutoFocusElectronics = (LiveAlpha > 0.01f);

    if (bAutoFocusElectronics)
    {
        Out.bVisible = true;
        Out.bAutoPopupActive = (PinnedPage == EMfdPage::Off);
        Out.EffectivePage = EMfdPage::Electronics;
        Out.Opacity = (PinnedPage == EMfdPage::Off) ? LiveAlpha : 1.f;
        Out.InteractiveFocusAlpha = LiveAlpha;
    }
    else if (PinnedPage != EMfdPage::Off)
    {
        Out.bVisible = true;
        Out.bAutoPopupActive = false;
        Out.EffectivePage = PinnedPage;
        Out.Opacity = 1.f;
        Out.InteractiveFocusAlpha = 0.f;
    }

    if (Out.bVisible)
    {
        Out.PanelRectDesign = FTourHudRect{
            MfdHud::PanelDesignX,
            MfdHud::PanelDesignY,
            MfdHud::PanelDesignW,
            MfdHud::PanelDesignH,
            true
        };
    }
    return Out;
}

FMfdElectronicsView EvaluateMfdElectronicsView(
    const FTourMfdTelemetry& Mfd,
    const FTourTelemetry& Data,
    bool bIsGT3)
{
    FMfdElectronicsView Out;
    Out.bIsGT3 = bIsGT3;
    const bool bHasMfd = Mfd.bValid;
    Out.bBrakeBiasEditable = bHasMfd && Mfd.bBrakeBiasEditable;
    Out.SelectedRow = bHasMfd ? Mfd.SelectedRow : ETourMfdRow::BrakeBias;
    Out.FocusAlpha = (bHasMfd && Mfd.bVisible && FMath::IsFinite(Mfd.ActiveAlpha))
        ? FMath::Clamp(Mfd.ActiveAlpha, 0.f, 1.f)
        : 0.f;

    // Row 0: Brake Bias (editable FIA GT3 balance bar vs read-only fixed EV bypass on SU7 Ultra).
    {
        FMfdElectronicsRowView& R = Out.Rows[0];
        R.RowId = ETourMfdRow::BrakeBias;
        R.Label = TEXT("BRAKE BIAS");
        R.bSelected = (Out.SelectedRow == ETourMfdRow::BrakeBias);
        R.bEditable = Out.bBrakeBiasEditable;
        const float BiasPct = bHasMfd && FMath::IsFinite(Mfd.BrakeBiasFrontPct) ? Mfd.BrakeBiasFrontPct : 61.0f;
        const float DeltaPct = bHasMfd && FMath::IsFinite(Mfd.BrakeBiasDeltaPct) ? Mfd.BrakeBiasDeltaPct : 0.0f;
        const float MinPct = bHasMfd && FMath::IsFinite(Mfd.BrakeBiasMinPct) ? Mfd.BrakeBiasMinPct : 55.0f;
        const float MaxPct = bHasMfd && FMath::IsFinite(Mfd.BrakeBiasMaxPct) ? Mfd.BrakeBiasMaxPct : 67.0f;
        R.BarFill01 = (MaxPct > MinPct + 0.01f) ? FMath::Clamp((BiasPct - MinPct) / (MaxPct - MinPct), 0.f, 1.f) : 0.5f;

        if (Out.bBrakeBiasEditable)
        {
            R.ValueText = FString::Printf(TEXT("%.1f%%"), BiasPct);
            if (FMath::Abs(DeltaPct) >= 0.05f)
            {
                R.SubText = (DeltaPct > 0.f)
                    ? FString::Printf(TEXT("+%.1f%%"), DeltaPct)
                    : FString::Printf(TEXT("\u2212%.1f%%"), -DeltaPct);
                R.ValueColor = RaceHud::FocusAmber;
            }
            else
            {
                R.SubText = TEXT("STD");
                R.ValueColor = RaceHud::Primary;
            }
        }
        else
        {
            R.ValueText = FString::Printf(TEXT("%.1f%%"), BiasPct);
            R.SubText = TEXT("FIXED");
            R.ValueColor = RaceHud::Secondary;
        }
    }

    // Row 1: Traction Control (GT3 TC1/TC2 or SU7 eTCS).
    {
        FMfdElectronicsRowView& R = Out.Rows[1];
        R.RowId = ETourMfdRow::TractionControl;
        R.Label = bIsGT3 ? TEXT("TRACTION (TC)") : TEXT("TRACTION (eTCS)");
        R.bSelected = (Out.SelectedRow == ETourMfdRow::TractionControl);
        R.bEditable = true;
        const int32 Tier = bHasMfd ? FMath::Clamp(Mfd.TcTierIndex, 0, 3) : 1;
        const double Tc1 = bHasMfd ? double(Mfd.TcLevel) : (bIsGT3 ? Data.Tc1Level : Data.EtcsLevel);
        const double Tc2 = bHasMfd ? double(Mfd.Tc2Level) : (bIsGT3 ? Data.Tc2Level : 0.0);
        const int32 Tc1Step = AssistLevelToStep10(Tc1);
        const int32 Tc2Step = AssistLevelToStep10(Tc2);
        R.BarFill01 = float(Tier) / 3.f;
        R.ValueText = FormatTcTierShort(Tier);
        if (Tier == 0)
        {
            R.SubText = TEXT("0");
            R.ValueColor = RaceHud::Caution;
        }
        else if (bIsGT3)
        {
            R.SubText = FString::Printf(TEXT("%d/%d"), Tc1Step, Tc2Step);
            R.ValueColor = RaceHud::Primary;
        }
        else
        {
            R.SubText = FString::Printf(TEXT("LV %d"), Tc1Step);
            R.ValueColor = RaceHud::Primary;
        }
    }

    // Row 2: ABS Mode (0=OFF .. 4=STR).
    {
        FMfdElectronicsRowView& R = Out.Rows[2];
        R.RowId = ETourMfdRow::Abs;
        R.Label = TEXT("ABS MODE");
        R.bSelected = (Out.SelectedRow == ETourMfdRow::Abs);
        R.bEditable = true;
        const int32 AbsIdx = bHasMfd ? FMath::Clamp(Mfd.AbsModeIndex, 0, 4) : FMath::Clamp(Data.AbsModeIndex, 0, 4);
        R.BarFill01 = float(AbsIdx) / 4.f;
        R.ValueText = FormatAbsShortName(AbsIdx);
        R.SubText = (AbsIdx == 0) ? TEXT("MANUAL") : TEXT("ACTIVE");
        R.ValueColor = (AbsIdx == 0) ? RaceHud::Caution : RaceHud::Primary;
    }

    Out.FooterHint = TourInput::IsGamepad()
        ? FString(TEXT("D-PAD TUNE  \u00B7  L3 PAGE"))
        : FString(TEXT("ARROWS TUNE  \u00B7  N PAGE"));
    return Out;
}

FMfdTyresBrakesView EvaluateMfdTyresBrakesView(const FTourTelemetry& Data)
{
    FMfdTyresBrakesView Out;
    static const TCHAR* CornerTags[4] = {TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR")};
    const bool bStale = Data.IsStale();

    for (int32 I = 0; I < 4; ++I)
    {
        FMfdTyreCornerView& CV = Out.Corners[I];
        CV.CornerTag = CornerTags[I];
        const auto& Snap = Data.TireDisplay[I];
        CV.bDamaged = !bStale && Snap.bDamaged;
        if (!bStale && Snap.bThermalValid && FMath::IsFinite(Snap.DisplayTempC))
        {
            CV.bThermalValid = true;
            CV.TempC = float(Snap.DisplayTempC);
            CV.TempText = FString::Printf(TEXT("%d\u00B0C"), FMath::RoundToInt32(Snap.DisplayTempC));
            CV.TempColor = HudThermalColor(Snap.DisplayTempC, Snap.OptimalLowC, Snap.OptimalHighC);
        }
        else
        {
            CV.bThermalValid = false;
            CV.TempText = TEXT("\u2014\u00B0C");
            CV.TempColor = RaceHud::Secondary;
        }

        if (!bStale && FMath::IsFinite(Snap.PressureKPa) && Snap.PressureKPa > 10.0)
        {
            const double Psi = Snap.PressureKPa * MfdHud::KPaToPsi;
            CV.PressureText = FString::Printf(TEXT("%.1f PSI"), Psi);
        }
        else
        {
            CV.PressureText = TEXT("\u2014 PSI");
        }

        const double WearClamped = (!bStale && FMath::IsFinite(Snap.Wear)) ? FMath::Clamp(Snap.Wear, 0.0, 1.0) : 0.0;
        CV.LifeFrac01 = float(1.0 - WearClamped);
        CV.LifeText = bStale
            ? FString(TEXT("\u2014%"))
            : FString::Printf(TEXT("%d%%"), FMath::Clamp(FMath::RoundToInt(CV.LifeFrac01 * 100.f), 0, 100));

        // HUD 2.3A: Route MFD Page 2 aquaplane strictly through shared ShouldShowWheelWaterLiftCue
        // (> 0.08 exclusive + bHydroplaneValid + [0..1]) for 1:1 Driving Strip parity.
        const bool bWaterLift = ShouldShowWheelWaterLiftCue(Snap.HydroplaneFactor, Snap.bHydroplaneValid, bStale);
        const double HydroClamped = (!bStale && Snap.bHydroplaneValid && FMath::IsFinite(Snap.HydroplaneFactor))
            ? FMath::Clamp(Snap.HydroplaneFactor, 0.0, 1.0) : 0.0;
        CV.HydroplaneFactor = float(HydroClamped);
        CV.bAquaplaning = bWaterLift;
        if (CV.bAquaplaning)
        {
            Out.bAnyAquaplaning = true;
        }
    }
    if (Out.bAnyAquaplaning)
    {
        Out.AquaStatusText = TEXT("AQUA");
    }

    const bool bFrontValid = !bStale && FMath::IsFinite(Data.BrakeDiscFrontC)
        && (Data.bBrakeDiscFrontValid || Data.BrakeDiscFrontC > 0.0);
    const bool bRearValid  = !bStale && Data.bBrakeDiscRearValid && FMath::IsFinite(Data.BrakeDiscRearC);
    const double DiscFrontC = bFrontValid ? Data.BrakeDiscFrontC : 0.0;
    const double DiscRearC  = bRearValid  ? Data.BrakeDiscRearC  : 0.0;
    const double PadC  = (!bStale && FMath::IsFinite(Data.BrakePadFrontC))  ? Data.BrakePadFrontC  : 0.0;
    const double FlC   = (!bStale && FMath::IsFinite(Data.BrakeFluidC))     ? Data.BrakeFluidC     : 0.0;
    const double Fade  = (!bStale && FMath::IsFinite(Data.BrakeFadeMin))    ? Data.BrakeFadeMin    : 1.0;

    Out.bRearDiscValid = bRearValid;
    Out.DiscTempText     = bFrontValid ? FString::Printf(TEXT("F %d\u00B0"), FMath::RoundToInt32(DiscFrontC)) : FString(TEXT("F \u2014"));
    Out.RearDiscTempText = bRearValid  ? FString::Printf(TEXT("R %d\u00B0"), FMath::RoundToInt32(DiscRearC))  : FString(TEXT("R \u2014"));
    Out.PadTempText      = bStale ? FString(TEXT("PAD \u2014")) : FString::Printf(TEXT("PAD %d\u00B0"), FMath::RoundToInt32(PadC));
    Out.FluidTempText    = bStale ? FString(TEXT("FLD \u2014")) : FString::Printf(TEXT("FLD %d\u00B0"), FMath::RoundToInt32(FlC));

    // HUD 2.3A: Unify brake fade (< 0.95) with TopCenter BRAKE FADE alert and front/rear rotor heat
    // (480 C Amber / 600 C Red hysteresis) with Driving Strip axle brake heat icons.
    const ETourBrakeHeatCueState FrontHeatState = TourHudLayout::StepBrakeHeatCueHysteresis(
        Data.BrakeHeatFrontState, DiscFrontC, bFrontValid, bStale);
    const ETourBrakeHeatCueState RearHeatState = TourHudLayout::StepBrakeHeatCueHysteresis(
        Data.BrakeHeatRearState, DiscRearC, bRearValid, bStale);

    Out.DiscColor = !bFrontValid ? RaceHud::Secondary
        : (FrontHeatState == ETourBrakeHeatCueState::Red) ? RaceHud::Critical
        : (FrontHeatState == ETourBrakeHeatCueState::Amber) ? RaceHud::FocusAmber
        : RaceHud::Primary;
    Out.RearDiscColor = !bRearValid ? RaceHud::Secondary
        : (RearHeatState == ETourBrakeHeatCueState::Red) ? RaceHud::Critical
        : (RearHeatState == ETourBrakeHeatCueState::Amber) ? RaceHud::FocusAmber
        : RaceHud::Primary;

    const bool bAnyFade = !bStale && (Fade < TourHudLayout::BrakeFadeAlertThreshold);
    const bool bAnyRedHeat = !bStale && (FrontHeatState == ETourBrakeHeatCueState::Red
        || RearHeatState == ETourBrakeHeatCueState::Red);
    const bool bAnyAmberHeat = !bStale && (Data.bBrakeWarning
        || FrontHeatState == ETourBrakeHeatCueState::Amber
        || RearHeatState == ETourBrakeHeatCueState::Amber
        || PadC >= 420.0);

    if (bAnyFade)
    {
        Out.BrakeStatusText = TEXT("FADE");
        Out.BrakeStatusColor = RaceHud::Critical;
        if (bFrontValid) Out.DiscColor = RaceHud::Critical;
    }
    else if (bAnyRedHeat)
    {
        Out.BrakeStatusText = TEXT("HOT");
        Out.BrakeStatusColor = RaceHud::Critical;
    }
    else if (bAnyAmberHeat)
    {
        Out.BrakeStatusText = TEXT("HOT");
        Out.BrakeStatusColor = RaceHud::FocusAmber;
    }
    else
    {
        Out.BrakeStatusText = TEXT("OK");
        Out.BrakeStatusColor = RaceHud::Positive;
    }

    Out.FooterHint = TourInput::IsGamepad()
        ? FString(TEXT("4-WHEEL THERMAL & PSI  \u00B7  L3 PAGE"))
        : FString(TEXT("4-WHEEL THERMAL & PSI  \u00B7  N PAGE"));
    return Out;
}

FMfdRelativeView EvaluateMfdRelativeView(
    const TArray<TourRace::FCarStanding>& Rows,
    int32 FocusCarIndex,
    double TrackLengthM)
{
    FMfdRelativeView Out;
    Out.FooterHint = TourInput::IsGamepad()
        ? FString(TEXT("TRACK RELATIVE GAP  \u00B7  L3 PAGE"))
        : FString(TEXT("TRACK RELATIVE GAP  \u00B7  N PAGE"));

    if (Rows.Num() <= 0)
    {
        Out.bSoloSession = true;
        return Out;
    }

    int32 FocusIdx = 0;
    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        if (Rows[I].CarIndex == FocusCarIndex)
        {
            FocusIdx = I;
            break;
        }
    }
    const TourRace::FCarStanding& Focus = Rows[FocusIdx];

    auto BuildRowView = [&](const TourRace::FCarStanding& R, bool bFocus, double RelGapS) -> FMfdRelativeRowView
    {
        FMfdRelativeRowView RV;
        RV.CarIndex = R.CarIndex;
        RV.Rank = R.Rank;
        RV.PosText = FString::Printf(TEXT("P%d"), R.Rank);
        RV.VehicleTag = TourVehicleRegistry::GetVehicleSpec(R.VehicleId).HudShortTag;
        RV.DriverCode = TourHudLayout::FormatStandingsDriverCode(R.Identity);
        RV.RelativeGapS = RelGapS;
        RV.bIsFocus = bFocus;
        if (bFocus)
        {
            RV.GapText = TEXT("\u2014");
            RV.LapClass = EMfdRelativeLapClass::SameLap;
            RV.TextColor = RaceHud::Surface;
        }
        else
        {
            if (R.LapCount > Focus.LapCount)
            {
                RV.LapClass = EMfdRelativeLapClass::AheadLap;
                RV.TextColor = RaceHud::Caution;
            }
            else if (R.LapCount < Focus.LapCount)
            {
                RV.LapClass = EMfdRelativeLapClass::BehindLap;
                RV.TextColor = RGB(0x93c5fd, 1.f);
            }
            else
            {
                RV.LapClass = EMfdRelativeLapClass::SameLap;
                RV.TextColor = RaceHud::Primary;
            }
            RV.GapText = (RelGapS >= 0.0)
                ? FString::Printf(TEXT("+%.1fs"), RelGapS)
                : FString::Printf(TEXT("\u2212%.1fs"), -RelGapS);
        }
        return RV;
    };

    if (Rows.Num() == 1)
    {
        Out.bSoloSession = true;
        Out.RowCount = 1;
        Out.Rows[0] = BuildRowView(Focus, true, 0.0);
        return Out;
    }

    const double SafeTrackLenM = (FMath::IsFinite(TrackLengthM) && TrackLengthM > 100.0) ? TrackLengthM : 5891.0;
    const double HalfTrackM = SafeTrackLenM * 0.5;
    const double FocusSpeedMps = FMath::Max(0.0, Focus.SpeedKph / 3.6);

    struct FRelCandidate
    {
        const TourRace::FCarStanding* Row = nullptr;
        double SignedDeltaM = 0.0;
        double SignedGapS = 0.0;
    };
    TArray<FRelCandidate> Ahead;
    TArray<FRelCandidate> Behind;

    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        if (I == FocusIdx) continue;
        const TourRace::FCarStanding& R = Rows[I];
        double DeltaM = FMath::Fmod(R.StationM - Focus.StationM, SafeTrackLenM);
        if (DeltaM > HalfTrackM) DeltaM -= SafeTrackLenM;
        else if (DeltaM < -HalfTrackM) DeltaM += SafeTrackLenM;

        const double RivalSpeedMps = FMath::Max(0.0, R.SpeedKph / 3.6);
        const double RefSpeedMps = FMath::Max(38.0, 0.5 * (FocusSpeedMps + RivalSpeedMps));
        double RelGapS = DeltaM / RefSpeedMps;
        // On same lap with small time deltas, prefer FIA progress-interpolated GapToLeaderS difference when consistent.
        if (R.LapCount == Focus.LapCount && FMath::Abs(DeltaM) < HalfTrackM * 0.5
            && FMath::IsFinite(R.GapToLeaderS) && FMath::IsFinite(Focus.GapToLeaderS))
        {
            const double LeaderDiffS = Focus.GapToLeaderS - R.GapToLeaderS;
            if ((DeltaM >= 0.0 && LeaderDiffS >= 0.0) || (DeltaM < 0.0 && LeaderDiffS <= 0.0))
            {
                if (FMath::Abs(LeaderDiffS) < 90.0)
                {
                    RelGapS = LeaderDiffS;
                }
            }
        }

        FRelCandidate Cand{&R, DeltaM, RelGapS};
        if (DeltaM >= 0.0) Ahead.Add(Cand);
        else Behind.Add(Cand);
    }

    // Closest ahead cars first (ascending DeltaM), then display farthest-ahead on top so order is:
    //   [Ahead #2] -> [Ahead #1] -> [FOCUS] -> [Behind #1] -> [Behind #2]
    Ahead.Sort([](const FRelCandidate& A, const FRelCandidate& B) { return A.SignedDeltaM < B.SignedDeltaM; });
    Behind.Sort([](const FRelCandidate& A, const FRelCandidate& B) { return A.SignedDeltaM > B.SignedDeltaM; });

    const int32 AheadKeep = FMath::Min(2, Ahead.Num());
    const int32 BehindKeep = FMath::Min(2, Behind.Num());

    int32 WriteIdx = 0;
    for (int32 I = AheadKeep - 1; I >= 0 && WriteIdx < FMfdRelativeView::MaxRows; --I)
    {
        Out.Rows[WriteIdx++] = BuildRowView(*Ahead[I].Row, false, FMath::Abs(Ahead[I].SignedGapS));
    }
    if (WriteIdx < FMfdRelativeView::MaxRows)
    {
        Out.Rows[WriteIdx++] = BuildRowView(Focus, true, 0.0);
    }
    for (int32 I = 0; I < BehindKeep && WriteIdx < FMfdRelativeView::MaxRows; ++I)
    {
        Out.Rows[WriteIdx++] = BuildRowView(*Behind[I].Row, false, -FMath::Abs(Behind[I].SignedGapS));
    }
    Out.RowCount = WriteIdx;
    return Out;
}

FMfdStintView EvaluateMfdStintView(
    const FTourTelemetry& Data,
    const FContinuousDeltaSnapshot& DeltaSnap,
    int32 CurrentLap,
    int32 TotalLaps,
    double LapElapsedS,
    double BestLapS,
    double LastLapS,
    bool bIsGT3,
    int32 TrackLimitWarnings,
    double TotalPenaltyS)
{
    FMfdStintView Out;
    Out.LapText = TourHudLayout::FormatLapHeader(CurrentLap, TotalLaps);
    Out.BestLapText = FormatMfdClockShort(BestLapS);
    const double EffLastS = (LastLapS > 0.01) ? LastLapS : DeltaSnap.LastLapS;
    Out.LastLapText = FormatMfdClockShort(EffLastS);
    const double EffPredS = (DeltaSnap.bDeltaValid && DeltaSnap.PredictedLapS > 0.01)
        ? DeltaSnap.PredictedLapS
        : ((LapElapsedS > 0.01 && BestLapS <= 0.01) ? LapElapsedS : 0.0);
    Out.PredLapText = FormatMfdClockShort(EffPredS);

    for (int32 I = 0; I < 3; ++I)
    {
        Out.SectorTexts[I] = FString::Printf(TEXT("S%d %s"), I + 1, *FormatMfdSectorShort(DeltaSnap.BestSectorS[I]));
    }

    const FDamageHudView DmgV = EvaluateDamageHudView(Data);
    if (!DmgV.bVisible)
    {
        Out.DamageValue = TEXT("OK");
        Out.DamageColor = RaceHud::Positive;
    }
    else if (DmgV.bRecovering)
    {
        Out.DamageValue = TEXT("REPAIR");
        Out.DamageColor = RaceHud::FocusAmber;
    }
    else
    {
        Out.DamageValue = DmgV.DetailText.IsEmpty() ? FString(TEXT("DAMAGED")) : DmgV.DetailText;
        Out.DamageColor = DmgV.bCritical ? RaceHud::Critical : RaceHud::Caution;
    }

    const TCHAR* CompStr = (Data.Weather.bValid && Data.Weather.ActiveCompound == ETourTireCompound::Wet)
        ? TEXT("WET") : TEXT("SLICK");
    if (!bIsGT3 && !Data.IsStale() && FMath::IsFinite(Data.BatterySocPct))
    {
        Out.ConditionRightText = FString::Printf(TEXT("%s  \u00B7  %d%% SOC"),
            CompStr, FMath::Clamp(FMath::RoundToInt32(Data.BatterySocPct), 0, 100));
    }
    else if (Data.Weather.bValid && FMath::IsFinite(Data.Weather.TrackTempC))
    {
        Out.ConditionRightText = FString::Printf(TEXT("%s  \u00B7  TRK %d\u00B0C"),
            CompStr, FMath::RoundToInt32(Data.Weather.TrackTempC));
    }
    else
    {
        Out.ConditionRightText = FString::Printf(TEXT("%s  \u00B7  %s"),
            CompStr, bIsGT3 ? TEXT("GT3") : TEXT("EV"));
    }

    if (FMath::IsFinite(TotalPenaltyS) && TotalPenaltyS > 0.05)
    {
        Out.StewardText = FString::Printf(TEXT("PEN +%.1fs"), TotalPenaltyS);
        Out.StewardColor = RaceHud::Caution;
    }
    else if (TrackLimitWarnings > 0)
    {
        const int32 Clamped = FMath::Clamp(TrackLimitWarnings, 1, TourRaceRules::WarningStrikeLimit);
        Out.StewardText = FString::Printf(TEXT("TL %d/%d"), Clamped, TourRaceRules::WarningStrikeLimit);
        Out.StewardColor = (TrackLimitWarnings >= TourRaceRules::WarningStrikeLimit)
            ? RaceHud::Critical
            : RaceHud::Caution;
    }
    else
    {
        Out.StewardText = TEXT("CLEAN");
        Out.StewardColor = RaceHud::Positive;
    }

    Out.FooterHint = TourInput::IsGamepad()
        ? FString(TEXT("LAP PACE & CONDITION  \u00B7  L3 PAGE"))
        : FString(TEXT("LAP PACE & CONDITION  \u00B7  N PAGE"));
    return Out;
}

bool IsSpectateBroadcastHudEnabled()
{
    return GSpectateBroadcastHudEnabled;
}

void SetSpectateBroadcastHudEnabled(bool bEnabled)
{
    GSpectateBroadcastHudEnabled = bEnabled;
}

bool ToggleSpectateBroadcastHud()
{
    GSpectateBroadcastHudEnabled = !GSpectateBroadcastHudEnabled;
    return GSpectateBroadcastHudEnabled;
}

FString StripLeadingRacingNumber(const FString& RawName)
{
    const FString Trimmed = RawName.TrimStartAndEnd();
    if (Trimmed.Len() < 2 || Trimmed[0] != TEXT('#'))
    {
        return Trimmed;
    }
    int32 Idx = 1;
    while (Idx < Trimmed.Len() && Trimmed[Idx] >= TEXT('0') && Trimmed[Idx] <= TEXT('9'))
    {
        ++Idx;
    }
    if (Idx == 1)
    {
        return Trimmed;
    }
    while (Idx < Trimmed.Len() && (Trimmed[Idx] == TEXT(' ') || Trimmed[Idx] == TEXT('\t')
        || Trimmed[Idx] == TEXT('-') || Trimmed[Idx] == TEXT(':') || Trimmed[Idx] == TEXT('\u00B7')))
    {
        ++Idx;
    }
    const FString Remainder = Trimmed.Mid(Idx).TrimStartAndEnd();
    return Remainder.IsEmpty() ? Trimmed : Remainder;
}

int32 ResolveHudCarRacingNumber(const TourRace::FDriverIdentity& Id, int32 CarIndex)
{
    const FString Trimmed = Id.DisplayName.TrimStartAndEnd();
    if (Trimmed.Len() >= 2 && Trimmed[0] == TEXT('#'))
    {
        int32 Idx = 1;
        int32 Parsed = 0;
        while (Idx < Trimmed.Len() && Trimmed[Idx] >= TEXT('0') && Trimmed[Idx] <= TEXT('9'))
        {
            Parsed = Parsed * 10 + int32(Trimmed[Idx] - TEXT('0'));
            ++Idx;
        }
        if (Idx > 1 && Parsed > 0)
        {
            return Parsed;
        }
    }
    if (Id.Role == TourRace::ECarRole::AI)
    {
        // GridSlot is 0-based (0..7) in TourRace::BuildGrid; never subtract 1.
        const int32 Ordinal = FMath::Max(0, Id.GridSlot >= 0 ? Id.GridSlot : CarIndex);
        return TourRace::AiSlotRacingNumber(Ordinal);
    }
    return FMath::Max(1, Id.GridSlot >= 0 ? (Id.GridSlot + 1) : (CarIndex + 1));
}

const TCHAR* FormatSpectateChaseCameraTag(FTourChaseCamera::EView View)
{
    switch (View)
    {
        case FTourChaseCamera::EView::Far:  return TEXT("FAR");
        case FTourChaseCamera::EView::Hood: return TEXT("HOOD");
        case FTourChaseCamera::EView::Close:
        default:                            return TEXT("CLOSE");
    }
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

FLinearColor ResolveBroadcastLiveryColor(const FLinearColor& RawColor, bool bHasColor)
{
    if (!bHasColor || !FMath::IsFinite(RawColor.R) || !FMath::IsFinite(RawColor.G) || !FMath::IsFinite(RawColor.B)
        || RawColor.A <= 0.05f)
    {
        return RaceHud::FocusAmber;
    }
    FLinearColor Out(
        FMath::Clamp(RawColor.R, 0.f, 1.f),
        FMath::Clamp(RawColor.G, 0.f, 1.f),
        FMath::Clamp(RawColor.B, 0.f, 1.f),
        1.f);
    // Lift ultra-dark paints (e.g. obsidian black) so 3 px livery stripes stay legible against #151517 charcoal.
    const float Lum = Out.GetLuminance();
    if (Lum < 0.08f)
    {
        Out = FMath::Lerp(Out, RGB(0xb8bcc6, 1.f), 0.55f);
        Out.A = 1.f;
    }
    return Out;
}

FString FormatBroadcastRpmText(double Rpm, bool bStale)
{
    if (bStale || !FMath::IsFinite(Rpm))
    {
        return FString(TEXT("\u2014"));
    }
    const int32 Rounded = FMath::Max(0, FMath::RoundToInt32(Rpm));
    if (Rounded >= 1000)
    {
        return FString::Printf(TEXT("%d,%03d"), Rounded / 1000, Rounded % 1000);
    }
    return FString::FromInt(Rounded);
}

void PopulateBroadcastTelemetryInput(
    FBroadcastLowerThirdInput& InOut,
    const FTourTelemetry& Data,
    float RawBrakeInput,
    float RawThrottleInput,
    bool bIsGT3)
{
    const bool bStale = Data.IsStale();
    InOut.bIsGT3 = bIsGT3;
    InOut.bStale = bStale;
    InOut.Gear = Data.Gear;
    InOut.SpeedKph = Data.SignedSpeedKph;
    InOut.Rpm = Data.Rpm;
    InOut.RedlineRpm = (Data.RedlineRpm > 100.0) ? Data.RedlineRpm : FMath::Max(100.0, Data.DisplayRedline);
    InOut.UpshiftRpm = Data.UpshiftRpm;
    InOut.bLimiterActive = Data.bLimiterActive;
    InOut.BrakeInput = RawBrakeInput;
    InOut.ThrottleInput = RawThrottleInput;
    InOut.EvPowerKw = Data.DCKW;
    InOut.EvSocPct = Data.BatterySocPct;

    const double DispLatG = Data.bHudAccelInit ? Data.HudLatG : Data.LateralG;
    const double DispLongG = Data.bHudAccelInit ? Data.HudLongG : Data.LongitudinalG;
    InOut.LatG = DispLatG;
    InOut.LongG = DispLongG;
    InOut.bAccelValid = !bStale && FMath::IsFinite(DispLatG) && FMath::IsFinite(DispLongG);

    const float SafeBrake = bStale ? 0.f : FMath::Clamp(RawBrakeInput, 0.f, 1.f);
    const float SafeThrottle = bStale ? 0.f : FMath::Clamp(RawThrottleInput, 0.f, 1.f);
    const double LiveTcCut = (SafeThrottle > 0.01f && Data.bTcBarActive && FMath::IsFinite(Data.EffectiveThrottleRatio))
        ? FMath::Clamp(1.0 - Data.EffectiveThrottleRatio / double(SafeThrottle), 0.0, 1.0)
        : 0.0;
    const bool bAbsArmed = (FMath::Clamp(Data.AbsModeIndex, 0, 4) > 0);
    const bool bTcArmed = bIsGT3
        ? (AssistLevelToStep10(Data.Tc1Level) > 0)
        : (AssistLevelToStep10(Data.EtcsLevel) > 0);

    InOut.bUseExplicitPedalModulation = true;
    InOut.PedalModulation = TourHudLayout::FTourPedalModulationInput{};
    InOut.PedalModulation.RawBrakeInput = double(SafeBrake);
    InOut.PedalModulation.RawThrottleInput = double(SafeThrottle);
    InOut.PedalModulation.MeanAbsScale = Data.MeanAbsScale;
    InOut.PedalModulation.TcCutFraction = LiveTcCut;
    InOut.PedalModulation.ShiftBlip = Data.ShiftBlipRatio;
    InOut.PedalModulation.bAbsArmed = bAbsArmed;
    InOut.PedalModulation.bAbsActive = Data.bAbsBarActive;
    InOut.PedalModulation.bTcArmed = bTcArmed;
    InOut.PedalModulation.bTcActive = Data.bTcBarActive;
    InOut.PedalModulation.bTcIgnitionCutPulse = Data.bTcIgnitionCutPulse;
    InOut.PedalModulation.bIsGT3 = bIsGT3;
    InOut.PedalModulation.bStale = bStale;

    const FDamageHudView DmgV = EvaluateDamageHudView(Data);
    InOut.bHasDamage = DmgV.bVisible;
    InOut.bDamageRecovering = DmgV.bRecovering;
    InOut.bDamageCritical = DmgV.bCritical;

    for (int32 I = 0; I < 4; ++I)
    {
        FBroadcastTyreUsageInput& TOut = InOut.Tyres[I];
        const auto& Tire = Data.Tires[I];
        const auto& Snap = Data.TireDisplay[I];
        TOut.Usage01 = Tire.Usage;
        TOut.bUsageValid = !bStale && Tire.bUsageValid && FMath::IsFinite(Tire.Usage);
        TOut.TempC = Snap.DisplayTempC;
        TOut.OptLowC = Snap.OptimalLowC;
        TOut.OptHighC = Snap.OptimalHighC;
        TOut.bThermalValid = !bStale && Snap.bThermalValid && FMath::IsFinite(Snap.DisplayTempC);
        TOut.bDamaged = !bStale && Snap.bDamaged;
    }
}

FSpectateCameraBadgeView EvaluateSpectateCameraBadgeView(
    bool bHudVisible,
    bool bSpectatorSession,
    bool bTvCameraActive,
    bool bTvAutoBattle,
    bool bTvManualHold,
    const FString& TvZoneLabel,
    FTourChaseCamera::EView ChaseView,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bInspect)
{
    FSpectateCameraBadgeView Out;
    if (!bHudVisible || (!bSpectatorSession && !bTvCameraActive)
        || bInMenu || bSettingsOpen || bPauseOpen || bResultsOpen || bInspect)
    {
        return Out;
    }

    Out.bVisible = true;
    Out.ModeColor = RaceHud::FocusAmber;
    Out.AccentBarColor = RaceHud::FocusAmber;
    Out.MaxRectDesign = FTourHudRect{
        BroadcastHud::CameraBadgeDesignX,
        BroadcastHud::CameraBadgeDesignY,
        BroadcastHud::CameraBadgeMaxW,
        BroadcastHud::CameraBadgeDesignH,
        true
    };

    if (bTvCameraActive)
    {
        Out.ModeText = bTvAutoBattle
            ? (bTvManualHold ? FString(TEXT("TV HOLD")) : FString(TEXT("TV AUTO")))
            : FString(TEXT("TV CAM"));
        Out.ZoneText = TvZoneLabel.TrimStartAndEnd().ToUpper();
    }
    else
    {
        Out.ModeText = FormatSpectateChaseCameraTag(ChaseView);
        Out.ZoneText.Reset();
    }
    return Out;
}

FBroadcastLowerThirdView EvaluateBroadcastLowerThirdView(
    const FBroadcastLowerThirdInput& In,
    bool bHudVisible,
    bool bSpectateBroadcastActive,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bInspect)
{
    FBroadcastLowerThirdView Out;
    if (!bHudVisible || !bSpectateBroadcastActive || bInMenu || bSettingsOpen || bPauseOpen || bResultsOpen || bInspect)
    {
        return Out;
    }

    Out.bVisible = true;
    Out.bHasCameraBadgeInLowerThird = false;
    Out.SpeedCenterDesignX = BroadcastHud::LowerThirdSpeedCenterX; // 960.f @ 1920 -> 1280.f @ 2560
    Out.RectDesign = FTourHudRect{
        BroadcastHud::LowerThirdDesignX,
        BroadcastHud::LowerThirdDesignY,
        BroadcastHud::LowerThirdDesignW,
        BroadcastHud::LowerThirdDesignH,
        true
    };

    const int32 SafeRank = FMath::Max(1, In.Rank);
    Out.PositionText = FString::Printf(TEXT("P%d"), SafeRank);
    Out.PositionBgColor = RaceHud::Header;
    Out.PositionInkColor = RaceHud::FocusAmber;
    Out.LiveryStripeColor = ResolveBroadcastLiveryColor(In.LiveryColor, In.bHasLiveryColor);

    Out.NumberText = FString::Printf(TEXT("#%d"), FMath::Max(1, In.RacingNumber));
    // Always strictly English on in-race broadcast graphics (never pass DisplayNameZh)
    // and strip any embedded "#NN " prefix so the number pill and driver name never duplicate.
    Out.DriverNameText = StripLeadingRacingNumber(
        TourHudLayout::FormatSpectateFocusDriverName(In.DriverNameEn, In.Archetype)).ToUpper();
    if (In.bIsAiDriver)
    {
        Out.ArchetypeTag = TourHudLayout::FormatSpectateFocusArchetypeTag(In.Archetype, In.bCustomDriverDNA);
    }

    const auto& VehSpec = TourVehicleRegistry::GetVehicleSpec(In.VehicleId);
    Out.VehicleModelText = FString(VehSpec.HudModelLabel).ToUpper();
    Out.bIsWetCompound = (In.TireCompound == ETourTireCompound::Wet);
    Out.CompoundText = Out.bIsWetCompound ? TEXT("WET") : TEXT("SLICK");

    // Quiet DMG indicator (left flank row 3)
    if (In.bStale)
    {
        Out.DamageText = TEXT("DMG \u2014");
        Out.bDamageIssue = false;
        Out.DamageColor = RaceHud::Secondary;
    }
    else if (In.bDamageRecovering)
    {
        Out.DamageText = TEXT("DMG REPAIR");
        Out.bDamageIssue = true;
        Out.DamageColor = RaceHud::FocusAmber;
    }
    else if (In.bHasDamage)
    {
        Out.DamageText = In.bDamageCritical ? TEXT("DMG HEAVY") : TEXT("DMG MINOR");
        Out.bDamageIssue = true;
        Out.DamageColor = In.bDamageCritical ? RaceHud::Critical : RaceHud::FocusAmber;
    }
    else
    {
        Out.DamageText = TEXT("DMG OK");
        Out.bDamageIssue = false;
        Out.DamageColor = RaceHud::Secondary;
    }

    Out.bIsEv = !In.bIsGT3;
    if (In.bStale)
    {
        Out.GearText = TEXT("\u2014");
        Out.SpeedText = TEXT("\u2014");
        Out.RpmText = TEXT("\u2014");
        Out.RpmFrac01 = 0.f;
        Out.EvFlowText = TEXT("\u2014");
        Out.EvFlowColor = RaceHud::Secondary;
        Out.EvKwText = TEXT("\u2014");
        Out.EvSocText = TEXT("\u2014%");
        Out.EvBarSignedFrac = 0.f;
    }
    else
    {
        Out.GearText = In.bIsGT3
            ? ((In.Gear < 0) ? FString(TEXT("R")) : (In.Gear == 0) ? FString(TEXT("N")) : FString::FromInt(In.Gear))
            : ((In.SpeedKph < -0.8) ? FString(TEXT("R")) : FString(TEXT("D")));
        Out.SpeedText = FMath::IsFinite(In.SpeedKph)
            ? FString::FromInt(FMath::RoundToInt32(FMath::Abs(In.SpeedKph)))
            : FString(TEXT("\u2014"));

        if (In.bIsGT3)
        {
            const double Red = (FMath::IsFinite(In.RedlineRpm) && In.RedlineRpm > 1000.0) ? In.RedlineRpm : 8600.0;
            const double RpmVal = FMath::IsFinite(In.Rpm) ? FMath::Max(0.0, In.Rpm) : 0.0;
            Out.RpmText = FormatBroadcastRpmText(RpmVal, false);
            Out.RpmFrac01 = FMath::Clamp(float(RpmVal / Red), 0.f, 1.f);
            Out.bShiftAlert = (In.UpshiftRpm > 100.0) ? (RpmVal >= In.UpshiftRpm) : (Out.RpmFrac01 >= 0.87f);
            Out.bRedline = In.bLimiterActive || (Out.RpmFrac01 >= 0.95f);
        }
        else
        {
            const FEvPowerRailView EvPower = EvaluateEvPowerRailView(In.EvPowerKw, In.bStale);
            Out.bEvRegen = EvPower.bRegen;
            if (!EvPower.bValid)
            {
                Out.EvKwText = TEXT("\u2014");
                Out.EvFlowText = TEXT("\u2014");
                Out.EvFlowColor = RaceHud::Secondary;
                Out.EvBarSignedFrac = 0.f;
            }
            else if (EvPower.RoundedKw < 0)
            {
                Out.EvKwText = FString::Printf(TEXT("\u2212%d"), -EvPower.RoundedKw);
                Out.EvFlowText = TEXT("REGEN");
                Out.EvFlowColor = RaceHud::RainBlue;
                Out.EvBarSignedFrac = EvPower.SignedFrac;
            }
            else if (EvPower.RoundedKw > 0)
            {
                Out.EvKwText = FString::Printf(TEXT("+%d"), EvPower.RoundedKw);
                Out.EvFlowText = TEXT("DRIVE");
                Out.EvFlowColor = RaceHud::Positive;
                Out.EvBarSignedFrac = EvPower.SignedFrac;
            }
            else
            {
                Out.EvKwText = TEXT("0");
                Out.EvFlowText = TEXT("COAST");
                Out.EvFlowColor = RaceHud::Secondary;
                Out.EvBarSignedFrac = 0.f;
            }
            Out.EvSocText = FMath::IsFinite(In.EvSocPct)
                ? FString::Printf(TEXT("%d%%"), FMath::Clamp(FMath::RoundToInt32(In.EvSocPct), 0, 100))
                : FString(TEXT("\u2014%"));
            Out.RpmFrac01 = FMath::Abs(Out.EvBarSignedFrac);
        }

        Out.BrakeFrac01 = FMath::Clamp(In.BrakeInput, 0.f, 1.f);
        Out.ThrottleFrac01 = FMath::Clamp(In.ThrottleInput, 0.f, 1.f);
    }

    // Evaluate B/T pedal modulation through shared EvaluatePedalModulationView contract.
    TourHudLayout::FTourPedalModulationInput PedIn = In.PedalModulation;
    if (!In.bUseExplicitPedalModulation)
    {
        PedIn = TourHudLayout::FTourPedalModulationInput{};
        PedIn.RawBrakeInput = double(FMath::Clamp(In.BrakeInput, 0.f, 1.f));
        PedIn.RawThrottleInput = double(FMath::Clamp(In.ThrottleInput, 0.f, 1.f));
        PedIn.MeanAbsScale = 1.0;
        PedIn.TcCutFraction = 0.0;
        PedIn.ShiftBlip = 0.0;
        PedIn.bIsGT3 = In.bIsGT3;
        PedIn.bStale = In.bStale;
    }
    else
    {
        PedIn.bStale = PedIn.bStale || In.bStale;
    }
    Out.PedalView = TourHudLayout::EvaluatePedalModulationView(PedIn);
    if (!In.bStale)
    {
        Out.BrakeFrac01 = Out.PedalView.EffectiveBrakeHeight;
        Out.ThrottleFrac01 = Out.PedalView.EffectiveThrottleHeight;
        if (Out.PedalView.bAbsActive)
        {
            Out.BrakeTagText = TEXT("ABS");
        }
        if (Out.PedalView.bTcActive)
        {
            Out.ThrottleTagText = TEXT("TC");
        }
        else if (Out.PedalView.bShowShiftBlip)
        {
            Out.ThrottleTagText = TEXT("BLIP");
        }
    }

    // 64 px combined 2G friction circle + single |G| magnitude (no separate LAT / LONG / STEER rows).
    Out.GCenterDesignX = BroadcastHud::LowerThirdDesignX + 701.f; // 1265.f
    Out.GCenterDesignY = BroadcastHud::LowerThirdDesignY + 36.f;  // 1000.f
    Out.GInnerRadiusDesign = 13.7f; // 1G
    Out.GOuterRadiusDesign = 27.4f; // 2G
    Out.GDotDesignX = Out.GCenterDesignX;
    Out.GDotDesignY = Out.GCenterDesignY;
    if (!In.bStale && In.bAccelValid && FMath::IsFinite(In.LatG) && FMath::IsFinite(In.LongG))
    {
        double Lx = In.LatG;
        double Ly = In.LongG;
        const double Mag = FMath::Sqrt(Lx * Lx + Ly * Ly);
        if (Mag > 2.0)
        {
            const double ClampScale = 2.0 / Mag;
            Lx *= ClampScale;
            Ly *= ClampScale;
        }
        Out.GDotDesignX = Out.GCenterDesignX + Out.GInnerRadiusDesign * float(Lx);
        Out.GDotDesignY = Out.GCenterDesignY - Out.GInnerRadiusDesign * float(Ly);
        Out.bShowGDot = true;
        Out.GScalarText = FString::Printf(TEXT("%.2f G"), Mag);
    }
    else
    {
        Out.bShowGDot = false;
        Out.GScalarText = TEXT("\u2014 G");
    }

    // 4 minimal text-free dynamic tyre utilization blocks (FL, FR, RL, RR) right of G-circle.
    // Height = real-time dynamic load-grip utilization [0..1] (Owner Track B1 override, NOT 1-Wear);
    // Color = existing HudThermalColor thermal scale (+ neutral on unknown temp, bDamaged outline).
    for (int32 I = 0; I < 4; ++I)
    {
        FBroadcastTyreBlockView& TV = Out.Tyres[I];
        const FBroadcastTyreUsageInput& TI = In.Tyres[I];
        TV.RectDesign = FTourHudRect{
            BroadcastHud::LowerThirdDesignX + BroadcastHud::TyreBlockLocalX[I],
            BroadcastHud::LowerThirdDesignY + BroadcastHud::TyreBlockLocalY[I],
            BroadcastHud::TyreBlockDesignW,
            BroadcastHud::TyreBlockDesignH,
            true
        };
        TV.bUsageValid = !In.bStale && TI.bUsageValid && FMath::IsFinite(TI.Usage01);
        TV.UsageFrac01 = TV.bUsageValid ? FMath::Clamp(float(TI.Usage01), 0.f, 1.f) : 0.f;
        TV.bThermalValid = !In.bStale && TI.bThermalValid && FMath::IsFinite(TI.TempC);
        TV.ThermalColor = TV.bThermalValid
            ? HudThermalColor(TI.TempC, TI.OptLowC, TI.OptHighC)
            : RaceHud::Secondary;
        TV.bDamaged = !In.bStale && TI.bDamaged;
    }

    Out.LapText = TourHudLayout::FormatLapHeader(In.CurrentLap, In.TotalLaps);
    Out.BestLapText = (In.BestLapS > 0.01)
        ? FString::Printf(TEXT("BEST %s"), *FormatMfdClockShort(In.BestLapS))
        : FString(TEXT("BEST \u2014"));

    if (In.bGridHold)
    {
        Out.GapText = TEXT("GRID HOLD");
    }
    else if (SafeRank == 1)
    {
        Out.GapText = TEXT("RACE LEADER");
    }
    else if (In.LapsBehind > 0)
    {
        Out.GapText = FString::Printf(TEXT("+%d LAP%s"), In.LapsBehind, In.LapsBehind > 1 ? TEXT("S") : TEXT(""));
    }
    else
    {
        const double GapS = FMath::Max(0.0, In.GapToLeaderS);
        const double IntS = FMath::Max(0.0, In.IntervalToAheadS);
        if (SafeRank >= 3 && IntS > 0.001)
        {
            Out.GapText = FString::Printf(TEXT("GAP +%.2fs  \u00B7  INT +%.2fs"), GapS, IntS);
        }
        else
        {
            Out.GapText = FString::Printf(TEXT("GAP +%.3fs"), GapS);
        }
    }

    if (In.bTvCameraActive)
    {
        Out.CameraBadgeText = In.bTvAutoBattle
            ? (In.bTvManualHold ? TEXT("TV HOLD") : TEXT("TV AUTO"))
            : TEXT("TV CAM");
    }
    else
    {
        Out.CameraBadgeText = In.CameraTag.IsEmpty() ? FString(TEXT("CHASE")) : In.CameraTag.ToUpper();
    }
    return Out;
}

namespace
{
    bool BuildBroadcastBattlePairView(
        const TArray<TourRace::FCarStanding>& Rows,
        int32 CarIndexA,
        int32 CarIndexB,
        int32 FocusCarIndex,
        bool bRequireAdjacent,
        bool bDirectorSynced,
        FBroadcastBattleView& OutView)
    {
        OutView = FBroadcastBattleView{};
        if (CarIndexA == INDEX_NONE || CarIndexB == INDEX_NONE || CarIndexA == CarIndexB)
        {
            return false;
        }
        int32 IdxA = INDEX_NONE;
        int32 IdxB = INDEX_NONE;
        for (int32 I = 0; I < Rows.Num(); ++I)
        {
            if (Rows[I].CarIndex == CarIndexA) IdxA = I;
            else if (Rows[I].CarIndex == CarIndexB) IdxB = I;
        }
        if (IdxA == INDEX_NONE || IdxB == INDEX_NONE)
        {
            return false;
        }

        // Order strictly by rank ascending (better position = Defender on left, trailing = Attacker on right).
        int32 DefIdx = IdxA;
        int32 AtkIdx = IdxB;
        if (Rows[AtkIdx].Rank < Rows[DefIdx].Rank
            || (Rows[AtkIdx].Rank == Rows[DefIdx].Rank && AtkIdx < DefIdx))
        {
            Swap(DefIdx, AtkIdx);
        }

        const auto& Def = Rows[DefIdx];
        const auto& Atk = Rows[AtkIdx];
        if (Def.LapsBehind != Atk.LapsBehind)
        {
            return false;
        }
        if (bRequireAdjacent && FMath::Abs(Atk.Rank - Def.Rank) != 1)
        {
            return false;
        }
        if (!FMath::IsFinite(Def.GapToLeaderS) || !FMath::IsFinite(Atk.GapToLeaderS))
        {
            return false;
        }
        const double GapS = Atk.GapToLeaderS - Def.GapToLeaderS;
        if (GapS < -1.e-4)
        {
            return false;
        }
        const double SafeGapS = FMath::Max(0.0, GapS);

        OutView.bVisible = true;
        OutView.BattleForPosition = FMath::Max(1, Def.Rank);
        OutView.DefenderCarIndex = Def.CarIndex;
        OutView.AttackerCarIndex = Atk.CarIndex;
        OutView.HeaderText = FString::Printf(TEXT("BATTLE FOR P%d"), OutView.BattleForPosition);
        OutView.DefenderPosText = FString::Printf(TEXT("P%d"), Def.Rank);
        OutView.DefenderNumText = FString::Printf(TEXT("#%d"), ResolveCarRacingNumber(Def.Identity, Def.CarIndex));
        OutView.DefenderCode = TourHudLayout::FormatStandingsDriverCode(Def.Identity);
        OutView.DefenderVehicleTag = TourVehicleRegistry::GetVehicleSpec(Def.VehicleId).HudShortTag;
        OutView.DefenderLiveryColor = ResolveBroadcastLiveryColor(Def.Identity.AccentColor, true);
        OutView.bDefenderIsFocus = (Def.CarIndex == FocusCarIndex);
        OutView.AttackerPosText = FString::Printf(TEXT("P%d"), Atk.Rank);
        OutView.AttackerNumText = FString::Printf(TEXT("#%d"), ResolveCarRacingNumber(Atk.Identity, Atk.CarIndex));
        OutView.AttackerCode = TourHudLayout::FormatStandingsDriverCode(Atk.Identity);
        OutView.AttackerVehicleTag = TourVehicleRegistry::GetVehicleSpec(Atk.VehicleId).HudShortTag;
        OutView.AttackerLiveryColor = ResolveBroadcastLiveryColor(Atk.Identity.AccentColor, true);
        OutView.bAttackerIsFocus = (Atk.CarIndex == FocusCarIndex);
        OutView.GapSeconds = SafeGapS;
        OutView.GapText = FString::Printf(TEXT("+%.3f s"), SafeGapS);
        OutView.GapTrend = EvaluateGapTrend(Atk.GapTrendSecPerSec, Atk.bHasGapTrend);
        OutView.bSideBySide = (Def.RacecraftState == TourRace::ERacecraftState::SideBySide
            || Atk.RacecraftState == TourRace::ERacecraftState::SideBySide
            || SafeGapS <= 0.18);
        OutView.bInvolvesFocus = OutView.bDefenderIsFocus || OutView.bAttackerIsFocus;
        OutView.bDirectorSynced = bDirectorSynced;
        OutView.Opacity = 1.f;
        OutView.RectDesign = FTourHudRect{
            BroadcastHud::BattleBarDesignX,
            BroadcastHud::BattleBarDesignY,
            BroadcastHud::BattleBarDesignW,
            BroadcastHud::BattleBarDesignH,
            true
        };
        return true;
    }
}

FBroadcastBattleView EvaluateBroadcastBattleView(
    const TArray<TourRace::FCarStanding>& Rows,
    int32 FocusCarIndex,
    bool bGridHold,
    bool bAllowGlobalFallback)
{
    FBroadcastBattleView Out;
    if (bGridHold || Rows.Num() < 2)
    {
        return Out;
    }

    int32 FocusRowIdx = INDEX_NONE;
    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        if (Rows[I].CarIndex == FocusCarIndex)
        {
            FocusRowIdx = I;
            break;
        }
    }

    auto PairGapSeconds = [&](int32 DefIdx, int32 AtkIdx, double& OutGapS) -> bool
    {
        if (!Rows.IsValidIndex(DefIdx) || !Rows.IsValidIndex(AtkIdx)) return false;
        const auto& Def = Rows[DefIdx];
        const auto& Atk = Rows[AtkIdx];
        if (Def.LapsBehind != Atk.LapsBehind) return false;
        if (!FMath::IsFinite(Def.GapToLeaderS) || !FMath::IsFinite(Atk.GapToLeaderS)) return false;
        const double GapS = Atk.GapToLeaderS - Def.GapToLeaderS;
        if (GapS < 0.0) return false;
        OutGapS = GapS;
        return true;
    };

    int32 BestDefIdx = INDEX_NONE;
    int32 BestAtkIdx = INDEX_NONE;
    double BestGapS = TNumericLimits<double>::Max();

    // 1. Prioritize tight battle directly involving the focused car (chasing ahead or defending behind).
    if (FocusRowIdx != INDEX_NONE)
    {
        double GapAheadS = 0.0;
        if (FocusRowIdx > 0 && PairGapSeconds(FocusRowIdx - 1, FocusRowIdx, GapAheadS)
            && GapAheadS <= BroadcastHud::FocusBattleGapMaxS)
        {
            BestDefIdx = FocusRowIdx - 1;
            BestAtkIdx = FocusRowIdx;
            BestGapS = GapAheadS;
        }
        double GapBehindS = 0.0;
        if (FocusRowIdx + 1 < Rows.Num() && PairGapSeconds(FocusRowIdx, FocusRowIdx + 1, GapBehindS)
            && GapBehindS <= BroadcastHud::FocusBattleGapMaxS && GapBehindS < BestGapS)
        {
            BestDefIdx = FocusRowIdx;
            BestAtkIdx = FocusRowIdx + 1;
            BestGapS = GapBehindS;
        }
    }

    // 2. Optional fallback in TV Auto-Battle mode: tightest duel anywhere in the pack.
    if (BestDefIdx == INDEX_NONE && bAllowGlobalFallback)
    {
        for (int32 I = 0; I + 1 < Rows.Num(); ++I)
        {
            double GapS = 0.0;
            if (PairGapSeconds(I, I + 1, GapS) && GapS <= BroadcastHud::GlobalBattleGapMaxS && GapS < BestGapS)
            {
                BestDefIdx = I;
                BestAtkIdx = I + 1;
                BestGapS = GapS;
            }
        }
    }

    if (BestDefIdx == INDEX_NONE || BestAtkIdx == INDEX_NONE)
    {
        return Out;
    }

    BuildBroadcastBattlePairView(
        Rows, Rows[BestDefIdx].CarIndex, Rows[BestAtkIdx].CarIndex,
        FocusCarIndex, /*bRequireAdjacent=*/true, /*bDirectorSynced=*/false, Out);
    return Out;
}

FBroadcastBattleView StepBroadcastBattleView(
    FBroadcastBattleHysteresisState& State,
    const TArray<TourRace::FCarStanding>& Rows,
    const FBroadcastBattleSyncInput& In)
{
    const double SafeDt = (FMath::IsFinite(In.Dt) && In.Dt > 0.0) ? FMath::Min(In.Dt, 0.25) : 0.0;
    const float FadeStep = (SafeDt > 0.0) ? float(SafeDt / BroadcastHud::BattleFadeDurationS) : 1.f;
    const bool bCutHappened = State.bHasLastCutId && (In.TvCameraCutId != State.LastTvCameraCutId);
    const bool bFocusChanged = (State.LastFocusCarIndex != INDEX_NONE) && (In.FocusCarIndex != State.LastFocusCarIndex);

    State.LastFocusCarIndex = In.FocusCarIndex;
    State.LastTvCameraCutId = In.TvCameraCutId;
    State.bHasLastCutId = true;

    auto HardClearLatch = [&]()
    {
        State.bLatched = false;
        State.bDirectorOwned = false;
        State.LatchedDefCarIndex = INDEX_NONE;
        State.LatchedAtkCarIndex = INDEX_NONE;
        State.HoldElapsedS = 0.0;
        State.Opacity = 0.f;
        State.LastRenderedView = FBroadcastBattleView{};
    };

    if (In.bGridHold || Rows.Num() < 2)
    {
        HardClearLatch();
        return FBroadcastBattleView{};
    }

    // 1. Direct TV Director 2-car battle synchronization (ordered by rank, atomic swap on cut, clear stale pairs immediately).
    if (In.bTvCameraActive && In.bDirectorTwoCarBattleActive && In.DirectorBattleRivalCarIndex != INDEX_NONE)
    {
        FBroadcastBattleView DirectorView;
        if (BuildBroadcastBattlePairView(
                Rows, In.FocusCarIndex, In.DirectorBattleRivalCarIndex,
                In.FocusCarIndex, /*bRequireAdjacent=*/false, /*bDirectorSynced=*/true, DirectorView))
        {
            const bool bPairChanged = !State.bLatched
                || (State.LatchedDefCarIndex != DirectorView.DefenderCarIndex)
                || (State.LatchedAtkCarIndex != DirectorView.AttackerCarIndex);
            State.bLatched = true;
            State.bDirectorOwned = true;
            State.LatchedDefCarIndex = DirectorView.DefenderCarIndex;
            State.LatchedAtkCarIndex = DirectorView.AttackerCarIndex;
            if (bCutHappened || bFocusChanged)
            {
                // Atomic swap on cut: update both entries together with zero lingering stale opacity.
                State.HoldElapsedS = 0.0;
                State.Opacity = 1.f;
            }
            else
            {
                State.HoldElapsedS = bPairChanged ? 0.0 : (State.HoldElapsedS + SafeDt);
                State.Opacity = FMath::Min(1.f, State.Opacity + FadeStep);
            }
            DirectorView.Opacity = State.Opacity;
            DirectorView.bVisible = (State.Opacity > 0.005f);
            State.LastRenderedView = DirectorView;
            return DirectorView;
        }
        // Stale or invalid director rival (e.g. retired/lapped/missing): clear immediately.
        HardClearLatch();
        return FBroadcastBattleView{};
    }

    // 2. If focus car changed or TV camera cut away from a director-framed battle, clear stale pair immediately.
    if (bFocusChanged || (bCutHappened && State.bDirectorOwned))
    {
        HardClearLatch();
    }
    else if (State.bDirectorOwned)
    {
        // Director released 2-car framing continuously without a cut: hand off cleanly to gap hysteresis.
        State.bDirectorOwned = false;
    }

    // 3. Gap-driven stateful hysteresis (Enter <= 1.25 s, Exit >= 1.55 s, MinHold >= 2.0 s, 0.20 s smooth fade).
    if (State.bLatched)
    {
        State.HoldElapsedS += SafeDt;
        FBroadcastBattleView LiveView;
        const bool bStillValid = BuildBroadcastBattlePairView(
            Rows, State.LatchedDefCarIndex, State.LatchedAtkCarIndex,
            In.FocusCarIndex, /*bRequireAdjacent=*/true, /*bDirectorSynced=*/false, LiveView);
        const bool bPairAllowed = bStillValid && LiveView.bInvolvesFocus;
        if (!bPairAllowed)
        {
            // Pair broke adjacency or became stale: clear immediately.
            HardClearLatch();
        }
        else
        {
            const bool bShouldExit = (State.HoldElapsedS >= BroadcastHud::BattleMinHoldS)
                && (LiveView.GapSeconds >= BroadcastHud::BattleExitGapMinS);
            if (!bShouldExit)
            {
                // Keep latched (including rank swaps on overtakes).
                State.LatchedDefCarIndex = LiveView.DefenderCarIndex;
                State.LatchedAtkCarIndex = LiveView.AttackerCarIndex;
                State.Opacity = FMath::Min(1.f, State.Opacity + FadeStep);
                LiveView.Opacity = State.Opacity;
                LiveView.bVisible = (State.Opacity > 0.005f);
                State.LastRenderedView = LiveView;
                return LiveView;
            }
            // Hysteresis exit met: unlatch and check if a different pair qualifies, else fade out smoothly.
            State.bLatched = false;
            State.LatchedDefCarIndex = INDEX_NONE;
            State.LatchedAtkCarIndex = INDEX_NONE;
            State.HoldElapsedS = 0.0;
        }
    }

    if (!State.bLatched)
    {
        // Only enter gap-driven battles involving the currently focused car (never hijack a solo shot with an off-screen pair).
        FBroadcastBattleView Candidate = EvaluateBroadcastBattleView(Rows, In.FocusCarIndex, false, /*bAllowGlobalFallback=*/false);
        if (Candidate.bVisible)
        {
            State.bLatched = true;
            State.bDirectorOwned = false;
            State.LatchedDefCarIndex = Candidate.DefenderCarIndex;
            State.LatchedAtkCarIndex = Candidate.AttackerCarIndex;
            State.HoldElapsedS = 0.0;
            State.Opacity = FMath::Min(1.f, State.Opacity + FadeStep);
            Candidate.Opacity = State.Opacity;
            Candidate.bVisible = (State.Opacity > 0.005f);
            State.LastRenderedView = Candidate;
            return Candidate;
        }

        // Smooth 0.20 s fade-out using the last valid pair snapshot.
        if (State.Opacity > 0.005f && State.LastRenderedView.bVisible)
        {
            State.Opacity = FMath::Max(0.f, State.Opacity - FadeStep);
            if (State.Opacity > 0.005f)
            {
                FBroadcastBattleView FadeView = State.LastRenderedView;
                FBroadcastBattleView Refreshed;
                if (BuildBroadcastBattlePairView(
                        Rows, FadeView.DefenderCarIndex, FadeView.AttackerCarIndex,
                        In.FocusCarIndex, /*bRequireAdjacent=*/false, /*bDirectorSynced=*/false, Refreshed))
                {
                    FadeView = Refreshed;
                }
                FadeView.Opacity = State.Opacity;
                FadeView.bVisible = true;
                State.LastRenderedView = FadeView;
                return FadeView;
            }
            State.Opacity = 0.f;
            State.LastRenderedView = FBroadcastBattleView{};
        }
    }

    return FBroadcastBattleView{};
}
}

void FTourTelemetry::ConfigureSectorFractions(double Sector1Fraction, double Sector2Fraction)
{
    const int32 S1 = FMath::Clamp(FMath::RoundToInt(Sector1Fraction * double(Bins)), 1, Bins - 2);
    const int32 S2 = FMath::Clamp(FMath::RoundToInt(Sector2Fraction * double(Bins)), S1 + 1, Bins - 1);
    ActiveSplitOne = S1;
    ActiveSplitTwo = S2;
    FMemory::Memzero(Reference, sizeof(Reference));
    FMemory::Memzero(Current, sizeof(Current));
    Completed = 0;
    Recorded = 0;
    PreviousBin = 0.;
    PreviousTime = 0.;
    Sector = 1;
    Delta.Reset();
    TourUI::ResetContinuousDeltaSnapshot(*this);
}

void FTourTelemetry::UpdateSplit(const TourDrive::FLap& Lap, double Length, bool bLightweightSectorOnly)
{
    auto Sample=[&](double Bin, double Elapsed)
    {
        while (Recorded+1<=Bin && Recorded<Bins)
        {
            ++Recorded;
            Current[Recorded]=FMath::Lerp(PreviousTime,Elapsed,(Recorded-PreviousBin)/(Bin-PreviousBin));
        }
        PreviousBin=Bin;
        PreviousTime=Elapsed;
    };
    const int32 PrevSector = Sector;
    Delta.Reset();
    bool bLapJustCompleted = false;
    double CompletedSectors[3] = {0.0, 0.0, 0.0};
    if (Completed!=Lap.Count)
    {
        bLapJustCompleted = true;
        if (Lap.Last > 0.0)
        {
            Sample(Bins, Lap.Last);
            Current[Bins] = Lap.Last;
            CompletedSectors[0] = Current[ActiveSplitOne];
            CompletedSectors[1] = FMath::Max(0.0, Current[ActiveSplitTwo] - Current[ActiveSplitOne]);
            CompletedSectors[2] = FMath::Max(0.0, Current[Bins] - Current[ActiveSplitTwo]);
            if (Lap.Last == Lap.Best)
            {
                FMemory::Memcpy(Reference, Current, sizeof(Current));
            }
        }
        Completed=Lap.Count;
        Recorded=0;
        PreviousTime=PreviousBin=0.;
    }
    if (!Lap.bValid || Lap.Elapsed<PreviousTime)
    {
        Recorded=0;
        PreviousTime=PreviousBin=0.;
        if (!Lap.bValid)
        {
            FScopeLock Lock(&TourUI::GContinuousDeltaMutex);
            if (TourUI::FContinuousDeltaSnapshot* Snap = TourUI::GContinuousDeltaMap.Find(this))
            {
                Snap->bDeltaValid = false;
            }
            return;
        }
    }
    const double Bin=FMath::Clamp(Lap.Progress/Length*Bins,0.,double(Bins));
    Sample(Bin,Lap.Elapsed);
    const int32 Index=FMath::Min(int32(Bin),Bins-1);
    Sector=Index<ActiveSplitOne ? 1 : Index<ActiveSplitTwo ? 2 : 3;
    const int32 Start=Sector==1 ? 0 : Sector==2 ? ActiveSplitOne : ActiveSplitTwo;
    const bool bCrossedBoundary = bLapJustCompleted || (Sector > PrevSector);
    if (Reference[Bins]>0.)
    {
        if (!bLightweightSectorOnly)
        {
            const double Target=FMath::Lerp(Reference[Index],Reference[Index+1],Bin-Index);
            Delta=(Lap.Elapsed-Current[Start])-(Target-Reference[Start]);

            // Continuous full-lap delta & predicted lap time (HUD & UI 2.0 Wave 1, zero TourDisplay.h churn).
            FScopeLock Lock(&TourUI::GContinuousDeltaMutex);
            if (TourUI::GContinuousDeltaMap.Num() >= TourUI::MaxContinuousDeltaEntries && !TourUI::GContinuousDeltaMap.Contains(this))
            {
                TourUI::GContinuousDeltaMap.Reset();
            }
            TourUI::FContinuousDeltaSnapshot& Snap = TourUI::GContinuousDeltaMap.FindOrAdd(this);
            Snap.bHasReference = true;
            Snap.bDeltaValid = true;
            Snap.ReferenceLapS = Reference[Bins];
            Snap.FullLapDeltaS = Lap.Elapsed - Target;
            Snap.PredictedLapS = FMath::Max(0.0, Reference[Bins] + Snap.FullLapDeltaS);
            Snap.LastLapS = Lap.Last;
            Snap.RefSectorS[0] = Reference[ActiveSplitOne];
            Snap.RefSectorS[1] = FMath::Max(0.0, Reference[ActiveSplitTwo] - Reference[ActiveSplitOne]);
            Snap.RefSectorS[2] = FMath::Max(0.0, Reference[Bins] - Reference[ActiveSplitTwo]);
            if (bLapJustCompleted)
            {
                for (int32 S = 0; S < 3; ++S)
                {
                    Snap.CurrentSectorS[S] = 0.0;
                    if (CompletedSectors[S] > 0.01 && (Snap.BestSectorS[S] <= 0.01 || CompletedSectors[S] < Snap.BestSectorS[S]))
                    {
                        Snap.BestSectorS[S] = CompletedSectors[S];
                    }
                }
                if (CompletedSectors[2] > 0.01 && Snap.RefSectorS[2] > 0.01)
                {
                    Snap.LastCompletedSector = 3;
                    Snap.LastSectorDeltaS = CompletedSectors[2] - Snap.RefSectorS[2];
                    Snap.bHasLastSectorDelta = true;
                }
            }
            else if (Sector > PrevSector)
            {
                if (PrevSector == 1 && Current[ActiveSplitOne] > 0.01)
                {
                    Snap.CurrentSectorS[0] = Current[ActiveSplitOne];
                    if (Snap.BestSectorS[0] <= 0.01 || Snap.CurrentSectorS[0] < Snap.BestSectorS[0])
                    {
                        Snap.BestSectorS[0] = Snap.CurrentSectorS[0];
                    }
                    Snap.LastCompletedSector = 1;
                    Snap.LastSectorDeltaS = Snap.CurrentSectorS[0] - Snap.RefSectorS[0];
                    Snap.bHasLastSectorDelta = true;
                }
                else if (PrevSector == 2 && Current[ActiveSplitTwo] > Current[ActiveSplitOne])
                {
                    Snap.CurrentSectorS[1] = Current[ActiveSplitTwo] - Current[ActiveSplitOne];
                    if (Snap.BestSectorS[1] <= 0.01 || Snap.CurrentSectorS[1] < Snap.BestSectorS[1])
                    {
                        Snap.BestSectorS[1] = Snap.CurrentSectorS[1];
                    }
                    Snap.LastCompletedSector = 2;
                    Snap.LastSectorDeltaS = Snap.CurrentSectorS[1] - Snap.RefSectorS[1];
                    Snap.bHasLastSectorDelta = true;
                }
            }
        }
        else if (bCrossedBoundary)
        {
            // HUD 2.3A: Lightweight unfocused-car path only acquires GContinuousDeltaMutex on sector/lap crossings
            // while keeping ReferenceLapS, RefSectorS, CurrentSectorS, and BestSectorS warm for Spectate switches
            // and multi-car SessionBestSectorS tracking (0 heap allocs, 0 per-tick mutex lock).
            FScopeLock Lock(&TourUI::GContinuousDeltaMutex);
            if (TourUI::GContinuousDeltaMap.Num() >= TourUI::MaxContinuousDeltaEntries && !TourUI::GContinuousDeltaMap.Contains(this))
            {
                TourUI::GContinuousDeltaMap.Reset();
            }
            TourUI::FContinuousDeltaSnapshot& Snap = TourUI::GContinuousDeltaMap.FindOrAdd(this);
            Snap.bHasReference = true;
            Snap.ReferenceLapS = Reference[Bins];
            Snap.LastLapS = Lap.Last;
            Snap.RefSectorS[0] = Reference[ActiveSplitOne];
            Snap.RefSectorS[1] = FMath::Max(0.0, Reference[ActiveSplitTwo] - Reference[ActiveSplitOne]);
            Snap.RefSectorS[2] = FMath::Max(0.0, Reference[Bins] - Reference[ActiveSplitTwo]);
            if (bLapJustCompleted)
            {
                for (int32 S = 0; S < 3; ++S)
                {
                    Snap.CurrentSectorS[S] = 0.0;
                    if (CompletedSectors[S] > 0.01 && (Snap.BestSectorS[S] <= 0.01 || CompletedSectors[S] < Snap.BestSectorS[S]))
                    {
                        Snap.BestSectorS[S] = CompletedSectors[S];
                    }
                }
                if (CompletedSectors[2] > 0.01 && Snap.RefSectorS[2] > 0.01)
                {
                    Snap.LastCompletedSector = 3;
                    Snap.LastSectorDeltaS = CompletedSectors[2] - Snap.RefSectorS[2];
                    Snap.bHasLastSectorDelta = true;
                }
            }
            else if (PrevSector == 1 && Current[ActiveSplitOne] > 0.01)
            {
                Snap.CurrentSectorS[0] = Current[ActiveSplitOne];
                if (Snap.BestSectorS[0] <= 0.01 || Snap.CurrentSectorS[0] < Snap.BestSectorS[0])
                {
                    Snap.BestSectorS[0] = Snap.CurrentSectorS[0];
                }
                Snap.LastCompletedSector = 1;
                Snap.LastSectorDeltaS = Snap.CurrentSectorS[0] - Snap.RefSectorS[0];
                Snap.bHasLastSectorDelta = true;
            }
            else if (PrevSector == 2 && Current[ActiveSplitTwo] > Current[ActiveSplitOne])
            {
                Snap.CurrentSectorS[1] = Current[ActiveSplitTwo] - Current[ActiveSplitOne];
                if (Snap.BestSectorS[1] <= 0.01 || Snap.CurrentSectorS[1] < Snap.BestSectorS[1])
                {
                    Snap.BestSectorS[1] = Snap.CurrentSectorS[1];
                }
                Snap.LastCompletedSector = 2;
                Snap.LastSectorDeltaS = Snap.CurrentSectorS[1] - Snap.RefSectorS[1];
                Snap.bHasLastSectorDelta = true;
            }
        }
    }
    else if (bCrossedBoundary)
    {
        FScopeLock Lock(&TourUI::GContinuousDeltaMutex);
        if (TourUI::GContinuousDeltaMap.Num() >= TourUI::MaxContinuousDeltaEntries && !TourUI::GContinuousDeltaMap.Contains(this))
        {
            TourUI::GContinuousDeltaMap.Reset();
        }
        TourUI::FContinuousDeltaSnapshot& Snap = TourUI::GContinuousDeltaMap.FindOrAdd(this);
        if (bLapJustCompleted)
        {
            Snap.LastLapS = Lap.Last;
            for (int32 S = 0; S < 3; ++S)
            {
                Snap.CurrentSectorS[S] = 0.0;
                if (CompletedSectors[S] > 0.01 && (Snap.BestSectorS[S] <= 0.01 || CompletedSectors[S] < Snap.BestSectorS[S]))
                {
                    Snap.BestSectorS[S] = CompletedSectors[S];
                }
            }
        }
        else if (PrevSector == 1 && Current[ActiveSplitOne] > 0.01)
        {
            Snap.CurrentSectorS[0] = Current[ActiveSplitOne];
            if (Snap.BestSectorS[0] <= 0.01 || Snap.CurrentSectorS[0] < Snap.BestSectorS[0])
            {
                Snap.BestSectorS[0] = Snap.CurrentSectorS[0];
            }
            Snap.LastCompletedSector = 1;
        }
        else if (PrevSector == 2 && Current[ActiveSplitTwo] > Current[ActiveSplitOne])
        {
            Snap.CurrentSectorS[1] = Current[ActiveSplitTwo] - Current[ActiveSplitOne];
            if (Snap.BestSectorS[1] <= 0.01 || Snap.CurrentSectorS[1] < Snap.BestSectorS[1])
            {
                Snap.BestSectorS[1] = Snap.CurrentSectorS[1];
            }
            Snap.LastCompletedSector = 2;
        }
    }
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourInstrumentChecks,"UnrealTour.Display.Telemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourInstrumentChecks::RunTest(const FString&)
{
    FTourTelemetry Data;
    Data.UpdateGear(-10.,0.f);
    TestEqual(TEXT("Reverse"),Data.Gear,-1);
    Data.UpdateGear(0.,0.f);
    TestEqual(TEXT("Neutral"),Data.Gear,0);
    Data.UpdateGear(240.,1.f);
    TestEqual(TEXT("Sixth gear"),Data.Gear,6);
    Data.UpdateGear(225.,0.f);
    TestEqual(TEXT("Hysteresis holds gear"),Data.Gear,6);
    Data.UpdateGear(274.99,1.f);
    TestEqual(TEXT("Below final upshift"),Data.Gear,6);
    Data.UpdateGear(275.,1.f);
    TestEqual(TEXT("Seventh begins at 275"),Data.Gear,7);
    Data.UpdateGear(350.,1.f);
    TestTrue(TEXT("Tach still below limiter at 350"),Data.Gear==7 && FMath::IsNearlyEqual(Data.Rpm,7863.,1.));
    Data.UpdateGear(245.,0.f);
    TestEqual(TEXT("Holds seventh at 245"),Data.Gear,7);
    Data.UpdateGear(244.99,0.f);
    TestEqual(TEXT("Returns to sixth below 245"),Data.Gear,6);
    TourDrive::FLap Lap;
    for (int I=1; I<=600; ++I)
    {
        Lap.Advance(.1,(I%600)*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
        if (I==599) TestFalse(TEXT("No reference until finish"),Data.Delta.IsSet());
    }
    for (int I=1; I<=250; ++I)
    {
        Lap.Advance(.095,I*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
    }
    TestEqual(TEXT("Second sector"),Data.Sector,2);
    TestTrue(TEXT("Delta resets at sector boundaries"),FMath::IsNearlyEqual(Data.Delta.Get(0.),-.36,.001));
    Lap.Advance(.1,125500.,300000.,false);
    Data.UpdateSplit(Lap,300000.);
    TestFalse(TEXT("Invalid lap suppresses split"),Data.Delta.IsSet());

    // Unified HUD PerfOverlay placement, zero-overlap, mode cycling, and menu-hidden checks.
    using TourSettings::EPerfOverlayMode;
    using namespace TourHudLayout;
    TestEqual(TEXT("F3 cycle Compact -> Detailed"), NextPerfOverlayMode(EPerfOverlayMode::Compact), EPerfOverlayMode::Detailed);
    TestEqual(TEXT("F3 cycle Detailed -> Off"), NextPerfOverlayMode(EPerfOverlayMode::Detailed), EPerfOverlayMode::Off);
    TestEqual(TEXT("F3 cycle Off -> Compact"), NextPerfOverlayMode(EPerfOverlayMode::Off), EPerfOverlayMode::Compact);

    const FTourPerfOverlayRect CompactInRace = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Compact, true, true, false, false, false, 8, false);
    const FTourPerfOverlayRect DetailedInRace = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, true, false, false, false, 8, false);
    const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
    TestTrue(TEXT("Compact PerfOverlay visible in-race with unified spec size"),
        CompactInRace.bVisible && FMath::IsNearlyEqual(CompactInRace.W, CompactW) && FMath::IsNearlyEqual(CompactInRace.H, CompactH));
    TestTrue(TEXT("Detailed PerfOverlay visible in-race with unified spec size"),
        DetailedInRace.bVisible && FMath::IsNearlyEqual(DetailedInRace.W, DetailedW) && FMath::IsNearlyEqual(DetailedInRace.H, DetailedH));
    TestTrue(TEXT("PerfOverlay anchored cleanly below 8-car Standings on left rail"),
        FMath::IsNearlyEqual(DetailedInRace.X, LeftRailX) &&
        FMath::IsNearlyEqual(DetailedInRace.Y, Order8.Y + Order8.H + LeftRailGap));
    TestFalse(TEXT("PerfOverlay hidden in Main Menu"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Compact, true, false, true, false, false).bVisible);
    TestFalse(TEXT("PerfOverlay hidden when Settings open"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Detailed, true, false, false, true, false).bVisible);
    TestFalse(TEXT("PerfOverlay hidden in Inspect mode"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Compact, true, false, false, false, true).bVisible);
    TestFalse(TEXT("PerfOverlay hidden when Off"),
        ComputePerfOverlayRect(SafeFrameW, SafeFrameH, EPerfOverlayMode::Off, true, false, false, false, false).bVisible);
    const FTourPerfOverlayRect HiddenHudRect = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Compact, false, false, false, false, false);
    TestTrue(TEXT("PerfOverlay snaps to top-left when HUD hidden"),
        HiddenHudRect.bVisible && FMath::IsNearlyEqual(HiddenHudRect.X, LeftRailX) && FMath::IsNearlyEqual(HiddenHudRect.Y, LeftRailTopY));
    return true;
}
#endif
