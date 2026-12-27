#include "../TourDisplay.h"
#include "../TourManual.h"
#include "../TourRaceRules.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

void FTourTelemetry::FTire::Update(double Dt, double LoadRatio, double GripUsed, double SlipRadians)
{
    Load+=(FMath::Clamp(LoadRatio,0.,2.)-Load)*(1.-FMath::Exp(-Dt*14.));
    const double Scrub=GripUsed*.72+FMath::Abs(SlipRadians)*4.;
    const double Target=FMath::Clamp(Scrub*LoadRatio,0.,1.);
    Heat+=(Target-Heat)*(1.-FMath::Exp(-Dt*(Target>Heat ? 1.6 : .33)));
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
    GTrailCount = 0;
    GTrailHead = 0;
    GTrailAccumS = 0.;
    for (FVector2D& Pt : GTrail) Pt = FVector2D::ZeroVector;
    GPeakCount = 0;
    GPeakHead = 0;
    GPeakAccumS = 0.;
    for (FVector2D& Pt : GPeakBuf) Pt = FVector2D::ZeroVector;
    PeakGVec = FVector2D::ZeroVector;
    AbsHoldTimerS = 0.;
    TcHoldTimerS = 0.;
    WheelLockHoldTimerS = 0.;
    LapInvalidAlertTimerS = 0.;
    bPrevLapValid = true;
    ShiftFlashTimerS = 0.;
    for (auto& Snap : TireDisplay) Snap.ResetThermalHistory();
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
    constexpr double TauS = 0.045;
    const double Alpha = 1. - FMath::Exp(-Dt / TauS);
    HudLongG += (RawLongG - HudLongG) * Alpha;
    HudLatG += (RawLatG - HudLatG) * Alpha;

    // 30 Hz fixed-capacity trail ring buffer (12 points) and 1.0 s rolling peak window (30 samples).
    constexpr double SamplePeriodS = 1.0 / 30.0;
    GTrailAccumS += Dt;
    while (GTrailAccumS >= SamplePeriodS)
    {
        GTrailAccumS -= SamplePeriodS;
        GTrail[GTrailHead] = FVector2D(HudLatG, HudLongG);
        GTrailHead = (GTrailHead + 1) % GTrailCapacity;
        if (GTrailCount < GTrailCapacity) ++GTrailCount;
    }

    GPeakAccumS += Dt;
    while (GPeakAccumS >= SamplePeriodS)
    {
        GPeakAccumS -= SamplePeriodS;
        GPeakBuf[GPeakHead] = FVector2D(HudLatG, HudLongG);
        GPeakHead = (GPeakHead + 1) % GPeakCapacity;
        if (GPeakCount < GPeakCapacity) ++GPeakCount;
    }

    // Peak over the trailing 1.0 s window including the live frame.
    FVector2D BestVec(HudLatG, HudLongG);
    double BestSq = BestVec.SizeSquared();
    for (int32 I = 0; I < GPeakCount; ++I)
    {
        const double Sq = GPeakBuf[I].SizeSquared();
        if (Sq > BestSq)
        {
            BestSq = Sq;
            BestVec = GPeakBuf[I];
        }
    }
    PeakGVec = BestVec;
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
    PrevDisplayGear=0;
    bHasValidSample=false;
    SampleStaleS=0.;
    HudClockS=0.;
    for (auto& Tire : Tires) Tire=FTire();
    for (auto& Snap : TireDisplay) Snap=FTireDisplaySnapshot();
    ResetHudVisualHistory();
}

namespace TourHudLayout
{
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
    double TotalPenaltyS, bool bQualifyingMode, bool bNextLapInvalid)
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
    const bool bHasSteward = (StewardEvent != nullptr) && StewardEvent->IsActive();

    // Priority 1: Wrong Way (Critical Red)
    if (bWrongWay)
    {
        return {ETourHudAlertKind::WrongWay,
            TourLoc::Pick(TEXT("WRONG WAY"), TEXT("\u9006\u884C")),
            ETourHudAlertTone::Critical, true, false};
    }
    // Priority 2: Brake Fade / Brake Temp (Critical Red)
    if (!bStale && bIsGT3 && FMath::IsFinite(BrakeFadeMin) && BrakeFadeMin < 0.95)
    {
        return {ETourHudAlertKind::BrakeFade,
            TourLoc::Pick(TEXT("BRAKE FADE"), TEXT("\u5239\u8F66\u70ED\u8870")),
            ETourHudAlertTone::Critical, true, false};
    }
    if (!bStale && bBrakeWarning)
    {
        return {ETourHudAlertKind::BrakeTemp,
            TourLoc::Pick(TEXT("BRAKE TEMP"), TEXT("\u5239\u8F66\u8FC7\u70ED")),
            ETourHudAlertTone::Critical, true, false};
    }
    // Priority 3: Track Limit Penalty (CORNER CUT · +5.0s / TRACK LIMIT · +3.0s / +5.0s)
    if (bHasSteward && StewardEvent->IsPenalty())
    {
        const bool bSevere = (StewardEvent->Verdict == TourRaceRules::EStewardVerdict::SevereCutPenalty5s);
        return {ETourHudAlertKind::TrackLimitPenalty,
            TourRaceRules::FormatVerdictHeadline(*StewardEvent),
            bSevere ? ETourHudAlertTone::Critical : ETourHudAlertTone::Caution,
            bSevere, false};
    }
    // Priority 4: Final Lap (FINAL LAP / 最后一圈, Lime #CAFF45)
    if (bFinalLapBannerActive)
    {
        return {ETourHudAlertKind::FinalLap,
            FinalLapLabel(),
            ETourHudAlertTone::Lime, false, false};
    }
    // Priority 5: Track Limit Warning (1/3, 2/3, 3/3 Final Warning with B&W Flag)
    if (bHasSteward && StewardEvent->IsWarning())
    {
        const bool bFinalWarn = (StewardEvent->Verdict == TourRaceRules::EStewardVerdict::Warning3Final);
        return {ETourHudAlertKind::TrackLimitWarning,
            TourRaceRules::FormatVerdictHeadline(*StewardEvent),
            ETourHudAlertTone::Caution, false, bFinalWarn};
    }
    // Priority 6: Wheel Lock / Recovery
    if (!bStale && bWheelLockHeld)
    {
        return {ETourHudAlertKind::WheelLock,
            TourLoc::Pick(TEXT("LOCK"), TEXT("\u8F6E\u80CE\u62B1\u6B7B")),
            ETourHudAlertTone::Caution, false, false};
    }
    if (bRecovering)
    {
        return {ETourHudAlertKind::Recovery,
            TourLoc::Pick(TEXT("RECOVERY"), TEXT("\u6B63\u5728\u590D\u4F4D")),
            ETourHudAlertTone::Caution, false, false};
    }
    // Priority 7: Lap Invalid / Next Lap Invalid (Qualifying only)
    if (bQualifyingMode)
    {
        if (bHasSteward && StewardEvent->IsQualifyingInvalid())
        {
            return {ETourHudAlertKind::LapInvalid,
                TourRaceRules::FormatVerdictHeadline(*StewardEvent),
                ETourHudAlertTone::Caution, false, false};
        }
        if (bLapInvalidAlertActive)
        {
            return {ETourHudAlertKind::LapInvalid,
                TourLoc::Pick(TEXT("LAP INVALID"), TEXT("\u5355\u5708\u65E0\u6548")),
                ETourHudAlertTone::Caution, false, false};
        }
    }
    // Priority 8: Off Track · No Time Gained (neutral Mist/Ice)
    if (bHasSteward && StewardEvent->Verdict == TourRaceRules::EStewardVerdict::OffTrackNoGain)
    {
        return {ETourHudAlertKind::OffTrackNoGain,
            TourRaceRules::FormatVerdictHeadline(*StewardEvent),
            ETourHudAlertTone::Neutral, false, false};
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

FString FormatSignedMarginM(double MarginM)
{
    if (!FMath::IsFinite(MarginM)) return TEXT("-- m");
    const int32 Rounded = FMath::RoundToInt(MarginM);
    if (Rounded > 0) return FString::Printf(TEXT("+%d m"), Rounded);
    if (Rounded < 0) return FString::Printf(TEXT("-%d m"), -Rounded);
    return TEXT("0 m");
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
    if (!FMath::IsFinite(MarginM))
    {
        return TourLoc::Pick(TEXT("BRAKE IN -- m"), TEXT("-- m \u540E\u5239\u8F66"));
    }
    const int32 DistM = FMath::Max(1, FMath::CeilToInt(MarginM));
    return TourLoc::IsChinese()
        ? FString::Printf(TEXT("%d m \u540E\u5239\u8F66"), DistM)
        : FString::Printf(TEXT("BRAKE IN %d m"), DistM);
}

FString FormatV4TargetKph(double TargetKph)
{
    if (!FMath::IsFinite(TargetKph) || TargetKph <= 0.0) return TEXT("\u2014");
    return FString::FromInt(FMath::RoundToInt32(TargetKph));
}

FString FormatV4NextGear(int32 SuggestedGear)
{
    if (SuggestedGear <= 0) return FString();
    return TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u5EFA\u8BAE %d \u6321"), SuggestedGear)
        : FString::Printf(TEXT("NEXT GEAR  %d"), SuggestedGear);
}

FString FormatLapHeader(int32 CurrentLap, int32 TotalLaps)
{
    if (TotalLaps > 0)
    {
        const int32 ClampedLap = FMath::Clamp(CurrentLap, 1, TotalLaps);
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7B2C %d / %d \u5708"), ClampedLap, TotalLaps)
            : FString::Printf(TEXT("LAP %d / %d"), ClampedLap, TotalLaps);
    }
    const int32 SafeLap = FMath::Max(1, CurrentLap);
    return TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u5708\u6570 %02d"), SafeLap)
        : FString::Printf(TEXT("LAP %02d"), SafeLap);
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
        return TourLoc::Pick(
            TEXT("CHECKERED FLAG \u00B7 FINISH"),
            TEXT("\u65B9\u683C\u65D7 \u00B7 \u5B8C\u8D5B"));
    }
    const int32 SafeRank = FMath::Max(1, Rank);
    return TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u65B9\u683C\u65D7 \u00B7 \u7B2C %d \u540D"), SafeRank)
        : FString::Printf(TEXT("CHECKERED FLAG \u00B7 P%d"), SafeRank);
}

const TCHAR* FinalLapLabel()
{
    return TourLoc::Pick(TEXT("FINAL LAP"), TEXT("\u6700\u540E\u4E00\u5708"));
}

const TCHAR* NextLapInvalidLabel()
{
    return TourLoc::Pick(TEXT("NEXT LAP INVALID"), TEXT("\u4E0B\u4E00\u5708\u65E0\u6548"));
}

const TCHAR* BestLapLabel()
{
    return TourLoc::Pick(TEXT("BEST"), TEXT("\u6700\u5FEB"));
}

const TCHAR* RecoverToTrackActionLabel()
{
    return TourLoc::Pick(TEXT("RECOVER TO TRACK"), TEXT("\u653E\u56DE\u8D5B\u9053"));
}

const TCHAR* RecoverToTrackHintLabel()
{
    if (TourInput::IsGamepad())
    {
        return TourLoc::Pick(TEXT("Y   RECOVER TO TRACK"), TEXT("Y   \u653E\u56DE\u8D5B\u9053"));
    }
    return TourLoc::Pick(TEXT("R   RECOVER TO TRACK"), TEXT("R   \u653E\u56DE\u8D5B\u9053"));
}

const TCHAR* BrakeTurnLabel()
{
    return TourLoc::Pick(TEXT("TURN"), TEXT("\u5F2F\u89D2"));
}

const TCHAR* BrakeTargetLabel()
{
    return TourLoc::Pick(TEXT("TARGET"), TEXT("\u76EE\u6807"));
}

const TCHAR* BrakeCueLabel()
{
    return TourLoc::Pick(TEXT("BRAKE"), TEXT("\u5239\u8F66"));
}

const TCHAR* OverRevProtectLabel()
{
    return TourLoc::Pick(TEXT("PROTECT"), TEXT("\u4FDD\u62A4"));
}

const TCHAR* StandingsGapLabel()
{
    return TourLoc::Pick(TEXT("GAP"), TEXT("\u5DEE\u8DDD"));
}

const TCHAR* SpectateModeLabel()
{
    return TourLoc::Pick(TEXT("SPECTATE"), TEXT("\u89C2\u6218\u6A21\u5F0F"));
}

const TCHAR* ExitSpectateLabel()
{
    return TourLoc::Pick(TEXT("EXIT"), TEXT("\u9000\u51FA\u89C2\u6218"));
}

const TCHAR* ExitAutoDriveLabel()
{
    return TourLoc::Pick(TEXT("EXIT AI"), TEXT("\u9000\u51FA\u81EA\u52A8\u9A7E\u9A76"));
}

const TCHAR* StartLightsGoLabel()
{
    return TourLoc::Pick(TEXT("GO"), TEXT("\u8D77\u6B65!"));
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

FString FormatSpectateFocusDriverName(const FString& DisplayName, TourAI::EDriverArchetype Archetype)
{
    if (!TourLoc::IsChinese())
    {
        return DisplayName.TrimStartAndEnd().ToUpper();
    }
    // Preserve authentic racing number prefix ("#83") with localized Simplified Chinese archetype name.
    const FString Trimmed = DisplayName.TrimStartAndEnd();
    if (Trimmed.StartsWith(TEXT("#")))
    {
        int32 SpaceIdx = INDEX_NONE;
        if (Trimmed.FindChar(TEXT(' '), SpaceIdx) && SpaceIdx > 1)
        {
            return FString::Printf(TEXT("%s %s"), *Trimmed.Left(SpaceIdx), TourLoc::AiArchetypeName(Archetype));
        }
    }
    return FString(TourLoc::AiArchetypeName(Archetype));
}

FString FormatSpectateFocusArchetypeTag(TourAI::EDriverArchetype Archetype, bool bCustomDriverDNA)
{
    return bCustomDriverDNA
        ? FString(TourLoc::AiCustomTag())
        : FString(TourLoc::AiArchetypeShortTag(Archetype));
}

FString FormatSpectateFocusLine(const FString& DisplayName, TourAI::EDriverArchetype Archetype, bool bCustomDriverDNA)
{
    const FString DriverStr = FormatSpectateFocusDriverName(DisplayName, Archetype);
    const FString TagStr = FormatSpectateFocusArchetypeTag(Archetype, bCustomDriverDNA);
    return FString::Printf(TEXT("%s  \u00B7  %s"), *DriverStr, *TagStr);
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
}

void FTourTelemetry::UpdateSplit(const TourDrive::FLap& Lap, double Length)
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
    Delta.Reset();
    if (Completed!=Lap.Count)
    {
        if (Lap.Last==Lap.Best)
        {
            Sample(Bins,Lap.Last);
            Current[Bins]=Lap.Last;
            FMemory::Memcpy(Reference,Current,sizeof(Current));
        }
        Completed=Lap.Count;
        Recorded=0;
        PreviousTime=PreviousBin=0.;
    }
    if (!Lap.bValid || Lap.Elapsed<PreviousTime)
    {
        Recorded=0;
        PreviousTime=PreviousBin=0.;
        if (!Lap.bValid) return;
    }
    const double Bin=FMath::Clamp(Lap.Progress/Length*Bins,0.,double(Bins));
    Sample(Bin,Lap.Elapsed);
    const int32 Index=FMath::Min(int32(Bin),Bins-1);
    Sector=Index<ActiveSplitOne ? 1 : Index<ActiveSplitTwo ? 2 : 3;
    const int32 Start=Sector==1 ? 0 : Sector==2 ? ActiveSplitOne : ActiveSplitTwo;
    if (Reference[Bins]>0.)
    {
        const double Target=FMath::Lerp(Reference[Index],Reference[Index+1],Bin-Index);
        Delta=(Lap.Elapsed-Current[Start])-(Target-Reference[Start]);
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
