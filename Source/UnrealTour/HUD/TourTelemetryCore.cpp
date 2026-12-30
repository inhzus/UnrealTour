#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourManual.h"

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
            ContinuousDelta.bDeltaValid = false;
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

            // Continuous full-lap delta & predicted lap time owned directly by FTourTelemetry (HUD 2.3B).
            FTourContinuousDeltaSnapshot& Snap = ContinuousDelta;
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
            // HUD 2.3A/2.3B: Lightweight unfocused-car path updates ReferenceLapS, RefSectorS,
            // CurrentSectorS, and BestSectorS on sector/lap crossings directly inside FTourTelemetry
            // (0 heap allocs, 0 global map, 0 mutex lock).
            FTourContinuousDeltaSnapshot& Snap = ContinuousDelta;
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
        FTourContinuousDeltaSnapshot& Snap = ContinuousDelta;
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

namespace TourUI
{
FContinuousDeltaSnapshot GetContinuousDeltaSnapshot(const FTourTelemetry& Telemetry)
{
    return Telemetry.ContinuousDelta;
}

void ResetContinuousDeltaSnapshot(FTourTelemetry& Telemetry)
{
    Telemetry.ContinuousDelta = FTourContinuousDeltaSnapshot();
}
}
