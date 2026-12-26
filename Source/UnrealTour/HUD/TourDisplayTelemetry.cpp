#include "../TourDisplay.h"
#include "../TourManual.h"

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
    ShiftFlashTimerS = 0.;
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
        return bResponding ? ETourBrakeCuePhase::BrakeResponding : ETourBrakeCuePhase::BrakeUrgent;
    }
    if (Cue.MarginM > 0. && FMath::IsFinite(SpeedKph) && SpeedKph > Cue.TargetKph + 2.16)
    {
        return ETourBrakeCuePhase::Prepare;
    }
    return ETourBrakeCuePhase::Advisory;
}

FString FormatSignedMarginM(double MarginM)
{
    if (!FMath::IsFinite(MarginM)) return TEXT("-- m");
    const int32 Rounded = FMath::RoundToInt(MarginM);
    if (Rounded > 0) return FString::Printf(TEXT("+%d m"), Rounded);
    return FString::Printf(TEXT("%d m"), Rounded);
}

FString FormatPressureBar(double PressureKPa)
{
    if (!FMath::IsFinite(PressureKPa) || PressureKPa <= 0.) return TEXT("--");
    const int32 RoundedKPa = FMath::RoundToInt(PressureKPa);
    if (RoundedKPa <= 0) return TEXT("--");
    return FString::Printf(TEXT("%.2f"), double(RoundedKPa) / 100.0);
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

    // Item 103 Phase 2B: PerfOverlay placement, zero-overlap, mode cycling, and menu-hidden checks.
    using TourSettings::EPerfOverlayMode;
    using namespace TourHudLayout;
    TestEqual(TEXT("F3 cycle Compact -> Detailed"), NextPerfOverlayMode(EPerfOverlayMode::Compact), EPerfOverlayMode::Detailed);
    TestEqual(TEXT("F3 cycle Detailed -> Off"), NextPerfOverlayMode(EPerfOverlayMode::Detailed), EPerfOverlayMode::Off);
    TestEqual(TEXT("F3 cycle Off -> Compact"), NextPerfOverlayMode(EPerfOverlayMode::Off), EPerfOverlayMode::Compact);

    const FTourPerfOverlayRect CompactInRace = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Compact, true, true, false, false, false);
    const FTourPerfOverlayRect DetailedInRace = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, true, false, false, false);
    TestTrue(TEXT("Compact PerfOverlay visible in-race with RFC size"),
        CompactInRace.bVisible && FMath::IsNearlyEqual(CompactInRace.W, CompactW) && FMath::IsNearlyEqual(CompactInRace.H, CompactH));
    TestTrue(TEXT("Detailed PerfOverlay visible in-race with RFC size"),
        DetailedInRace.bVisible && FMath::IsNearlyEqual(DetailedInRace.W, DetailedW) && FMath::IsNearlyEqual(DetailedInRace.H, DetailedH));
    TestTrue(TEXT("PerfOverlay anchored cleanly right of Race Tower and left of Alert Banner"),
        DetailedInRace.X >= TowerX + TowerW + PerfGapX &&
        DetailedInRace.X + DetailedInRace.W < AlertBannerX);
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
        HiddenHudRect.bVisible && FMath::IsNearlyEqual(HiddenHudRect.X, TowerX) && FMath::IsNearlyEqual(HiddenHudRect.Y, TowerY));
    return true;
}
#endif
