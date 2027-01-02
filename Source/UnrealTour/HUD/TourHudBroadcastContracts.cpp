#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"

namespace TourUI
{
namespace TourHudBroadcastDetail
{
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

    FString FormatBroadcastClockShort(double Seconds)
    {
        if (!FMath::IsFinite(Seconds) || Seconds <= 0.01)
        {
            return FString(TEXT("\u2014"));
        }
        const int32 Ms = FMath::Max(0, FMath::RoundToInt(Seconds * 1000.0));
        return FString::Printf(TEXT("%d:%02d.%03d"), Ms / 60000, (Ms / 1000) % 60, Ms % 1000);
    }
}

EStandingsGapMode GetStandingsGapMode(const ATourDriver& Car)
{
    return Car.GetHudRuntimeState().GetStandingsGapMode();
}

void SetStandingsGapMode(ATourDriver& Car, EStandingsGapMode Mode)
{
    Car.GetHudRuntimeState().SetStandingsGapMode(Mode);
}

EStandingsGapMode ToggleStandingsGapMode(ATourDriver& Car)
{
    return Car.GetHudRuntimeState().ToggleStandingsGapMode();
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
        const double RawIntervalS = (FMath::IsFinite(R.GapToLeaderS) && FMath::IsFinite(Prev.GapToLeaderS))
            ? (R.GapToLeaderS - Prev.GapToLeaderS)
            : 0.0;
        const double IntervalS = (FMath::IsFinite(RawIntervalS) && RawIntervalS > 0.0) ? RawIntervalS : 0.0;
        return FString::Printf(TEXT("+%.3f"), IntervalS);
    }
    if (R.LapsBehind > 0)
    {
        return FString::Printf(TEXT("+%dL"), R.LapsBehind);
    }
    const double GapS = (FMath::IsFinite(R.GapToLeaderS) && R.GapToLeaderS > 0.0) ? R.GapToLeaderS : 0.0;
    return FString::Printf(TEXT("+%.3f"), GapS);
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
        ? TourHudBroadcastDetail::FormatShortClockHud(In.BestLapS)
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
    const FString S1 = TourHudBroadcastDetail::FormatSectorTimeShort(BestSectorsS[0]);
    const FString S2 = TourHudBroadcastDetail::FormatSectorTimeShort(BestSectorsS[1]);
    const FString S3 = TourHudBroadcastDetail::FormatSectorTimeShort(BestSectorsS[2]);
    const TCHAR* Prefix = TourLoc::Pick(TEXT("BEST SECTORS"), TEXT("\u6700\u4F73\u8D5B\u6BB5"));
    return FString::Printf(TEXT("%s   S1 %s   S2 %s   S3 %s"), Prefix, *S1, *S2, *S3);
}

bool IsSpectateBroadcastHudEnabled(const ATourDriver& Car)
{
    return Car.GetHudRuntimeState().IsSpectateBroadcastHudEnabled();
}

void SetSpectateBroadcastHudEnabled(ATourDriver& Car, bool bEnabled)
{
    Car.GetHudRuntimeState().SetSpectateBroadcastHudEnabled(bEnabled);
}

bool ToggleSpectateBroadcastHud(ATourDriver& Car)
{
    return Car.GetHudRuntimeState().ToggleSpectateBroadcastHud();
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
        case FTourChaseCamera::EView::Far:     return TEXT("FAR");
        case FTourChaseCamera::EView::Hood:    return TEXT("HOOD");
        case FTourChaseCamera::EView::Roof:    return TEXT("ROOF");
        case FTourChaseCamera::EView::Onboard: return TEXT("ONBOARD");
        case FTourChaseCamera::EView::Bumper:  return TEXT("BUMPER");
        case FTourChaseCamera::EView::Close:
        default:                               return TEXT("CLOSE");
    }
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
        ? FString::Printf(TEXT("BEST %s"), *TourHudBroadcastDetail::FormatBroadcastClockShort(In.BestLapS))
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

namespace TourHudBroadcastDetail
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
        OutView.DefenderNumText = FString::Printf(TEXT("#%d"), ResolveHudCarRacingNumber(Def.Identity, Def.CarIndex));
        OutView.DefenderCode = TourHudLayout::FormatStandingsDriverCode(Def.Identity);
        OutView.DefenderVehicleTag = TourVehicleRegistry::GetVehicleSpec(Def.VehicleId).HudShortTag;
        OutView.DefenderLiveryColor = ResolveBroadcastLiveryColor(Def.Identity.AccentColor, true);
        OutView.bDefenderIsFocus = (Def.CarIndex == FocusCarIndex);
        OutView.AttackerPosText = FString::Printf(TEXT("P%d"), Atk.Rank);
        OutView.AttackerNumText = FString::Printf(TEXT("#%d"), ResolveHudCarRacingNumber(Atk.Identity, Atk.CarIndex));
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

    TourHudBroadcastDetail::BuildBroadcastBattlePairView(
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
        if (TourHudBroadcastDetail::BuildBroadcastBattlePairView(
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
        const bool bStillValid = TourHudBroadcastDetail::BuildBroadcastBattlePairView(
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
                if (TourHudBroadcastDetail::BuildBroadcastBattlePairView(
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
