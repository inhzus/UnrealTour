#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../Menu/TourInputGlyphs.h"

namespace TourUI
{
namespace TourHudMfdDetail
{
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

EMfdPage GetMfdPinnedPage(const ATourDriver& Car)
{
    return Car.GetHudRuntimeState().GetMfdPinnedPage();
}

void SetMfdPinnedPage(ATourDriver& Car, EMfdPage Page)
{
    Car.GetHudRuntimeState().SetMfdPinnedPage(Page);
}

EMfdPage CycleMfdPage(ATourDriver& Car, int32 Delta)
{
    return Car.GetHudRuntimeState().CycleMfdPage(Delta);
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
        R.ValueText = TourHudMfdDetail::FormatTcTierShort(Tier);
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
        R.ValueText = TourHudMfdDetail::FormatAbsShortName(AbsIdx);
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
    Out.BestLapText = TourHudMfdDetail::FormatMfdClockShort(BestLapS);
    const double EffLastS = (LastLapS > 0.01) ? LastLapS : DeltaSnap.LastLapS;
    Out.LastLapText = TourHudMfdDetail::FormatMfdClockShort(EffLastS);
    const double EffPredS = (DeltaSnap.bDeltaValid && DeltaSnap.PredictedLapS > 0.01)
        ? DeltaSnap.PredictedLapS
        : ((LapElapsedS > 0.01 && BestLapS <= 0.01) ? LapElapsedS : 0.0);
    Out.PredLapText = TourHudMfdDetail::FormatMfdClockShort(EffPredS);

    for (int32 I = 0; I < 3; ++I)
    {
        Out.SectorTexts[I] = FString::Printf(TEXT("S%d %s"), I + 1, *TourHudMfdDetail::FormatMfdSectorShort(DeltaSnap.BestSectorS[I]));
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
}
