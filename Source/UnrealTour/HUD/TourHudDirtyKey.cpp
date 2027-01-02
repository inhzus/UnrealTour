#include "TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../Menu/TourInputGlyphs.h"

namespace TourUI
{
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
    Mix(uint64(HudProfile));
    Mix(StandingsOrderSignature);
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
        && HudProfile == O.HudProfile
        && FlagsMask == O.FlagsMask
        && VisibilityFlagsMask == O.VisibilityFlagsMask
        && StandingsOrderSignature == O.StandingsOrderSignature
        && StandingsSignature == O.StandingsSignature
        && MfdContentSignature == O.MfdContentSignature
        && PerfDetailedSignature == O.PerfDetailedSignature;
}

void ComputeStandingsDirtySignatures(
    const TArray<TourRace::FCarStanding>& Rows,
    EStandingsGapMode GapMode,
    bool bGridHold,
    uint64& OutOrderSignature,
    uint64& OutTimingSignature,
    uint8* OutFastestLapCarIndex)
{
    auto FnvMix = [](uint64& Hash, uint64 Val)
    {
        Hash ^= Val;
        Hash *= 1099511628211ULL;
    };

    uint64 OrderSig = 14695981039346656037ULL;
    uint64 TimingSig = 14695981039346656037ULL;
    uint8 FastestLapIdx = 0xFFu;
    const bool bIntMode = (GapMode == EStandingsGapMode::IntervalToAhead);

    for (int32 I = 0; I < Rows.Num(); ++I)
    {
        const auto& R = Rows[I];
        if (R.bHasFastestLap)
        {
            FastestLapIdx = uint8(FMath::Clamp(R.CarIndex, 0, 254));
        }

        const int32 PenDeci = FMath::IsFinite(R.TotalPenaltyS) ? FMath::RoundToInt(FMath::Max(0.0, R.TotalPenaltyS) * 10.0) : 0;
        const uint8 LapsDownByte = uint8(FMath::Clamp(R.LapsBehind, 0, 63));
        const int32 DeltaLaps = (I > 0 && R.Rank != 1) ? FMath::Clamp(R.LapsBehind - Rows[I - 1].LapsBehind, 0, 63) : 0;

        const uint64 OrderPacked = (uint64(uint8(R.CarIndex)) << 0)
            | (uint64(uint8(R.Rank)) << 8)
            | (uint64(uint16(PenDeci)) << 16)
            | (uint64(R.bRecovering ? 1u : 0u) << 32)
            | (uint64(R.bHasFastestLap ? 1u : 0u) << 33)
            | (uint64(LapsDownByte) << 34)
            | (uint64(uint8(DeltaLaps)) << 40);
        FnvMix(OrderSig, OrderPacked);

        // 1:1 millisecond (0.001 s) timing quantization matching FormatStandingsRowGapOrInt (+%.3f).
        // In GAP mode, hash GapToLeaderS milliseconds; in INT mode, hash per-row interval
        // (GapToLeaderS - Prev.GapToLeaderS) milliseconds plus INT trend chevron state.
        int32 TimingMs = 0;
        uint8 TrendBits = 0u;
        if (!bGridHold && I > 0 && R.Rank != 1)
        {
            if (bIntMode)
            {
                if (DeltaLaps <= 0)
                {
                    const auto& Prev = Rows[I - 1];
                    const double RawIntervalS = (FMath::IsFinite(R.GapToLeaderS) && FMath::IsFinite(Prev.GapToLeaderS))
                        ? (R.GapToLeaderS - Prev.GapToLeaderS)
                        : 0.0;
                    const double IntervalS = (FMath::IsFinite(RawIntervalS) && RawIntervalS > 0.0) ? RawIntervalS : 0.0;
                    TimingMs = FMath::RoundToInt(IntervalS * 1000.0);
                }
                TrendBits = uint8(EvaluateGapTrend(R.GapTrendSecPerSec, R.bHasGapTrend));
            }
            else if (R.LapsBehind <= 0)
            {
                const double GapS = (FMath::IsFinite(R.GapToLeaderS) && R.GapToLeaderS > 0.0) ? R.GapToLeaderS : 0.0;
                TimingMs = FMath::RoundToInt(GapS * 1000.0);
            }
        }
        const uint64 TimingPacked = (uint64(uint32(TimingMs)) << 0)
            | (uint64(uint8(R.CarIndex)) << 32)
            | (uint64(TrendBits & 0x3u) << 40)
            | (uint64(uint8(DeltaLaps)) << 42);
        FnvMix(TimingSig, TimingPacked);
    }

    OutOrderSignature = OrderSig;
    OutTimingSignature = TimingSig;
    if (OutFastestLapCarIndex)
    {
        *OutFastestLapCarIndex = FastestLapIdx;
    }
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
    const FHudProfileVisibility HudVis = EvaluateHudProfileVisibility(Car.Settings.HudProfile);
    Key.HudProfile = uint8(Car.Settings.HudProfile);
    const auto& LiveRows = Car.GetStandings();
    const auto& LatchedRows = Car.GetHudRuntimeState().StandingsLatch.GetDisplayedRows(LiveRows);
    Key.StandingsCount = HudVis.bShowStandings ? uint8(FMath::Min(LatchedRows.Num(), 255)) : 0;
    const EStandingsGapMode ActiveGapMode = Car.GetHudRuntimeState().GetStandingsGapMode();
    Key.GapMode = uint8(ActiveGapMode);
    Key.FocusCarIndex = uint8(FMath::Clamp(Car.GetFocusCarIndex(), 0, 255));
    const bool bGridHold = Car.IsStartHoldActive() && Car.GetRaceElapsedSeconds() <= 0.01;

    ComputeStandingsDirtySignatures(
        LatchedRows,
        ActiveGapMode,
        bGridHold,
        Key.StandingsOrderSignature,
        Key.StandingsSignature,
        &Key.FastestLapCarIndex);

    const EMfdPage PinnedPage = HudVis.bShowPinnedMfd
        ? Car.GetHudRuntimeState().GetMfdPinnedPage()
        : EMfdPage::Off;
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
                for (const auto& R : LiveRows)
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
    Key.FlagsMask = (Car.Settings.IsHudEnabled() ? 0x01u : 0u)
        | (bUseBroadcastHud ? 0x02u : 0u)
        | (Car.IsSpectatorSession() ? 0x04u : 0u)
        | (Car.bAutoDrive ? 0x08u : 0u)
        | (WindV.bGust ? 0x10u : 0u)
        | (WindV.bShowingForecast ? 0x20u : 0u);
    Key.VisibilityFlagsMask = (bGridHold ? 0x01u : 0u)
        | (Car.IsInMenu() ? 0x02u : 0u)
        | (Car.IsSettingsOpen() ? 0x04u : 0u)
        | (Car.IsPauseMenuOpen() ? 0x08u : 0u)
        | (Car.IsRaceResultsOpen() ? 0x10u : 0u)
        | (Car.bInspect ? 0x20u : 0u)
        | (TourInput::IsGamepad() ? 0x40u : 0u);
    return Key;
}
}
