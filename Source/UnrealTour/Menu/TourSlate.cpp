#include "../HUD/TourDisplayInternal.h"
#include "../HUD/TourSlateInvalidation.h"
#include "../HUD/TourSlatePauseMenu.h"
#include "../HUD/TourSlateRaceResults.h"
#include "../HUD/TourSlateAIGrid.h"
#include "TourLocalization.h"
#include "TourMenuSafeFrame.h"
#include "TourMenuStage.h"
#include "Engine/Canvas.h"
#include "Engine/GameViewportClient.h"
#include "HAL/PlatformTime.h"
#include "Misc/App.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SOverlay.h"
#include "Animation/CurveSequence.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"
#endif

namespace TourSlateInternal
{
#if WITH_DEV_AUTOMATION_TESTS
    struct FTourHudCadenceProbe
    {
        bool bParsed = false;
        bool bLogEnabled = false;
        bool bShotsEnabled = false;
        bool bGapModeForced = false;
        bool bFinished = false;
        bool bWindowStarted = false;
        FString CsvPath;
        FString ShotDir;
        FString ShotPrefix = TEXT("hud");
        TourUI::EStandingsGapMode ForcedGapMode = TourUI::EStandingsGapMode::GapToLeader;
        double StartRaceSec = 4.0;
        double DurationSec = 15.0;
        double WindowStartWallS = 0.0;
        double ShotBaseWallS = 0.0;
        double ShotStepSec = 0.25;
        int32 ShotCount = 0;
        int32 ShotsTaken = 0;
        double LastShotWallS = -1.0;

        struct FSampleRow
        {
            uint64 Frame = 0;
            double WallRelS = 0.0;
            double RaceElapsedS = 0.0;
            int32 PerfOverlayMode = 0;
            int32 GapMode = 0;
            int32 StandingsCount = 0;
            int32 bSlowInvalidated = 0;
            int32 bDiscreteDirty = 0;
            int32 bContinuousDirty = 0;
            int32 bSafetyRefresh = 0;
            int32 SlowPaintCount = 0;
            double SlowPaintUs = 0.0;
            double FastPaintUs = 0.0;
            double P2GapRawS = 0.0;
            double P3GapRawS = 0.0;
            double P3IntRawS = 0.0;
            uint64 LiveDispSig = 0;
            uint64 PaintedDispSig = 0;
            FString P2Disp;
            FString P3Disp;
        };

        TArray<FSampleRow> Rows;
        int32 TotalSlowPaints = 0;
        int32 PendingRowIndex = INDEX_NONE;
        double LastSlowPaintUs = 0.0;
        uint64 LastPaintedDispSig = 0;
        double LastFastPaintUs = 0.0;

        static uint64 HashFormattedStandings(
            const TArray<TourRace::FCarStanding>& Standings,
            TourUI::EStandingsGapMode Mode,
            bool bGridHold)
        {
            uint64 H = 14695981039346656037ULL;
            for (int32 I = 0; I < Standings.Num(); ++I)
            {
                const FString S = TourUI::FormatStandingsRowGapOrInt(Standings, I, Mode, bGridHold);
                for (TCHAR Ch : S)
                {
                    H ^= uint64(Ch);
                    H *= 1099511628211ULL;
                }
                H ^= uint64(Standings[I].CarIndex) | (uint64(Standings[I].Rank) << 8);
                H *= 1099511628211ULL;
            }
            return H;
        }

        void EnsureParsed()
        {
            if (bParsed) return;
            bParsed = true;
            if (GIsEditor) return;
            const TCHAR* Cmd = FCommandLine::Get();
            if (FParse::Value(Cmd, TEXT("TourHudCadenceLog="), CsvPath, false) && !CsvPath.IsEmpty())
            {
                bLogEnabled = true;
                if (FPaths::IsRelative(CsvPath)) CsvPath = FPaths::ProjectDir() / CsvPath;
            }
            if (FParse::Value(Cmd, TEXT("TourHudCadenceShotDir="), ShotDir, false) && !ShotDir.IsEmpty())
            {
                bShotsEnabled = true;
                if (FPaths::IsRelative(ShotDir)) ShotDir = FPaths::ProjectDir() / ShotDir;
                ShotCount = 6;
                FParse::Value(Cmd, TEXT("TourHudCadenceShotCount="), ShotCount);
                FParse::Value(Cmd, TEXT("TourHudCadenceShotStep="), ShotStepSec);
                FParse::Value(Cmd, TEXT("TourHudCadenceShotPrefix="), ShotPrefix, false);
            }
            if (!bLogEnabled && !bShotsEnabled) return;

            FParse::Value(Cmd, TEXT("TourHudCadenceStartRaceSec="), StartRaceSec);
            FParse::Value(Cmd, TEXT("TourHudCadenceDurationSec="), DurationSec);
            FString ModeStr;
            if (FParse::Value(Cmd, TEXT("TourHudCadenceGapMode="), ModeStr, false))
            {
                if (ModeStr.Equals(TEXT("int"), ESearchCase::IgnoreCase)
                    || ModeStr.Equals(TEXT("interval"), ESearchCase::IgnoreCase))
                {
                    bGapModeForced = true;
                    ForcedGapMode = TourUI::EStandingsGapMode::IntervalToAhead;
                }
                else if (ModeStr.Equals(TEXT("gap"), ESearchCase::IgnoreCase))
                {
                    bGapModeForced = true;
                    ForcedGapMode = TourUI::EStandingsGapMode::GapToLeader;
                }
            }
            Rows.Reserve(4096);
        }

        void OnSyncFrame(
            ATourDriver& Driver,
            double NowS,
            bool bSlowInvalidated,
            bool bDiscreteDirty,
            bool bContinuousDirty,
            bool bSafetyRefresh)
        {
            EnsureParsed();
            if ((!bLogEnabled && !bShotsEnabled) || bFinished) return;

            if (bGapModeForced && Driver.GetHudRuntimeState().GetStandingsGapMode() != ForcedGapMode)
            {
                Driver.GetHudRuntimeState().SetStandingsGapMode(ForcedGapMode);
            }

            const double RaceS = Driver.GetRaceElapsedSeconds();
            if (RaceS < StartRaceSec)
            {
                PendingRowIndex = INDEX_NONE;
                return;
            }

            if (!bWindowStarted)
            {
                bWindowStarted = true;
                WindowStartWallS = NowS;
                ShotBaseWallS = NowS;
            }
            const double RelWallS = NowS - WindowStartWallS;

            if (bShotsEnabled)
            {
                if (ShotsTaken < ShotCount && NowS >= ShotBaseWallS + double(ShotsTaken) * ShotStepSec)
                {
                    IFileManager::Get().MakeDirectory(*ShotDir, true);
                    const FString Path = ShotDir / FString::Printf(TEXT("%s_%02d.png"), *ShotPrefix, ShotsTaken);
                    FScreenshotRequest::RequestScreenshot(Path, /*bInShowUI=*/true, /*bAddUniqueSuffix=*/false);
                    UE_LOG(LogTemp, Display, TEXT("TOUR HUD CADENCE SHOT %s wall=%.3f race=%.3f mode=%d"),
                        *Path, RelWallS, RaceS, int32(Driver.GetHudRuntimeState().GetStandingsGapMode()));
                    LastShotWallS = NowS;
                    ++ShotsTaken;
                }
                if (!bLogEnabled && ShotsTaken >= ShotCount && LastShotWallS > 0.0 && (NowS - LastShotWallS) >= 0.75)
                {
                    bFinished = true;
                    FPlatformMisc::RequestExit(false);
                }
            }

            if (!bLogEnabled) return;

            const auto& Standings = Driver.GetStandings();
            const TourUI::EStandingsGapMode Mode = Driver.GetHudRuntimeState().GetStandingsGapMode();
            const bool bGridHold = Driver.IsStartHoldActive() && RaceS <= 0.01;
            FSampleRow Row;
            Row.Frame = GFrameCounter;
            Row.WallRelS = RelWallS;
            Row.RaceElapsedS = RaceS;
            Row.PerfOverlayMode = int32(Driver.Settings.PerfOverlay);
            Row.GapMode = int32(Mode);
            Row.StandingsCount = Standings.Num();
            Row.bSlowInvalidated = bSlowInvalidated ? 1 : 0;
            Row.bDiscreteDirty = bDiscreteDirty ? 1 : 0;
            Row.bContinuousDirty = bContinuousDirty ? 1 : 0;
            Row.bSafetyRefresh = bSafetyRefresh ? 1 : 0;
            Row.SlowPaintCount = TotalSlowPaints;
            Row.SlowPaintUs = 0.0;
            Row.FastPaintUs = LastFastPaintUs;
            if (Standings.Num() > 1)
            {
                Row.P2GapRawS = Standings[1].GapToLeaderS;
                Row.P2Disp = TourUI::FormatStandingsRowGapOrInt(Standings, 1, Mode, bGridHold);
            }
            if (Standings.Num() > 2)
            {
                Row.P3GapRawS = Standings[2].GapToLeaderS;
                Row.P3IntRawS = FMath::Max(0.0, Standings[2].GapToLeaderS - Standings[1].GapToLeaderS);
                Row.P3Disp = TourUI::FormatStandingsRowGapOrInt(Standings, 2, Mode, bGridHold);
            }
            Row.LiveDispSig = HashFormattedStandings(Standings, Mode, bGridHold);
            Row.PaintedDispSig = LastPaintedDispSig;
            PendingRowIndex = Rows.Add(MoveTemp(Row));

            if (RelWallS >= DurationSec && (!bShotsEnabled || ShotsTaken >= ShotCount))
            {
                FlushAndExit();
            }
        }

        void OnSlowPaint(const ATourDriver* Car, double PaintUs)
        {
            if (!bLogEnabled || bFinished) return;
            ++TotalSlowPaints;
            LastSlowPaintUs = PaintUs;
            if (Car)
            {
                const auto& Standings = Car->GetStandings();
                const TourUI::EStandingsGapMode Mode = Car->GetHudRuntimeState().GetStandingsGapMode();
                const bool bGridHold = Car->IsStartHoldActive() && Car->GetRaceElapsedSeconds() <= 0.01;
                LastPaintedDispSig = HashFormattedStandings(Standings, Mode, bGridHold);
            }
            if (Rows.IsValidIndex(PendingRowIndex))
            {
                Rows[PendingRowIndex].SlowPaintCount = TotalSlowPaints;
                Rows[PendingRowIndex].SlowPaintUs = PaintUs;
                Rows[PendingRowIndex].PaintedDispSig = LastPaintedDispSig;
            }
        }

        void OnFastPaint(double PaintUs)
        {
            if (!bLogEnabled || bFinished) return;
            LastFastPaintUs = PaintUs;
            if (Rows.IsValidIndex(PendingRowIndex))
            {
                Rows[PendingRowIndex].FastPaintUs = PaintUs;
            }
        }

        void FlushAndExit()
        {
            bFinished = true;
            IFileManager::Get().MakeDirectory(*FPaths::GetPath(CsvPath), true);
            FString Out;
            Out.Reserve(Rows.Num() * 140);
            Out += TEXT("frame,wall_rel_s,race_elapsed_s,perf_overlay_mode,gap_mode,standings_count,slow_invalidated,discrete_dirty,continuous_dirty,safety_refresh,slow_paint_count,slow_paint_us,fast_paint_us,p2_gap_raw_s,p3_gap_raw_s,p3_int_raw_s,live_disp_sig,painted_disp_sig,p2_disp,p3_disp\n");
            for (const FSampleRow& R : Rows)
            {
                Out += FString::Printf(
                    TEXT("%llu,%.6f,%.6f,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.6f,%.6f,%.6f,%llu,%llu,%s,%s\n"),
                    static_cast<unsigned long long>(R.Frame),
                    R.WallRelS, R.RaceElapsedS, R.PerfOverlayMode, R.GapMode, R.StandingsCount,
                    R.bSlowInvalidated, R.bDiscreteDirty, R.bContinuousDirty, R.bSafetyRefresh,
                    R.SlowPaintCount, R.SlowPaintUs, R.FastPaintUs,
                    R.P2GapRawS, R.P3GapRawS, R.P3IntRawS,
                    static_cast<unsigned long long>(R.LiveDispSig),
                    static_cast<unsigned long long>(R.PaintedDispSig),
                    *R.P2Disp, *R.P3Disp);
            }
            const bool bSaved = FFileHelper::SaveStringToFile(Out, *CsvPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
            UE_LOG(LogTemp, Display, TEXT("TOUR HUD CADENCE LOG saved=%d rows=%d slowPaints=%d path=%s"),
                bSaved ? 1 : 0, Rows.Num(), TotalSlowPaints, *CsvPath);
            FPlatformMisc::RequestExit(false);
        }
    };

    inline FTourHudCadenceProbe& GetHudCadenceProbe()
    {
        static FTourHudCadenceProbe Probe;
        return Probe;
    }
#endif
    inline bool AreasEqual(const TourUI::FArea& A, const TourUI::FArea& B)
    {
        return A.X == B.X && A.Y == B.Y && A.W == B.W && A.H == B.H;
    }

    inline bool ResolveUseBroadcastHud(const ATourDriver& Car)
    {
        bool bBroadcastPreview = false;
#if WITH_DEV_AUTOMATION_TESTS
        {
            FString PreviewMode;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
                && (PreviewMode.Equals(TEXT("broadcast"), ESearchCase::IgnoreCase)
                    || PreviewMode.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase)
                    || PreviewMode.Equals(TEXT("broadcast_wet"), ESearchCase::IgnoreCase)
                    || PreviewMode.Equals(TEXT("broadcast_ev"), ESearchCase::IgnoreCase)
                    || PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase)
                    || PreviewMode.Equals(TEXT("hud22_ev"), ESearchCase::IgnoreCase)))
            {
                bBroadcastPreview = true;
            }
        }
#endif
        return (Car.IsSpectatorSession() && Car.GetHudRuntimeState().IsSpectateBroadcastHudEnabled()) || bBroadcastPreview;
    }

    inline uint64 CombineSlowRailDiscreteHash(
        const TourUI::FSlowHudDirtyKey& DirtyKey,
        const FIntPoint& CanvasSize,
        const TourUI::FHudViewportLayout& HudLayout,
        bool bSlowLayerActive,
        int32 DrivingAlphaStep,
        bool bUseBroadcastHud,
        uint8 Language,
        const ATourDriver* OwnerPtr)
    {
        uint64 H = 14695981039346656037ULL;
        auto Mix = [&H](uint64 V)
        {
            H ^= V;
            H *= 1099511628211ULL;
        };
        // Immediate 0-latency invalidation keys: structural/modal/control/focus/weather-tier transitions.
        Mix(DirtyKey.TrackId);
        Mix(uint64(DirtyKey.StandingsCount)
            | (uint64(DirtyKey.GapMode) << 8)
            | (uint64(DirtyKey.FocusCarIndex) << 16)
            | (uint64(DirtyKey.FastestLapCarIndex) << 24)
            | (uint64(DirtyKey.MfdPinnedPage) << 32)
            | (uint64(DirtyKey.MfdSelectedRow) << 40)
            | (uint64(DirtyKey.MfdAlphaStep) << 48)
            | (uint64(DirtyKey.MfdTcTier) << 56));
        Mix(uint64(uint16(DirtyKey.MfdBrakeBiasDeciPct))
            | (uint64(DirtyKey.MfdAbsMode) << 16)
            | (uint64(DirtyKey.PerfOverlayMode) << 24)
            | (uint64(DirtyKey.WeatherState) << 32)
            | (uint64(DirtyKey.WeatherWetnessTier) << 40)
            | (uint64(DirtyKey.WeatherForecastState) << 48)
            | (uint64(DirtyKey.SectorYellowMask) << 56));
        Mix(uint64(DirtyKey.SafeZonePctInt)
            | (uint64(DirtyKey.FlagsMask) << 8)
            | (uint64(DirtyKey.VisibilityFlagsMask) << 16)
            | (uint64(bSlowLayerActive ? 1u : 0u) << 24)
            | (uint64(bUseBroadcastHud ? 1u : 0u) << 25)
            | (uint64(uint8(FMath::Clamp(DrivingAlphaStep, 0, 255))) << 32)
            | (uint64(Language) << 40)
            | (uint64(DirtyKey.HudProfile) << 48));
        Mix((uint64(uint32(CanvasSize.X)) << 32) | uint64(uint32(CanvasSize.Y)));
        Mix((uint64(uint32(FMath::RoundToInt(HudLayout.SlateW * 4.f))) << 32)
            | uint64(uint32(FMath::RoundToInt(HudLayout.SlateH * 4.f))));
        Mix(uint64(uint32(FMath::RoundToInt(HudLayout.SafeMarginDesignX * 4.f))));
        Mix(reinterpret_cast<uintptr_t>(OwnerPtr));
        return H;
    }

    inline uint64 CombineSlowRailContinuousHash(const TourUI::FSlowHudDirtyKey& DirtyKey)
    {
        uint64 H = 14695981039346656037ULL;
        auto Mix = [&H](uint64 V)
        {
            H ^= V;
            H *= 1099511628211ULL;
        };
        // Pace live race-order swaps (side-by-side pack battles) together with 0.01 s timing
        // on the phase-locked 4.0 Hz grid so nose-to-nose battles never trigger 8-25 ms flicker
        // bursts, while user/modal/mode/focus/MFD/weather-tier transitions remain 0-frame discrete.
        Mix(DirtyKey.StandingsOrderSignature);
        Mix(DirtyKey.StandingsSignature);
        Mix(DirtyKey.MfdContentSignature);
        Mix(DirtyKey.PerfDetailedSignature);
        Mix(uint64(uint16(DirtyKey.PerfFpsInt))
            | (uint64(uint16(DirtyKey.PerfMsTenths)) << 16)
            | (uint64(DirtyKey.WeatherWetnessPct) << 32)
            | (uint64(uint16(DirtyKey.WeatherWaterDepthTenthsMm)) << 40)
            | (uint64(uint8(DirtyKey.WeatherTrackTempC)) << 56));
        Mix(uint64(uint16(DirtyKey.WindSpeedKph)) | (uint64(uint16(DirtyKey.WindHeadingDeg)) << 16));
        return H;
    }

    struct FSlateMenuSnapshot
    {
        int32 Page = -1;
        FIntPoint CanvasSize = FIntPoint::ZeroValue;
        bool bInMenu = false;
        uint8 Language = 0;
        uint8 InputDevice = 0;
        // Menu pages (0..2)
        int32 Vehicle = -1;
        int32 Paint = -1;
        int32 Track = -1;
        int32 Variation = -1;
        int32 MapView = -1;
        int32 Focus = -1;
        int32 RaceMode = -1;
        int32 LapCount = -1;
        int32 AICount = -1;
        int32 AiDifficulty = -1;
        uint8 TimeOfDaySetting = 0;
        uint8 ResolvedTimeOfDay = 0;
        uint8 Weather = 0;
        uint8 TireCompound = 0;
        uint8 WeatherRate = 0;
        uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed;
        bool bUseCustomAILineup = false;
        uint32 AIVehiclePoolMask = 0;
        uint32 AILineupSeed = 0;
        TArray<ETourVehicleId> AIVehicleSlots;
        bool bAILineupOpen = false;
        uint8 AILineupZone = 0;
        int32 AILineupPoolIdx = -1;
        int32 AILineupActionIdx = -1;
        int32 AILineupSlotIdx = -1;
        int32 AILineupAxisIdx = -1;
        TStaticArray<TourSettings::FAiSlotPersonalityOverride, TourSettings::FTourSettings::AiPersonalitySlotCount> AiSlotPersonalities;
        bool bMenuDetails = false;
        bool bMenuQuitConfirm = false;
        bool bMenuQuitConfirmSelectQuit = false;
        bool bMenuStartTransitionPending = false;
        bool bMenuStatusActive = false;
        FString MenuStatusText;
        // Settings page (3)
        int32 SettingsCategory = -1;
        int32 SettingsSelection = -1;
        int32 SettingsFocusZone = -1;
        int32 SettingsActionButton = -1;
        uint8 SettingsBindingsTab = 0;
        uint8 SettingsBindingsContext = 0;
        bool bSettingsDirty = false;
        TourSettings::FSettingsContext SettingsContext;
        TourSettings::FTourSettings SettingsDraft;
        FString SettingsStatus;
        bool bDlssAvail = false;
        bool bRrAvail = false;
        bool bReflexAvail = false;
        bool bFgAvail = false;
        bool bRealTimePresent = false;
        int32 AppliedUpscalerMode = 0;
        bool bAppliedDlss = false;
        float AppliedScreenPct = 0.f;
        bool bAppliedRr = false;
        bool bAppliedReflex = false;
        int32 AppliedFg = 0;

        static FSlateMenuSnapshot Capture(const ATourDriver& Driver, int32 InPage, const FIntPoint& InCanvasSize)
        {
            FSlateMenuSnapshot S;
            S.Page = InPage;
            S.CanvasSize = InCanvasSize;
            S.bInMenu = Driver.IsInMenu();
            S.Language = static_cast<uint8>(TourLoc::GetLanguage());
            S.InputDevice = static_cast<uint8>(TourInput::GetActiveDevice());
            if (InPage == 3)
            {
                const auto& M = Driver.SettingsMenu;
                S.SettingsCategory = M.Category;
                S.SettingsSelection = M.Selection;
                S.SettingsFocusZone = int32(M.FocusZone);
                S.SettingsActionButton = int32(M.ActionButton);
                S.SettingsBindingsTab = uint8(M.BindingsTab);
                S.SettingsBindingsContext = uint8(M.BindingsContext);
                S.bSettingsDirty = M.bDirty;
                S.SettingsContext = M.Context;
                S.SettingsDraft = M.Draft;
                S.SettingsStatus = Driver.SettingsStatus;
                S.bDlssAvail = Driver.CachedUpscalingCaps.bDlssAvailable;
                S.bRrAvail = Driver.CachedUpscalingCaps.bRayReconstructionAvailable;
                S.bReflexAvail = Driver.CachedUpscalingCaps.bReflexAvailable;
                S.bFgAvail = Driver.CachedUpscalingCaps.bFrameGenerationAvailable;
                S.bRealTimePresent = Driver.CachedUpscalingCaps.bRealTimePresent;
                S.AppliedUpscalerMode = int32(Driver.LastUpscalingApply.AppliedMode);
                S.bAppliedDlss = Driver.LastUpscalingApply.bDlssActive;
                S.AppliedScreenPct = Driver.LastUpscalingApply.AppliedScreenPercentage;
                S.bAppliedRr = Driver.LastUpscalingApply.bRayReconstructionActive;
                S.bAppliedReflex = Driver.LastUpscalingApply.bReflexActive;
                S.AppliedFg = Driver.LastUpscalingApply.AppliedFrameGeneration;
            }
            else if (InPage >= 0 && InPage < 3)
            {
                const auto& M = Driver.Menu;
                S.Vehicle = M.Vehicle;
                S.Paint = M.Paint;
                S.Track = M.Track;
                S.Variation = M.Variation;
                S.MapView = int32(M.MapView);
                S.Focus = M.Focus;
                S.RaceMode = int32(M.RaceMode);
                S.LapCount = M.LapCount;
                S.AICount = M.AICount;
                S.AiDifficulty = int32(Driver.Settings.AiDifficulty);
                S.TimeOfDaySetting = static_cast<uint8>(M.TimeOfDaySetting);
                S.ResolvedTimeOfDay = static_cast<uint8>(TourMenu::EffectiveResolvedTimeOfDay(M));
                S.Weather = static_cast<uint8>(M.Weather);
                S.TireCompound = static_cast<uint8>(M.TireCompound);
                S.WeatherRate = static_cast<uint8>(M.WeatherRate);
                S.WeatherSeed = M.WeatherSeed;
                S.bUseCustomAILineup = M.bUseCustomAILineup;
                S.AIVehiclePoolMask = M.AIVehiclePoolMask;
                S.AILineupSeed = M.AILineupSeed;
                S.AIVehicleSlots = M.AIVehicleSlots;
                S.bAILineupOpen = Driver.AILineupOverlay.bOpen;
                S.AILineupZone = uint8(Driver.AILineupOverlay.Zone);
                S.AILineupPoolIdx = Driver.AILineupOverlay.PoolIndex;
                S.AILineupActionIdx = Driver.AILineupOverlay.ActionIndex;
                S.AILineupSlotIdx = Driver.AILineupOverlay.SlotIndex;
                S.AILineupAxisIdx = Driver.AILineupOverlay.AxisIndex;
                S.AiSlotPersonalities = Driver.Settings.AiSlotPersonalities;
                S.bMenuDetails = Driver.bMenuDetails;
                S.bMenuQuitConfirm = Driver.bMenuQuitConfirm;
                S.bMenuQuitConfirmSelectQuit = Driver.bMenuQuitConfirmSelectQuit;
                S.bMenuStartTransitionPending = Driver.IsMenuStartTransitionPending();
                S.bMenuStatusActive = TourMenu::HasStatus(M);
                if (S.bMenuStatusActive) S.MenuStatusText = M.Status;
            }
            return S;
        }

        bool Equals(const FSlateMenuSnapshot& O) const
        {
            if (Page != O.Page || CanvasSize != O.CanvasSize || bInMenu != O.bInMenu || Language != O.Language || InputDevice != O.InputDevice) return false;
            if (Page == 3)
            {
                return SettingsCategory == O.SettingsCategory &&
                    SettingsSelection == O.SettingsSelection &&
                    SettingsFocusZone == O.SettingsFocusZone &&
                    SettingsActionButton == O.SettingsActionButton &&
                    SettingsBindingsTab == O.SettingsBindingsTab &&
                    SettingsBindingsContext == O.SettingsBindingsContext &&
                    bSettingsDirty == O.bSettingsDirty &&
                    SettingsContext == O.SettingsContext &&
                    SettingsStatus == O.SettingsStatus &&
                    bDlssAvail == O.bDlssAvail &&
                    bRrAvail == O.bRrAvail &&
                    bReflexAvail == O.bReflexAvail &&
                    bFgAvail == O.bFgAvail &&
                    bRealTimePresent == O.bRealTimePresent &&
                    AppliedUpscalerMode == O.AppliedUpscalerMode &&
                    bAppliedDlss == O.bAppliedDlss &&
                    FMath::IsNearlyEqual(AppliedScreenPct, O.AppliedScreenPct, 1.e-3f) &&
                    bAppliedRr == O.bAppliedRr &&
                    bAppliedReflex == O.bAppliedReflex &&
                    AppliedFg == O.AppliedFg &&
                    SettingsDraft.Equals(O.SettingsDraft);
            }
            if (Page >= 0 && Page < 3)
            {
                return Vehicle == O.Vehicle &&
                    Paint == O.Paint &&
                    Track == O.Track &&
                    Variation == O.Variation &&
                    MapView == O.MapView &&
                    Focus == O.Focus &&
                    RaceMode == O.RaceMode &&
                    LapCount == O.LapCount &&
                    AICount == O.AICount &&
                    AiDifficulty == O.AiDifficulty &&
                    TimeOfDaySetting == O.TimeOfDaySetting &&
                    ResolvedTimeOfDay == O.ResolvedTimeOfDay &&
                    Weather == O.Weather &&
                    TireCompound == O.TireCompound &&
                    WeatherRate == O.WeatherRate &&
                    WeatherSeed == O.WeatherSeed &&
                    bUseCustomAILineup == O.bUseCustomAILineup &&
                    AIVehiclePoolMask == O.AIVehiclePoolMask &&
                    AILineupSeed == O.AILineupSeed &&
                    AIVehicleSlots == O.AIVehicleSlots &&
                    bAILineupOpen == O.bAILineupOpen &&
                    AILineupZone == O.AILineupZone &&
                    AILineupPoolIdx == O.AILineupPoolIdx &&
                    AILineupActionIdx == O.AILineupActionIdx &&
                    AILineupSlotIdx == O.AILineupSlotIdx &&
                    AILineupAxisIdx == O.AILineupAxisIdx &&
                    [&]()
                    {
                        for (int32 I = 0; I < TourSettings::FTourSettings::AiPersonalitySlotCount; ++I)
                        {
                            if (!AiSlotPersonalities[I].Equals(O.AiSlotPersonalities[I])) return false;
                        }
                        return true;
                    }() &&
                    bMenuDetails == O.bMenuDetails &&
                    bMenuQuitConfirm == O.bMenuQuitConfirm &&
                    bMenuQuitConfirmSelectQuit == O.bMenuQuitConfirmSelectQuit &&
                    bMenuStartTransitionPending == O.bMenuStartTransitionPending &&
                    bMenuStatusActive == O.bMenuStatusActive &&
                    MenuStatusText == O.MenuStatusText;
            }
            return false;
        }
    };

    struct FSlateHudSnapshot
    {
        FIntPoint CanvasSize = FIntPoint::ZeroValue;
        uint8 Language = 0;
        uint8 InputDevice = 0;
        bool bHud = false;
        uint8 HudProfile = 0;
        bool bShowProximityRadar = true;
        uint8 PerfOverlay = 0;
        bool bPhysicsDebug = false;
        bool bPhysicsDebugCompact = false;
        bool bInspect = false;
        bool bPauseOpen = false;
        bool bPauseRestartConfirm = false;
        int32 PauseSelected = -1;
        int32 PauseHovered = -1;
        bool bResultsOpen = false;
        int32 ResultsFocus = -1;
        uint8 StandingsGapMode = 0;
        uint8 MfdPinnedPage = 0;
        bool bMfdLiveVisible = false;
        uint8 MfdSelectedRow = 0;
        int32 MfdAlphaStep = 0;
        int32 MfdBrakeBiasDeciPct = 610;
        int32 MfdTcTierIndex = 1;
        int32 MfdAbsModeIndex = 3;
        bool bBroadcastHudEnabled = true;
        int32 HudSafeZonePctInt = 0;
        int32 FocusCarIndex = -1;
        int32 Gear = -99;
        int32 LapCount = -1;
        bool bLapValid = true;
        uint8 StartPhase = 0;
        int32 StartLitLights = 0;
        bool bBrakeCue = false;
        bool bFinalLap = false;
        bool bCheckered = false;
        uint8 FinishPhase = 0;
        bool bFinishAnimActive = false;
        bool bQualiPbActive = false;
        bool bLeaderFinishedBanner = false;
        bool bRecoverPrompt = false;
        int32 StandingsCount = 0;
        // Discrete in-race weather & tire compound display snapshot (Wave 2C exclusive owner of TourSlate.cpp).
        bool bWeatherValid = false;
        uint8 WeatherSelectedPreset = 0;
        uint8 WeatherCurrentState = 0;
        uint8 WeatherForecastState = 0;
        uint8 WeatherTrend = 0;
        uint8 WeatherActiveCompound = 0;
        uint8 WeatherWetnessTier = 0;
        int32 WeatherWaterDepthTenthsMm = 0;
        int32 WeatherTrackTempIntC = 0;
        bool bWeatherDynamicActive = false;
        bool bWeatherCompoundMismatch = false;
        uint32 TvCameraCutId = 0;
        bool bTvCameraActive = false;
        bool bTvAutoBattle = false;
        bool bTvManualHold = false;
        uint8 ChaseView = 0;

        static FSlateHudSnapshot Capture(const ATourDriver& Driver, const FIntPoint& InCanvasSize)
        {
            FSlateHudSnapshot S;
            S.CanvasSize = InCanvasSize;
            S.Language = static_cast<uint8>(TourLoc::GetLanguage());
            S.InputDevice = static_cast<uint8>(TourInput::GetActiveDevice());
            S.bHud = Driver.Settings.IsHudEnabled();
            S.HudProfile = static_cast<uint8>(Driver.Settings.HudProfile);
            S.bShowProximityRadar = Driver.Settings.bShowProximityRadar;
            S.PerfOverlay = static_cast<uint8>(Driver.Settings.PerfOverlay);
            S.bPhysicsDebug = Driver.IsPhysicsDebugOpen();
            S.bPhysicsDebugCompact = Driver.IsPhysicsDebugCompact();
            S.bInspect = Driver.bInspect;
            S.bPauseOpen = Driver.IsPauseMenuOpen();
            if (S.bPauseOpen)
            {
                const auto& PM = Driver.GetPauseMenuState();
                S.bPauseRestartConfirm = PM.bRestartConfirmPending;
                S.PauseSelected = PM.SelectedIndex;
                S.PauseHovered = PM.HoveredIndex;
            }
            S.bResultsOpen = Driver.IsRaceResultsOpen();
            if (S.bResultsOpen)
            {
                S.ResultsFocus = Driver.GetRaceResultsFocusIndex();
            }
            S.StandingsGapMode = static_cast<uint8>(Driver.GetHudRuntimeState().GetStandingsGapMode());
            S.MfdPinnedPage = static_cast<uint8>(Driver.GetHudRuntimeState().GetMfdPinnedPage());
            S.bBroadcastHudEnabled = Driver.GetHudRuntimeState().IsSpectateBroadcastHudEnabled();
            S.HudSafeZonePctInt = FMath::RoundToInt(Driver.Settings.HudSafeZoneMarginPct * 100.0);
            const ATourDriver* View = Driver.GetFocusedCar();
            if (!View) View = &Driver;
            S.bMfdLiveVisible = View->Instruments.Mfd.bValid && View->Instruments.Mfd.bVisible;
            S.MfdSelectedRow = static_cast<uint8>(View->Instruments.Mfd.SelectedRow);
            S.MfdAlphaStep = FMath::RoundToInt(FMath::Clamp(View->Instruments.Mfd.ActiveAlpha, 0.f, 1.f) * 32.f);
            S.MfdBrakeBiasDeciPct = FMath::RoundToInt(View->Instruments.Mfd.BrakeBiasFrontPct * 10.f);
            S.MfdTcTierIndex = View->Instruments.Mfd.TcTierIndex;
            S.MfdAbsModeIndex = View->Instruments.Mfd.AbsModeIndex;
            S.FocusCarIndex = Driver.GetFocusCarIndex();
            S.Gear = View->Instruments.Gear;
            S.LapCount = View->Lap.Count;
            S.bLapValid = View->Lap.bValid;
            const auto& StartSeq = Driver.GetStartSequence();
            S.StartPhase = static_cast<uint8>(StartSeq.Phase);
            S.StartLitLights = StartSeq.LitRedLights;
            S.bBrakeCue = Driver.bShowCue && Driver.Cue.bBrake;
            S.bFinalLap = Driver.IsFinalLapActive() && (Driver.GetFinalLapBannerRemainingS() > 0.0);
            S.bCheckered = Driver.IsCheckeredBannerActive();
            const auto& Finish = Driver.GetFinishPresentation();
            S.FinishPhase = static_cast<uint8>(Finish.Phase);
            S.bFinishAnimActive = Finish.bAnimating;
            S.bQualiPbActive = Driver.GetQualifyingPbBanner().bActive;
            S.bLeaderFinishedBanner = Finish.bLeaderFinishedBannerActive;
            S.bRecoverPrompt = Driver.IsTrackRecoveryPromptVisible();
            S.StandingsCount = Driver.GetStandings().Num();
            const FTourWeatherRuntimeTelemetry& Wx =
                Driver.Instruments.Weather.bValid ? Driver.Instruments.Weather : View->Instruments.Weather;
            S.bWeatherValid = Wx.bValid;
            S.WeatherSelectedPreset = static_cast<uint8>(Wx.SelectedPreset);
            S.WeatherCurrentState = static_cast<uint8>(Wx.CurrentState);
            S.WeatherForecastState = static_cast<uint8>(Wx.ForecastState);
            S.WeatherTrend = static_cast<uint8>(Wx.Trend);
            S.WeatherActiveCompound = static_cast<uint8>(Wx.ActiveCompound);
            S.WeatherWetnessTier = static_cast<uint8>(TourAtmosphere::ClassifyTrackWetness(Wx.TrackWetness, Wx.WaterDepthMm));
            S.WeatherWaterDepthTenthsMm = FMath::RoundToInt((FMath::IsFinite(Wx.WaterDepthMm) ? Wx.WaterDepthMm : 0.f) * 10.f);
            S.WeatherTrackTempIntC = FMath::RoundToInt(FMath::IsFinite(Wx.TrackTempC) ? Wx.TrackTempC : 0.f);
            S.bWeatherDynamicActive = Wx.bDynamicActive;
            S.bWeatherCompoundMismatch = Wx.bCompoundMismatch;
            S.TvCameraCutId = Driver.GetTvCameraCutId();
            S.bTvCameraActive = Driver.IsTvBroadcastCameraActive();
            S.bTvAutoBattle = Driver.IsTvAutoBattleEnabled();
            S.bTvManualHold = Driver.IsTvManualOverrideHoldActive();
            S.ChaseView = static_cast<uint8>(Driver.GetChaseCameraView());
            return S;
        }

        bool Equals(const FSlateHudSnapshot& O) const
        {
            return CanvasSize == O.CanvasSize &&
                Language == O.Language &&
                InputDevice == O.InputDevice &&
                bHud == O.bHud &&
                HudProfile == O.HudProfile &&
                bShowProximityRadar == O.bShowProximityRadar &&
                PerfOverlay == O.PerfOverlay &&
                bPhysicsDebug == O.bPhysicsDebug &&
                bPhysicsDebugCompact == O.bPhysicsDebugCompact &&
                bInspect == O.bInspect &&
                bPauseOpen == O.bPauseOpen &&
                bPauseRestartConfirm == O.bPauseRestartConfirm &&
                PauseSelected == O.PauseSelected &&
                PauseHovered == O.PauseHovered &&
                bResultsOpen == O.bResultsOpen &&
                ResultsFocus == O.ResultsFocus &&
                StandingsGapMode == O.StandingsGapMode &&
                MfdPinnedPage == O.MfdPinnedPage &&
                bMfdLiveVisible == O.bMfdLiveVisible &&
                MfdSelectedRow == O.MfdSelectedRow &&
                MfdAlphaStep == O.MfdAlphaStep &&
                MfdBrakeBiasDeciPct == O.MfdBrakeBiasDeciPct &&
                MfdTcTierIndex == O.MfdTcTierIndex &&
                MfdAbsModeIndex == O.MfdAbsModeIndex &&
                bBroadcastHudEnabled == O.bBroadcastHudEnabled &&
                HudSafeZonePctInt == O.HudSafeZonePctInt &&
                FocusCarIndex == O.FocusCarIndex &&
                Gear == O.Gear &&
                LapCount == O.LapCount &&
                bLapValid == O.bLapValid &&
                StartPhase == O.StartPhase &&
                StartLitLights == O.StartLitLights &&
                bBrakeCue == O.bBrakeCue &&
                bFinalLap == O.bFinalLap &&
                bCheckered == O.bCheckered &&
                FinishPhase == O.FinishPhase &&
                bFinishAnimActive == O.bFinishAnimActive &&
                bQualiPbActive == O.bQualiPbActive &&
                bLeaderFinishedBanner == O.bLeaderFinishedBanner &&
                bRecoverPrompt == O.bRecoverPrompt &&
                StandingsCount == O.StandingsCount &&
                bWeatherValid == O.bWeatherValid &&
                WeatherSelectedPreset == O.WeatherSelectedPreset &&
                WeatherCurrentState == O.WeatherCurrentState &&
                WeatherForecastState == O.WeatherForecastState &&
                WeatherTrend == O.WeatherTrend &&
                WeatherActiveCompound == O.WeatherActiveCompound &&
                WeatherWetnessTier == O.WeatherWetnessTier &&
                WeatherWaterDepthTenthsMm == O.WeatherWaterDepthTenthsMm &&
                WeatherTrackTempIntC == O.WeatherTrackTempIntC &&
                bWeatherDynamicActive == O.bWeatherDynamicActive &&
                bWeatherCompoundMismatch == O.bWeatherCompoundMismatch &&
                TvCameraCutId == O.TvCameraCutId &&
                bTvCameraActive == O.bTvCameraActive &&
                bTvAutoBattle == O.bTvAutoBattle &&
                bTvManualHold == O.bTvManualHold &&
                ChaseView == O.ChaseView;
        }
    };
}

// Perf 2.3 Wave 2.3B (Pillar C1): Dedicated slow-rail HUD layer wrapped in its own
// STourInvalidationPanel (zero SRetainerWidget -> +0.0 MB VRAM/RT pool). Invalidated strictly
// when FSlowHudDirtyKey, layout, finish fade alpha, or bounded safety refresh triggers.
class STourSlowRailLayer final : public SCompoundWidget
{
public:
    SLATE_BEGIN_ARGS(STourSlowRailLayer) {}
    SLATE_END_ARGS()

    void Construct(const FArguments&)
    {
        SetCanTick(false);
        ChildSlot[SNew(SOverlay)];
        // Option-A phase-locked 4.0 Hz (0.25 s) broadcast slow-rail cadence for continuous telemetry
        // (1:1 centisecond standings GAP/INT, live MFD values, F3 PerfOverlay) with bounded 0.50 s
        // active-race safety heartbeat, while discrete structural transitions repaint at 0-frame latency
        // without resetting or shifting the continuous 250 ms phase grid.
        CadenceClock.IntervalSec = TourSlateInvalidation::ResolveCadenceIntervalSec(
            TourSlateInvalidation::ETourHudCadenceTier::Broadcast4Hz);
        CadenceClock.SafetyIntervalSec = TourSlateInvalidation::SlowRailSafetyRefreshIntervalSec;
    }

    void SyncFromRoot(
        ATourDriver& Driver,
        const FIntPoint& CanvasSize,
        const TourUI::FHudViewportLayout& InHudLayout,
        int32 InPage,
        bool bForceInvalidate)
    {
        Owner = &Driver;
        ActiveHudLayout = InHudLayout;

        const bool bShouldDraw = (InPage == 4)
            && !Driver.bInspect
            && Driver.Route.Length > 0.0
            && Driver.Settings.IsHudEnabled();
        const float NextAlpha = bShouldDraw ? Driver.GetFinishPresentation().DrivingHudAlpha : 0.f;
        const bool bNextActive = bShouldDraw && (NextAlpha > 0.01f);

        if (!bNextActive)
        {
            const bool bWasActive = bActive;
            bActive = false;
            DrivingAlpha = 0.f;
            bUseBroadcastHud = false;
            bHasDiscreteHash = false;
            LastDiscreteHash = 0;
            LastContinuousHash = 0;
            if (bWasActive || bForceInvalidate)
            {
                CadenceClock.Reset();
                Invalidate(EInvalidateWidgetReason::Paint);
            }
            return;
        }

        const ATourDriver* View = Driver.GetFocusedCar();
        if (!View) View = &Driver;
        const bool bNextBroadcast = TourSlateInternal::ResolveUseBroadcastHud(Driver);
        const int32 AlphaStep = FMath::RoundToInt(FMath::Clamp(NextAlpha, 0.f, 1.f) * 64.f);
        TourUI::FSlowHudDirtyKey DirtyKey = TourUI::CaptureSlowHudDirtyKey(Driver, View, bNextBroadcast);
        // Never allow live FPS/ms jitter to dirty the slow-rail panel while F3 PerfOverlay is Off.
        if (Driver.Settings.PerfOverlay == TourSettings::EPerfOverlayMode::Off)
        {
            DirtyKey.PerfFpsInt = 0;
            DirtyKey.PerfMsTenths = 0;
        }
        const uint64 DiscreteHash = TourSlateInternal::CombineSlowRailDiscreteHash(
            DirtyKey,
            CanvasSize,
            InHudLayout,
            true,
            AlphaStep,
            bNextBroadcast,
            static_cast<uint8>(TourLoc::GetLanguage()),
            &Driver);
        const uint64 ContinuousHash = TourSlateInternal::CombineSlowRailContinuousHash(DirtyKey);

        const bool bStateTransition = !bActive || (bUseBroadcastHud != bNextBroadcast);
        const bool bDiscreteDirty = !bHasDiscreteHash || (DiscreteHash != LastDiscreteHash);
        const bool bContinuousDirty = (ContinuousHash != LastContinuousHash);
        bActive = true;
        DrivingAlpha = NextAlpha;
        bUseBroadcastHud = bNextBroadcast;

        const double NowS = FPlatformTime::Seconds();
        const bool bDeterministicImmediate = GIsAutomationTesting || FApp::UseFixedTimeStep();
        // Active multi-car live racing (excluding grid hold, menus, settings, pause, race results)
        // enables the bounded 0.50 s phase-aligned safety heartbeat; static/idle screens stay 0 Hz.
        const bool bLiveRaceHeartbeatActive = (DirtyKey.StandingsCount > 1)
            && ((DirtyKey.VisibilityFlagsMask & 0x1Fu) == 0u);
        const TourSlateInvalidation::FTourPhaseLockedCadenceDecision Decision = CadenceClock.Evaluate(
            NowS,
            bForceInvalidate || bStateTransition,
            bDiscreteDirty,
            bContinuousDirty,
            bLiveRaceHeartbeatActive,
            bDeterministicImmediate);

        if (Decision.bShouldRepaint)
        {
            bHasDiscreteHash = true;
            LastDiscreteHash = DiscreteHash;
            LastContinuousHash = ContinuousHash;
            Invalidate(EInvalidateWidgetReason::Paint);
        }
#if WITH_DEV_AUTOMATION_TESTS
        TourSlateInternal::GetHudCadenceProbe().OnSyncFrame(
            Driver,
            NowS,
            Decision.bShouldRepaint,
            Decision.bDiscreteTrigger,
            Decision.bContinuousTrigger,
            Decision.bSafetyHeartbeatTrigger);
#endif
    }

    virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& Geo, const FSlateRect& Clip,
        FSlateWindowElementList& List, int32 Z, const FWidgetStyle& Style, bool Enabled) const override
    {
#if WITH_DEV_AUTOMATION_TESTS
        const double PaintStartS = FPlatformTime::Seconds();
#endif
        Z = SCompoundWidget::OnPaint(Args, Geo, Clip, List, Z, Style, Enabled) + 1;
        const ATourDriver* PaintedCar = nullptr;
        if (bActive && DrivingAlpha > 0.01f)
        {
            if (const ATourDriver* Car = Owner.Get())
            {
                PaintedCar = Car;
                const ATourDriver* View = Car->GetFocusedCar();
                if (!View) View = Car;
                const TourUI::FPanel HudP = TourUI::FPanel{Geo, List, Z}.WithHudLayout(ActiveHudLayout);
                HudP.WithOpacityOffset(DrivingAlpha).DrawSlowRailHud(*Car, View, bUseBroadcastHud);
            }
        }
#if WITH_DEV_AUTOMATION_TESTS
        TourSlateInternal::GetHudCadenceProbe().OnSlowPaint(
            PaintedCar, (FPlatformTime::Seconds() - PaintStartS) * 1.0e6);
#endif
        // Return a constant layer span so the sibling FastDynamic STourInvalidationPanel
        // always receives a stable IncomingLayerId and never triggers spurious recaches.
        return Z + TourSlateInvalidation::DualHudSlowRailLayerSpan;
    }

private:
    TWeakObjectPtr<ATourDriver> Owner;
    TourUI::FHudViewportLayout ActiveHudLayout;
    TourSlateInvalidation::FTourPhaseLockedCadenceClock CadenceClock;
    float DrivingAlpha = 0.f;
    uint64 LastDiscreteHash = 0;
    uint64 LastContinuousHash = 0;
    bool bHasDiscreteHash = false;
    bool bActive = false;
    bool bUseBroadcastHud = false;
};

class STourRoot final : public SCompoundWidget
{
public:
    SLATE_BEGIN_ARGS(STourRoot) {}
    SLATE_END_ARGS()
    void Construct(const FArguments&)
    {
        SetCanTick(false);
        // Scheme A2: ZERO SBackgroundBlur passes across all menu, garage, circuit, AI lineup,
        // settings, and HUD pages to guarantee native 4K 60+ fps budget.
        ChildSlot[SNew(SOverlay)];
        Reveal=Sequence.AddCurve(0.f,.19f,ECurveEaseFunction::QuadOut);
    }

    void MarkDirty()
    {
        bForceRepaint = true;
    }

    void SetHostBox(const TSharedPtr<SBox>& InBox)
    {
        HostBox = InBox;
    }

    void SetSlowRailLayer(const TSharedPtr<STourSlowRailLayer>& InSlowRail)
    {
        SlowRailLayer = InSlowRail;
    }

    void Present(ATourDriver& Driver, const FIntPoint& CanvasSize)
    {
        const bool bOwnerChanged = (Owner.Get() != &Driver);
        Owner = &Driver;
        const int Next = Driver.IsSettingsOpen() ? 3 : Driver.IsInMenu() ? int(Driver.MenuPage) : 4;
        const bool bPageChanged = (Page != Next);
        bool bHostBoxResized = false;
        bool bDirty = bForceRepaint || bOwnerChanged || bPageChanged;
        if (bPageChanged)
        {
            Page = Next;
            if (Page != 4) Sequence.Play(AsShared());
        }

        // HUD & UI 2.0 Wave 1: 9-anchor height-normalized layout for In-Race HUD (Page == 4),
        // while keeping Menu / Garage / Circuit / AI Grid / Settings (Page < 4) strictly on 1600x900 16:9 safe frame.
        if (Page == 4)
        {
            ActiveHudLayout = TourUI::ResolveHudViewportLayout(
                float(CanvasSize.X), float(CanvasSize.Y), float(Driver.Settings.HudSafeZoneMarginPct));
            if (TSharedPtr<SBox> BoxPin = HostBox.Pin())
            {
                if (!FMath::IsNearlyEqual(LastBoxW, ActiveHudLayout.SlateW, 0.25f)
                    || !FMath::IsNearlyEqual(LastBoxH, ActiveHudLayout.SlateH, 0.25f))
                {
                    BoxPin->SetWidthOverride(ActiveHudLayout.SlateW);
                    BoxPin->SetHeightOverride(ActiveHudLayout.SlateH);
                    LastBoxW = ActiveHudLayout.SlateW;
                    LastBoxH = ActiveHudLayout.SlateH;
                    bHostBoxResized = true;
                    bDirty = true;
                }
            }
        }
        else
        {
            ActiveHudLayout = TourUI::FHudViewportLayout();
            if (TSharedPtr<SBox> BoxPin = HostBox.Pin())
            {
                if (!FMath::IsNearlyEqual(LastBoxW, TourHudLayout::SafeFrameW, 0.25f)
                    || !FMath::IsNearlyEqual(LastBoxH, TourHudLayout::SafeFrameH, 0.25f))
                {
                    BoxPin->SetWidthOverride(TourHudLayout::SafeFrameW);
                    BoxPin->SetHeightOverride(TourHudLayout::SafeFrameH);
                    LastBoxW = TourHudLayout::SafeFrameW;
                    LastBoxH = TourHudLayout::SafeFrameH;
                    bHostBoxResized = true;
                    bDirty = true;
                }
            }
        }

        // Pillar C1: Sync slow-rail STourInvalidationPanel independently via FSlowHudDirtyKey + cadence gate.
        if (TSharedPtr<STourSlowRailLayer> SlowPin = SlowRailLayer.Pin())
        {
            const bool bForceSlow = bForceRepaint || bOwnerChanged || bPageChanged || bHostBoxResized;
            SlowPin->SyncFromRoot(Driver, CanvasSize, ActiveHudLayout, Page, bForceSlow);
        }

        const bool bSeqPlaying = (Page < 4) && Sequence.IsPlaying();
        if (bSeqPlaying || bLastSequencePlaying)
        {
            bDirty = true;
        }
        bLastSequencePlaying = bSeqPlaying;

        if (Page == 4)
        {
            // Item 295 (T1.7) + Perf 2.3B (Pillar C1): Avoid redundant FastDynamic Slate invalidations
            // while paused/results are static, and cap high-FPS (>60 Hz) active-driving fast-layer
            // rebuilds to silky 60 Hz wall-clock cadence (slow-rail stays cached on its own panel).
            const TourSlateInternal::FSlateHudSnapshot CurHud = TourSlateInternal::FSlateHudSnapshot::Capture(Driver, CanvasSize);
            const bool bDiscreteChanged = !bHasHudSnapshot || !CurHud.Equals(LastHudSnapshot);
            const bool bNeedAnimRepaint = CurHud.bFinishAnimActive || CurHud.bQualiPbActive || CurHud.bLeaderFinishedBanner;
            if (bDiscreteChanged)
            {
                bDirty = true;
            }
            else if (!bDirty && (bNeedAnimRepaint || (!CurHud.bPauseOpen && !CurHud.bResultsOpen)))
            {
                const double NowS = FPlatformTime::Seconds();
                if (TourSlateInvalidation::ShouldRepaintActiveHud(
                        NowS - LastHudPaintTimeS,
                        TourSlateInvalidation::FastDynamicHudIntervalSec,
                        GIsAutomationTesting,
                        FApp::UseFixedTimeStep(),
                        TourSlateInvalidation::IsSlateRenderingOffScreen()))
                {
                    bDirty = true;
                }
            }
            if (bDirty)
            {
                LastHudSnapshot = CurHud;
                bHasHudSnapshot = true;
                LastHudPaintTimeS = FPlatformTime::Seconds();
            }
        }
        else if (!bDirty)
        {
            const TourSlateInternal::FSlateMenuSnapshot Cur = TourSlateInternal::FSlateMenuSnapshot::Capture(Driver, Page, CanvasSize);
            if (!Cur.Equals(LastSnapshot))
            {
                LastSnapshot = Cur;
                bDirty = true;
            }
        }
        else
        {
            LastSnapshot = TourSlateInternal::FSlateMenuSnapshot::Capture(Driver, Page, CanvasSize);
        }

        bPendingInvalidate = bDirty;
    }

    void CommitHover(TourUI::FArea NewHover)
    {
        const bool bHoverChanged = !TourSlateInternal::AreasEqual(Hovered, NewHover);
        Hovered = NewHover;
        if (bPendingInvalidate || bHoverChanged)
        {
            bPendingInvalidate = false;
            bForceRepaint = false;
            Invalidate(EInvalidateWidgetReason::Paint);
        }
    }

    virtual int32 OnPaint(const FPaintArgs& Args,const FGeometry& Geo,const FSlateRect& Clip,
        FSlateWindowElementList& List,int32 Z,const FWidgetStyle& Style,bool Enabled) const override
    {
#if WITH_DEV_AUTOMATION_TESTS
        const double FastPaintStartS = FPlatformTime::Seconds();
#endif
        Z=SCompoundWidget::OnPaint(Args,Geo,Clip,List,Z,Style,Enabled)+1;
        const auto* Car=Owner.Get();
        if (!Car) return Z;
        const TourUI::FPanel P{Geo,List,Z};
        if (Page==4)
        {
            const TourUI::FPanel HudP = P.WithHudLayout(ActiveHudLayout);
            if (!Car->bInspect && Car->Route.Length>0.)
            {
                const float DrivingAlpha = Car->GetFinishPresentation().DrivingHudAlpha;
                if (DrivingAlpha > 0.01f)
                {
                    const TourUI::FPanel FadedHudP = HudP.WithOpacityOffset(DrivingAlpha);
                    if (Car->Settings.IsHudEnabled() && SlowRailLayer.IsValid())
                    {
                        const ATourDriver* View = Car->GetFocusedCar();
                        if (!View) View = Car;
                        FadedHudP.DrawFastDynamicHud(*Car, View, TourSlateInternal::ResolveUseBroadcastHud(*Car));
                    }
                    else
                    {
                        // HUD-off (F3 PerfOnly / StartLights / PhysicsDebug) or fallback path.
                        FadedHudP.Broadcast(*Car);
                    }
                }
                HudP.WithHudAnchor(TourUI::EHudAnchor::TopCenter).DrawFinishOverlays(*Car);
            }
            bool bPausePreview = false;
#if WITH_DEV_AUTOMATION_TESTS
            {
                FString PreviewMode;
                if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
                    && (PreviewMode.Equals(TEXT("pause"), ESearchCase::IgnoreCase)
                        || PreviewMode.Equals(TEXT("pause_confirm"), ESearchCase::IgnoreCase)))
                {
                    bPausePreview = true;
                }
            }
#endif
            if (Car->IsRaceResultsOpen()) TourRaceResults::Draw(HudP, *Car);
            else if (Car->IsPauseMenuOpen() || bPausePreview) HudP.PauseMenu(*Car);
        }
        else if (Page==3) P.Settings(*Car);
        else
        {
            P.Menu(*Car);
#if WITH_DEV_AUTOMATION_TESTS
            if (TourRaceResults::IsPreviewOverlayRequested())
            {
                const auto& TrackEntry = TourMenu::GetTrack(Car->Menu);
                const auto& VehEntry = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
                TourRaceResults::DrawPreviewFixture(P, TrackEntry.CircuitId, VehEntry, 0);
            }
#endif
        }
        if (Hovered.W>0 && !(Page==4 && (Car->IsPauseMenuOpen() || Car->IsRaceResultsOpen())) && !(Page<3 && Car->IsAILineupOpen()))
        {
            if (Page==4)
                P.BoxF(Hovered.X,Hovered.Y,Hovered.W,Hovered.H,TourUI::RGB(0xffffff,0.133f),0.f,4);
            else
                P.BoxF(Hovered.X,Hovered.Y+Hovered.H-2.f,Hovered.W,2.f,TourUI::MenuA2::CrimsonHi,0.f,20);
        }
        if (Page<4 && Sequence.IsPlaying())
            FSlateDrawElement::MakeBox(List,Z+4,Geo.ToPaintGeometry(),FCoreStyle::Get().GetBrush("WhiteBrush"),
                ESlateDrawEffect::None,TourUI::RGB(0x050c16,.35f*(1.f-Reveal.GetLerp())));
#if WITH_DEV_AUTOMATION_TESTS
        TourSlateInternal::GetHudCadenceProbe().OnFastPaint((FPlatformTime::Seconds() - FastPaintStartS) * 1.0e6);
#endif
        return Z+24;
    }
private:
    TourUI::FArea Hovered{};
    TWeakObjectPtr<ATourDriver> Owner;
    TWeakPtr<SBox> HostBox;
    TWeakPtr<STourSlowRailLayer> SlowRailLayer;
    TourUI::FHudViewportLayout ActiveHudLayout;
    float LastBoxW = TourHudLayout::SafeFrameW;
    float LastBoxH = TourHudLayout::SafeFrameH;
    int Page=-1;
    bool bForceRepaint = true;
    bool bPendingInvalidate = true;
    bool bLastSequencePlaying = false;
    bool bHasHudSnapshot = false;
    double LastHudPaintTimeS = 0.0;
    TourSlateInternal::FSlateMenuSnapshot LastSnapshot;
    TourSlateInternal::FSlateHudSnapshot LastHudSnapshot;
    FCurveSequence Sequence;
    FCurveHandle Reveal;
};

void ATourDisplay::EndPlay(const EEndPlayReason::Type Reason)
{
    if (Layer && GetWorld() && GetWorld()->GetGameViewport())
        GetWorld()->GetGameViewport()->RemoveViewportWidgetContent(Layer.ToSharedRef());
    Layer.Reset();
    Root.Reset();
    Super::EndPlay(Reason);
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    using namespace TourUI;
    using namespace TourMenu;
    auto* Car=Cast<ATourDriver>(GetOwningPawn());
    auto* Viewport=GetWorld()->GetGameViewport();
    if (!Canvas || !Viewport || !FSlateApplication::IsInitialized()) return;
    TourInput::EnsureInputPreprocessorRegistered();
    const bool bPerfOnly=!Car ? false : (!Car->IsInMenu() && !Car->IsSettingsOpen() &&
        !Car->Settings.bHud && (Car->Settings.PerfOverlay!=TourSettings::EPerfOverlayMode::Off || Car->IsPhysicsDebugOpen()) &&
        !Car->bInspect && Car->Route.Length>0.);
    if (!Car || (!Car->IsSettingsOpen() && !Car->IsPauseMenuOpen() && !Car->IsRaceResultsOpen() && (Car->IsInMenu()?Car->bMenuOverlay:
        ((!Car->Settings.bHud && !bPerfOnly) || Car->bInspect || Car->Route.Length<=0.))))
    {
        if (Layer) Layer->SetVisibility(EVisibility::Collapsed);
        return;
    }
    if (!Root)
    {
        // P1.2-C + Item 497 + Perf 2.3B (Pillar C1):
        // Dual sibling STourInvalidationPanel containers (zero SRetainerWidget -> +0.0 MB VRAM/RT Pool):
        //   - Slot 0 (SlowRailPanel): DrawSlowRailHud (Standings, Static Minimap + Weather/Wind, MFD, PerfOverlay),
        //     invalidated strictly on FSlowHudDirtyKey change / bounded refresh (inline prepass enabled for offscreen).
        //   - Slot 1 (FastDynamicPanel): DrawFastDynamicHud (60 Hz gauges/delta/radar/dots) + Modals + Menu/Settings.
        TSharedPtr<SBox> RootHostBox;
        TSharedPtr<STourInvalidationPanel> SlowRailPanel;
        TSharedPtr<STourSlowRailLayer> SlowRailWidget;
        TSharedPtr<STourInvalidationPanel> FastDynamicPanel;
        Layer=SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
            [SAssignNew(RootHostBox, SBox).WidthOverride(1600).HeightOverride(900)
                [SNew(SOverlay)
                    + SOverlay::Slot()
                    [
                        SAssignNew(SlowRailPanel, STourInvalidationPanel)
                        [
                            SAssignNew(SlowRailWidget, STourSlowRailLayer)
                        ]
                    ]
                    + SOverlay::Slot()
                    [
                        SAssignNew(FastDynamicPanel, STourInvalidationPanel)
                        [
                            SAssignNew(Root, STourRoot)
                        ]
                    ]]];
        SlowRailPanel->SetAllowOffscreenInlinePrepass(true);
        Root->SetHostBox(RootHostBox);
        Root->SetSlowRailLayer(SlowRailWidget);
        Viewport->AddViewportWidgetContent(Layer.ToSharedRef(),10);
    }
    if (Layer->GetVisibility() != EVisibility::HitTestInvisible)
    {
        Layer->SetVisibility(EVisibility::HitTestInvisible);
        Root->MarkDirty();
    }
    Root->Present(*Car, FIntPoint(Canvas->SizeX, Canvas->SizeY));
    FArea NextHover{};
    struct FHoverCommitGuard
    {
        STourRoot* Target;
        FArea& Area;
        ~FHoverCommitGuard() { if (Target) Target->CommitHover(Area); }
    } CommitGuard{Root.Get(), NextHover};
    const float S=FMath::Min(Canvas->SizeX/1600.f,Canvas->SizeY/900.f);
    const V Offset((Canvas->SizeX-1600*S)/2,(Canvas->SizeY-900*S)/2);
    float MX=0, MY=0;
    const bool Pointer=S>0 && PlayerOwner && PlayerOwner->bShowMouseCursor && PlayerOwner->GetMousePosition(MX,MY);
    if (Car->IsSettingsOpen())
    {
        if (Pointer)
        {
            const V P = (V(MX, MY) - Offset) / S;
            const bool bInMenu = Car->IsInMenu();
            const bool bReadOnly = Car->SettingsMenu.IsReadOnly();
            const bool bIsBindings = Car->SettingsMenu.IsBindingsCategory();
            const FArea W = SettingsWorkspaceArea(bInMenu);
            const FArea RB = SettingsResetBtnArea(bInMenu);
            const FArea AB = SettingsApplyBtnArea(bInMenu);
            const FArea BackR{W.X + W.W - 146.f, 852.f, 146.f, 32.f};
            if (!bReadOnly && Car->SettingsMenu.bDirty && AB.Contains(P)) NextHover = AB;
            else if (!bReadOnly && RB.Contains(P)) NextHover = RB;
            else if (BackR.Contains(P)) NextHover = BackR;
            else if (bInMenu && P.X < MenuA2::RailW)
            {
                for (int32 T = 0; T < MenuA2::TopTabCount; ++T)
                {
                    if (LeftRailTabArea(T).Contains(P)) { NextHover = LeftRailTabArea(T); break; }
                }
                if (NextHover.W <= 0.f && LeftRailQuitArea().Contains(P)) NextHover = LeftRailQuitArea();
            }
            else if (P.Y >= 100.f && P.Y < 146.f)
            {
                for (int32 I = 0; I < CategoryCount; ++I)
                {
                    const FArea CatBox = SettingsCategoryTabArea(I, bInMenu);
                    if (CatBox.Contains(P)) { NextHover = CatBox; break; }
                }
            }
            else if (bIsBindings)
            {
                for (int32 SIdx = 0; SIdx < 2; ++SIdx)
                {
                    const FArea ViewSeg = SettingsBindingsViewSegArea(SIdx, bInMenu);
                    if (ViewSeg.Contains(P)) { NextHover = ViewSeg; break; }
                }
                if (NextHover.W <= 0.f && Car->SettingsMenu.BindingsTab == TourBindings::EBindingViewTab::Gamepad)
                {
                    for (int32 CIdx = 0; CIdx < 2; ++CIdx)
                    {
                        const FArea CtxSeg = SettingsBindingsContextSegArea(CIdx, bInMenu);
                        if (CtxSeg.Contains(P)) { NextHover = CtxSeg; break; }
                    }
                }
            }
            else if (!bReadOnly)
            {
                const float ListW = W.W - 496.f - 28.f;
                if (P.X >= W.X && P.X <= W.X + ListW && P.Y >= 164.f && P.Y < 164.f + float(SettingsVisibleRows) * 58.f)
                {
                    const int32 VisRow = int32((P.Y - 164.f) / 58.f);
                    if (FirstRow(Car->SettingsMenu) + VisRow < Car->SettingsMenu.RowCount())
                        NextHover = FArea{W.X, 164.f + float(VisRow) * 58.f, ListW, 52.f};
                }
            }
        }
        return;
    }
    auto Hit=[&](FName Id,float X,float Y,float W,float H)
    {
        if (W <= 0.f || H <= 0.f || S <= 0.f) return;
        const FArea Bounds{X,Y,W,H};
        if (Pointer && Bounds.Contains((V(MX,MY)-Offset)/S)) NextHover=Bounds;
        AddHitBox(Offset+V(X,Y)*S,V(W,H)*S,Id,true);
    };
    if (!Car->IsInMenu())
    {
        // 9-anchor in-race HUD coordinate space (16:9 exact 1:1 parity; 21:9/16:10 full-viewport anchor mapping).
        const FHudViewportLayout HudLayout = ResolveHudViewportLayout(
            float(Canvas->SizeX), float(Canvas->SizeY), float(Car->Settings.HudSafeZoneMarginPct));
        const float HudScale = HudLayout.SlateToPixelScale;
        const V CenterOffsetSlate(HudLayout.ExtraSlateW * 0.5f, HudLayout.ExtraSlateH * 0.5f);
        const V TopLeftOffsetSlate(HudLayout.SafeMarginDesignX * TourHudLayout::DesignToSlate, 0.f);
        const V BottomRightOffsetSlate(
            (HudLayout.ExtraDesignW - HudLayout.SafeMarginDesignX) * TourHudLayout::DesignToSlate,
            HudLayout.ExtraSlateH);
        const bool HudPointer = HudScale > 0.f && PlayerOwner && PlayerOwner->bShowMouseCursor && PlayerOwner->GetMousePosition(MX, MY);
        const V HudSlatePt = HudPointer ? (V(MX, MY) / HudScale) : V::ZeroVector;

        auto HudHitTopLeft = [&](FName Id, float X, float Y, float W, float H)
        {
            if (W <= 0.f || H <= 0.f || HudScale <= 0.f) return;
            const FArea Bounds{X + float(TopLeftOffsetSlate.X), Y + float(TopLeftOffsetSlate.Y), W, H};
            if (HudPointer && Bounds.Contains(HudSlatePt)) NextHover = Bounds;
            AddHitBox(V(Bounds.X, Bounds.Y) * HudScale, V(W, H) * HudScale, Id, true);
        };

        if (Car->IsRaceResultsOpen())
        {
            if (Car->IsRaceResultsInteractive())
            {
                if (HudPointer)
                {
                    const V P = HudSlatePt - CenterOffsetSlate;
                    TourRaceResults::UpdatePointerHover(*Car, float(P.X), float(P.Y));
                    if (PlayerOwner->WasInputKeyJustPressed(EKeys::LeftMouseButton))
                    {
                        TourRaceResults::HandlePointerClick(*Car, float(P.X), float(P.Y));
                    }
                }
                for (int32 I=0;I<TourRaceResults::ButtonCount;++I)
                {
                    const TourRaceResults::EButton Btn = TourRaceResults::EButton(I);
                    const FTourHudRect R = TourRaceResults::ComputeButtonRectSlate(Btn);
                    AddHitBox((V(R.X, R.Y) + CenterOffsetSlate) * HudScale, V(R.W, R.H) * HudScale, TourRaceResults::ButtonHitBoxName(Btn), true);
                }
            }
            return;
        }
        if (Car->IsPauseMenuOpen())
        {
            if (HudPointer)
            {
                const V P = HudSlatePt - CenterOffsetSlate;
                Car->UpdatePauseMenuPointerHover(float(P.X), float(P.Y));
            }
            for (int32 I=0;I<TourPauseMenu::OptionCount;++I)
            {
                const FTourHudRect R = TourPauseMenu::ComputeRowRectSlate(I);
                AddHitBox((V(R.X, R.Y) + CenterOffsetSlate) * HudScale, V(R.W, R.H) * HudScale, TourPauseMenu::OptionHitBoxName(TourPauseMenu::EOption(I)), true);
            }
            return;
        }
        if (!Car->Settings.bHud) return;
        const auto& Rows = Car->GetStandings();
        const bool bMulti = Car->IsMultiCarSession();
        const bool bSpectate = Car->IsSpectatorSession();
        const bool bFooter = bSpectate || Car->bAutoDrive;

        auto PersistHudToggleIfAllowed = [&]()
        {
            if (!GIsAutomationTesting
                && !FParse::Param(FCommandLine::Get(), TEXT("TourIgnoreSettings"))
                && !Car->SettingsPath.IsEmpty())
            {
                TourSettings::SaveToFile(Car->Settings, Car->SettingsPath);
            }
        };

        const FHudProfileVisibility HudVis = EvaluateHudProfileVisibility(Car->Settings.HudProfile);

        // Wave 2 + HUD 2.1/2.3B: Single-slot MFD page cycle (N / L3 in driving; persisted in UserSettings.ini)
        // and GTWC Spectate Broadcast toggle (K / Gamepad Y in spectate).
        if (PlayerOwner && !Car->bInspect && !Car->IsFinishSequenceActive())
        {
            if (!bSpectate && HudVis.bShowPinnedMfd && (PlayerOwner->WasInputKeyJustPressed(EKeys::N)
                || PlayerOwner->WasInputKeyJustPressed(EKeys::Gamepad_LeftThumbstick)))
            {
                const EMfdPage NewPage = Car->GetHudRuntimeState().CycleMfdPage(1);
                Car->Settings.MfdPinnedPage = uint8(NewPage);
                PersistHudToggleIfAllowed();
                Root->MarkDirty();
            }
            else if (bSpectate && (PlayerOwner->WasInputKeyJustPressed(EKeys::K)
                || PlayerOwner->WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Top)))
            {
                Car->Settings.bSpectateBroadcastHud = Car->GetHudRuntimeState().ToggleSpectateBroadcastHud();
                PersistHudToggleIfAllowed();
                Root->MarkDirty();
            }
        }

        // Optional MFD header tab direct click when pointer is visible in driving mode.
        if (!bSpectate && HudVis.bShowPinnedMfd && HudPointer && Car->GetHudRuntimeState().GetMfdPinnedPage() != EMfdPage::Off)
        {
            constexpr float K = TourHudLayout::DesignToSlate;
            const float TabsStartX = MfdHud::PanelDesignX + MfdHud::PanelDesignW - 8.f - (4.f * 31.f + 3.f * 2.f);
            static constexpr EMfdPage TabPages[4] = {
                EMfdPage::Electronics, EMfdPage::TyresBrakes, EMfdPage::Relative, EMfdPage::Stint
            };
            for (int32 T = 0; T < 4; ++T)
            {
                const float TX = TabsStartX + float(T) * 33.f;
                const FArea TabArea{
                    TX * K + float(BottomRightOffsetSlate.X),
                    (MfdHud::PanelDesignY + 4.f) * K + float(BottomRightOffsetSlate.Y),
                    31.f * K,
                    (MfdHud::HeaderDesignH - 8.f) * K
                };
                if (TabArea.Contains(HudSlatePt))
                {
                    NextHover = TabArea;
                    if (PlayerOwner->WasInputKeyJustPressed(EKeys::LeftMouseButton))
                    {
                        Car->GetHudRuntimeState().SetMfdPinnedPage(TabPages[T]);
                        Car->Settings.MfdPinnedPage = uint8(TabPages[T]);
                        PersistHudToggleIfAllowed();
                        Root->MarkDirty();
                    }
                    break;
                }
            }
        }

        // Standings GAP / INT mode toggle via G key, Spectate Gamepad L3, or clicking the GAP/INT header cell.
        if (HudVis.bShowStandings && bMulti && Rows.Num() > 0)
        {
            const bool bGapHotkey = PlayerOwner && (PlayerOwner->WasInputKeyJustPressed(EKeys::G)
                || (bSpectate && PlayerOwner->WasInputKeyJustPressed(EKeys::Gamepad_LeftThumbstick)));
            if (bGapHotkey)
            {
                const EStandingsGapMode NewMode = Car->GetHudRuntimeState().ToggleStandingsGapMode();
                Car->Settings.StandingsGapMode = (NewMode == EStandingsGapMode::IntervalToAhead) ? 1 : 0;
                PersistHudToggleIfAllowed();
                Root->MarkDirty();
            }
            constexpr float K = TourHudLayout::DesignToSlate;
            const FTourHudRect ToggleD = StandingsGapModeToggleRectDesign();
            const FArea ToggleArea{
                ToggleD.X * K + float(TopLeftOffsetSlate.X),
                ToggleD.Y * K + float(TopLeftOffsetSlate.Y),
                ToggleD.W * K,
                ToggleD.H * K
            };
            if (HudPointer && ToggleArea.Contains(HudSlatePt))
            {
                NextHover = ToggleArea;
                if (PlayerOwner->WasInputKeyJustPressed(EKeys::LeftMouseButton))
                {
                    const EStandingsGapMode NewMode = Car->GetHudRuntimeState().ToggleStandingsGapMode();
                    Car->Settings.StandingsGapMode = (NewMode == EStandingsGapMode::IntervalToAhead) ? 1 : 0;
                    PersistHudToggleIfAllowed();
                    Root->MarkDirty();
                }
            }
        }

        if (HudVis.bShowStandings && bSpectate && bMulti && Rows.Num() > 0)
        {
            int32 FocusRowIdx = 0;
            for (int32 I = 0; I < Rows.Num(); ++I)
            {
                if (Rows[I].CarIndex == Car->GetFocusCarIndex()) { FocusRowIdx = I; break; }
            }
            int32 StartIdx = 0, DisplayCount = 0;
            TourHudLayout::ComputeOrderWindow(Rows.Num(), FocusRowIdx, StartIdx, DisplayCount);
            static const FName SpectateCarHitNames[16] = {
                FName(TEXT("SpectateCar0")),  FName(TEXT("SpectateCar1")),  FName(TEXT("SpectateCar2")),  FName(TEXT("SpectateCar3")),
                FName(TEXT("SpectateCar4")),  FName(TEXT("SpectateCar5")),  FName(TEXT("SpectateCar6")),  FName(TEXT("SpectateCar7")),
                FName(TEXT("SpectateCar8")),  FName(TEXT("SpectateCar9")),  FName(TEXT("SpectateCar10")), FName(TEXT("SpectateCar11")),
                FName(TEXT("SpectateCar12")), FName(TEXT("SpectateCar13")), FName(TEXT("SpectateCar14")), FName(TEXT("SpectateCar15")),
            };
            for (int32 I = 0; I < DisplayCount; ++I)
            {
                const auto& Row = Rows[StartIdx + I];
                const float RowY = TourHudLayout::LeftRailTopY + TourHudLayout::OrderHeaderH + float(I) * TourHudLayout::OrderRowH;
                const FName HitName = (Row.CarIndex >= 0 && Row.CarIndex < UE_ARRAY_COUNT(SpectateCarHitNames))
                    ? SpectateCarHitNames[Row.CarIndex]
                    : FName(*FString::Printf(TEXT("SpectateCar%d"), Row.CarIndex));
                HudHitTopLeft(HitName, TourHudLayout::LeftRailX, RowY, TourHudLayout::LeftRailW, TourHudLayout::OrderRowH);
            }
        }

        const FTourHudRect Footer = TourHudLayout::ComputeLeftFooterRect(
            HudVis.bShowStandings, bMulti, Rows.Num(), bFooter,
            Car->IsInMenu(), Car->IsSettingsOpen(), Car->bInspect);
        if (Footer.bVisible)
        {
            if (bSpectate)
            {
                HudHitTopLeft("PrevCar", Footer.X, Footer.Y, TourHudLayout::SpectatePrevW, Footer.H);
                if (Car->bAutoDrive)
                {
                    HudHitTopLeft("ExitAutoDrive", Footer.X + TourHudLayout::SpectatePrevW, Footer.Y,
                        TourHudLayout::SpectateExitW, Footer.H);
                }
                HudHitTopLeft("NextCar", Footer.X + TourHudLayout::SpectatePrevW + TourHudLayout::SpectateExitW, Footer.Y,
                    TourHudLayout::SpectateNextW, Footer.H);
            }
            else if (Car->bAutoDrive)
            {
                HudHitTopLeft("ExitAutoDrive", Footer.X, Footer.Y, Footer.W, Footer.H);
            }
        }
        return;
    }
    const bool Home = Car->MenuPage == EPage::Home, Garage = Car->MenuPage == EPage::Vehicle;
    if (Home && Car->bMenuQuitConfirm)
    {
        Hit("QuitConfirmCancel", 546.f, 474.f, 240.f, 52.f);
        Hit("QuitConfirmQuit", 814.f, 474.f, 240.f, 52.f);
        return;
    }

    // Left Slim Vertical Rail (5 top-level entries + bottom System Quit) — always live across Menu pages!
    auto EmitLeftRailHits = [&]()
    {
        static const FName RailHitNames[MenuA2::TopTabCount] = {
            FName(TEXT("Home")),
            FName(TEXT("OpenVehicle")),
            FName(TEXT("OpenTrack")),
            TourAIGrid::TriggerHitBoxName(),
            FName(TEXT("MenuSettings"))
        };
        for (int32 T = 0; T < MenuA2::TopTabCount; ++T)
        {
            const FArea R = LeftRailTabArea(T);
            Hit(RailHitNames[T], R.X, R.Y, R.W, R.H);
        }
        const FArea QR = LeftRailQuitArea();
        Hit("MenuQuit", QR.X, QR.Y, QR.W, QR.H);
    };

    if (Car->IsAILineupOpen())
    {
        EmitLeftRailHits();
        if (Pointer)
        {
            const V P = (V(MX, MY) - Offset) / S;
            TourAIGrid::UpdatePointerHover(*Car, float(P.X), float(P.Y));
            if (PlayerOwner->WasInputKeyJustPressed(EKeys::LeftMouseButton) && P.X >= MenuA2::RailW)
            {
                TourAIGrid::HandlePointerClick(*Car, float(P.X), float(P.Y));
            }
        }
        const int32 VehCount = TourVehicleRegistry::All().Num();
        for (int32 I = 0; I < VehCount; ++I)
        {
            const FTourHudRect R = TourAIGrid::ComputePoolChipRectSlate(I, VehCount);
            if (R.bVisible) AddHitBox(Offset + V(R.X, R.Y) * S, V(R.W, R.H) * S, TourAIGrid::PoolChipHitBoxName(I), true);
        }
        for (int32 A = 0; A < TourAIGrid::ActionCount; ++A)
        {
            const FTourHudRect R = TourAIGrid::ComputeActionButtonRectSlate(TourAIGrid::EAction(A));
            if (R.bVisible) AddHitBox(Offset + V(R.X, R.Y) * S, V(R.W, R.H) * S, TourAIGrid::ActionHitBoxName(TourAIGrid::EAction(A)), true);
        }
        for (int32 I = 0; I < TourMenu::MaxGridCars; ++I)
        {
            const FTourHudRect PrevR = TourAIGrid::ComputeSlotPrevRectSlate(I);
            const FTourHudRect CentR = TourAIGrid::ComputeSlotCenterRectSlate(I);
            const FTourHudRect NextR = TourAIGrid::ComputeSlotNextRectSlate(I);
            if (PrevR.bVisible) AddHitBox(Offset + V(PrevR.X, PrevR.Y) * S, V(PrevR.W, PrevR.H) * S, TourAIGrid::SlotPrevHitBoxName(I), true);
            if (CentR.bVisible) AddHitBox(Offset + V(CentR.X, CentR.Y) * S, V(CentR.W, CentR.H) * S, TourAIGrid::SlotCenterHitBoxName(I), true);
            if (NextR.bVisible) AddHitBox(Offset + V(NextR.X, NextR.Y) * S, V(NextR.W, NextR.H) * S, TourAIGrid::SlotNextHitBoxName(I), true);

            const FTourHudRect PPrevR = TourAIGrid::ComputeSlotPersPrevRectSlate(I);
            const FTourHudRect PCentR = TourAIGrid::ComputeSlotPersCenterRectSlate(I);
            const FTourHudRect PNextR = TourAIGrid::ComputeSlotPersNextRectSlate(I);
            if (PPrevR.bVisible) AddHitBox(Offset + V(PPrevR.X, PPrevR.Y) * S, V(PPrevR.W, PPrevR.H) * S, TourAIGrid::SlotPersPrevHitBoxName(I), true);
            if (PCentR.bVisible) AddHitBox(Offset + V(PCentR.X, PCentR.Y) * S, V(PCentR.W, PCentR.H) * S, TourAIGrid::SlotPersCenterHitBoxName(I), true);
            if (PNextR.bVisible) AddHitBox(Offset + V(PNextR.X, PNextR.Y) * S, V(PNextR.W, PNextR.H) * S, TourAIGrid::SlotPersNextHitBoxName(I), true);
        }
        const FTourHudRect InspPrevR = TourAIGrid::ComputeInspectorPresetPrevRectSlate();
        const FTourHudRect InspNextR = TourAIGrid::ComputeInspectorPresetNextRectSlate();
        const FTourHudRect InspResetR = TourAIGrid::ComputeInspectorResetRectSlate();
        if (InspPrevR.bVisible) AddHitBox(Offset + V(InspPrevR.X, InspPrevR.Y) * S, V(InspPrevR.W, InspPrevR.H) * S, TourAIGrid::InspectorPresetPrevHitBoxName(), true);
        if (InspNextR.bVisible) AddHitBox(Offset + V(InspNextR.X, InspNextR.Y) * S, V(InspNextR.W, InspNextR.H) * S, TourAIGrid::InspectorPresetNextHitBoxName(), true);
        if (InspResetR.bVisible) AddHitBox(Offset + V(InspResetR.X, InspResetR.Y) * S, V(InspResetR.W, InspResetR.H) * S, TourAIGrid::InspectorResetHitBoxName(), true);
        for (int32 A = 0; A < TourAiRadar::AxisCount; ++A)
        {
            const FTourHudRect MinR = TourAIGrid::ComputeInspectorAxisMinusRectSlate(A);
            const FTourHudRect PlsR = TourAIGrid::ComputeInspectorAxisPlusRectSlate(A);
            if (MinR.bVisible) AddHitBox(Offset + V(MinR.X, MinR.Y) * S, V(MinR.W, MinR.H) * S, TourAIGrid::InspectorAxisMinusHitBoxName(A), true);
            if (PlsR.bVisible) AddHitBox(Offset + V(PlsR.X, PlsR.Y) * S, V(PlsR.W, PlsR.H) * S, TourAIGrid::InspectorAxisPlusHitBoxName(A), true);
        }
        return;
    }

    EmitLeftRailHits();
    const bool bNoAi = EffectiveAICount(Car->Menu) == 0;
    const bool bFiniteLaps = UsesFiniteLaps(Car->Menu.RaceMode);
    Hit(Home ? "MenuQuitFooter" : "PageBack", 1405.f, 850.f, 150.f, 36.f);

    if (Home || Garage)
    {
        // Machined flat paint plaques (56x32)
        for (int32 I = 0; I < GetVehicle(Car->Menu).Paints.Num(); ++I)
        {
            const FVector2D Ctr = TourUI::ComputePaintSwatchCenter(Garage, I);
            Hit(FName(*FString::Printf(TEXT("MenuPaint%d"), I)),
                float(Ctr.X) - PaintPlaqueW * 0.5f, float(Ctr.Y) - PaintPlaqueH * 0.5f,
                PaintPlaqueW, PaintPlaqueH);
        }
        // Vehicle < > switchers next to unboxed hero title
        if (Vehicles().Num() > 1)
        {
            const auto& Veh = GetVehicle(Car->Menu);
            const TSharedRef<FSlateFontMeasure> M = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
            const FSlateFontInfo TitleFont = TourLoc::MakeSlateFont(42.f, FName(TEXT("Bold")));
            const float TitleW = FMath::Min(560.f, float(M->Measure(Veh.HeroTitle, TitleFont).X));
            const float SwX = MenuA2::ContentLeftX + FMath::Clamp(TitleW + 20.f, 220.f, 520.f);
            Hit("MenuVehiclePrev", SwX, 140.f, 34.f, 34.f);
            Hit("MenuVehicleNext", SwX + 40.f, 140.f, 34.f, 34.f);
        }
    }

    if (Home)
    {
        Hit("GarageCard", MenuA2::ContentLeftX, 108.f, 320.f, 108.f);
        // Right session column: Circuit preview block + < > track steppers
        Hit("TrackCard", TourMenuSafeFrame::HomeCircuitPreview.X, TourMenuSafeFrame::HomeCircuitPreview.Y, 315.f, TourMenuSafeFrame::HomeCircuitPreview.H);
        if (Tracks().Num() > 1)
        {
            Hit("MenuTrackPrev", 1481.f, 124.f, 34.f, 32.f);
            Hit("MenuTrackNext", 1521.f, 124.f, 34.f, 32.f);
        }
        // 3-segment Session Mode bar
        const float SegW = (TourMenuSafeFrame::HomeRaceModeBar.W - 12.f) / 3.f;
        for (int32 I = 0; I < 3; ++I)
        {
            Hit(FName(*FString::Printf(TEXT("RaceMode%d"), I)),
                TourMenuSafeFrame::HomeRaceModeBar.X + 4.f + float(I) * (SegW + 2.f),
                TourMenuSafeFrame::HomeRaceModeBar.Y, SegW, TourMenuSafeFrame::HomeRaceModeBar.H);
        }
        // 7 compact Session Parameter Rows + Start CTA (shared 1:1 with TourMenuSafeFrame)
        const float StepX = TourMenuSafeFrame::HomeStepperX;
        const float StepHalfW = TourMenuSafeFrame::HomeStepperW * 0.5f;
        const float StepH = TourMenuSafeFrame::HomeStepperH;
        const float StepOffY = TourMenuSafeFrame::HomeStepperOffsetY;
        if (bFiniteLaps)
        {
            const float Y = TourMenuSafeFrame::HomeRowLaps.Y + StepOffY;
            Hit("LessLaps", StepX, Y, StepHalfW, StepH);
            Hit("MoreLaps", StepX + StepHalfW, Y, StepHalfW, StepH);
        }
        {
            const float Y = TourMenuSafeFrame::HomeRowAICount.Y + StepOffY;
            Hit("LessAI", StepX, Y, StepHalfW, StepH);
            Hit("MoreAI", StepX + StepHalfW, Y, StepHalfW, StepH);
        }
        if (!bNoAi)
        {
            const float Y = TourMenuSafeFrame::HomeRowDifficulty.Y + StepOffY;
            Hit("DiffPrev", StepX, Y, StepHalfW, StepH);
            Hit("DiffNext", StepX + StepHalfW, Y, StepHalfW, StepH);
        }
        Hit("HomeAILineupRow",
            TourMenuSafeFrame::HomeRowAILineup.X, TourMenuSafeFrame::HomeRowAILineup.Y,
            TourMenuSafeFrame::HomeRowAILineup.W, TourMenuSafeFrame::HomeRowAILineup.H);
        {
            const float Y = TourMenuSafeFrame::HomeRowTimeOfDay.Y + StepOffY;
            Hit("MenuTimeOfDayPrev", StepX, Y, StepHalfW, StepH);
            Hit("MenuTimeOfDayNext", StepX + StepHalfW, Y, StepHalfW, StepH);
        }
        {
            const float Y = TourMenuSafeFrame::HomeRowWeather.Y + StepOffY;
            Hit("MenuWeatherPrev", StepX, Y, StepHalfW, StepH);
            Hit("MenuWeatherNext", StepX + StepHalfW, Y, StepHalfW, StepH);
        }
        {
            const float Y = TourMenuSafeFrame::HomeRowTireCompound.Y + StepOffY;
            Hit("MenuTireCompoundPrev", StepX, Y, StepHalfW, StepH);
            Hit("MenuTireCompoundNext", StepX + StepHalfW, Y, StepHalfW, StepH);
        }
        Hit("MenuStart",
            TourMenuSafeFrame::HomeStartCta.X, TourMenuSafeFrame::HomeStartCta.Y,
            TourMenuSafeFrame::HomeStartCta.W, TourMenuSafeFrame::HomeStartCta.H);
    }
    else if (Garage)
    {
        const int32 NumVeh = Vehicles().Num();
        for (int32 I = 0; I < NumVeh; ++I)
        {
            const TourUI::FGarageCardRect Card = TourUI::ComputeGarageCardLayout(NumVeh, Car->Menu.Vehicle, I);
            if (!Card.bVisible) continue;
            Hit(FName(*FString::Printf(TEXT("VehicleCard%d"), I)), Card.X, Card.Y, Card.W, Card.H);
        }
        Hit("Confirm", 1315.f, 660.f, 240.f, 54.f);
        if (Car->bMenuDetails)
            Hit("Details", 1401.f, 598.f, 130.f, 32.f);
        else
            Hit("Details", 1344.f, 110.f, 211.f, 38.f);
    }
    else // CIRCUIT
    {
        const int32 NumTracks = Tracks().Num();
        const int32 TrackIdx = WrapIndex(Car->Menu.Track, NumTracks);
        TourMenuSafeFrame::FRect PrevArrowRect, NextArrowRect;
        if (TourMenuSafeFrame::ComputeCircuitTabArrowRects(NumTracks, PrevArrowRect, NextArrowRect))
        {
            Hit("MenuTrackPrev", PrevArrowRect.X, PrevArrowRect.Y, PrevArrowRect.W, PrevArrowRect.H);
            Hit("MenuTrackNext", NextArrowRect.X, NextArrowRect.Y, NextArrowRect.W, NextArrowRect.H);
        }
        for (int32 I = 0; I < NumTracks; ++I)
        {
            const TourMenuSafeFrame::FCircuitTabRect TabR = TourMenuSafeFrame::ComputeCircuitTabRect(NumTracks, TrackIdx, I);
            if (!TabR.bVisible) continue;
            Hit(FName(*FString::Printf(TEXT("TrackTab%d"), I)), TabR.X, TabR.Y, TabR.W, TabR.H);
        }
        Hit("CycleView", MenuA2::ContentLeftX, 774.f, 46.f, 46.f);
        for (int32 I = 0; I < int32(EMapView::Count); ++I)
        {
            Hit(FName(*FString::Printf(TEXT("View%d"), I)), MenuA2::ContentLeftX + 54.f + float(I) * 164.f, 774.f, 158.f, 46.f);
        }
        // Compact bottom-right atmosphere steppers (100% inside BottomSessionDock Y = 732..766)
        {
            const auto& TodR = TourMenuSafeFrame::CircuitTimeOfDayStepper;
            const auto& WxR = TourMenuSafeFrame::CircuitWeatherStepper;
            Hit("MenuTimeOfDayPrev", TodR.X, TodR.Y, TodR.W * 0.5f, TodR.H);
            Hit("MenuTimeOfDayNext", TodR.X + TodR.W * 0.5f, TodR.Y, TodR.W * 0.5f, TodR.H);
            Hit("MenuWeatherPrev", WxR.X, WxR.Y, WxR.W * 0.5f, WxR.H);
            Hit("MenuWeatherNext", WxR.X + WxR.W * 0.5f, WxR.Y, WxR.W * 0.5f, WxR.H);
        }
        Hit("Details", 1179.f, 774.f, 166.f, 46.f);
        if (Car->bMenuDetails)
        {
            const auto& GD = TourMenuSafeFrame::CircuitGuideDrawer;
            Hit("DetailsClose", GD.X + GD.W - 154.f, GD.Y + GD.H - 42.f, 130.f, 30.f);
        }
        Hit("Confirm", 1355.f, 774.f, 200.f, 46.f);
    }
}

bool ATourDisplay::HandleSettingsClick(ATourDriver& Car, APlayerController* PC)
{
    using namespace TourUI;
    using namespace TourSettings;
    float X, Y;
    int W, H;
    PC->GetViewportSize(W, H);
    if (!PC->GetMousePosition(X, Y) || !W || !H) return false;
    const float S = FMath::Min(W / 1600.f, H / 900.f);
    X = (X - W * .5f) / S + 800.f;
    Y = (Y - H * .5f) / S + 450.f;
    const V Pt(X, Y);

    auto& M = Car.SettingsMenu;
    const bool bInMenu = Car.IsInMenu();
    const bool bReadOnly = M.IsReadOnly();
    const bool bIsBindings = M.IsBindingsCategory();
    const FArea WS = SettingsWorkspaceArea(bInMenu);
    const FArea RB = SettingsResetBtnArea(bInMenu);
    const FArea AB = SettingsApplyBtnArea(bInMenu);
    const FArea BackR{WS.X + WS.W - 146.f, 852.f, 146.f, 32.f};

    if (BackR.Contains(Pt)) { Car.CloseSettings(); return false; }
    if (!bReadOnly && RB.Contains(Pt)) { Car.StageResetSettingsDefaults(); return false; }
    if (!bReadOnly && M.bDirty && AB.Contains(Pt)) { Car.SaveAndApplySettings(); return false; }

    // Left Slim Vertical Rail click routing while Settings is open inside Main Menu!
    if (bInMenu && X < MenuA2::RailW)
    {
        for (int32 T = 0; T < MenuA2::TopTabCount; ++T)
        {
            if (LeftRailTabArea(T).Contains(Pt))
            {
                if (T != 4) Car.SwitchMenuHeaderTab(T);
                return false;
            }
        }
        if (LeftRailQuitArea().Contains(Pt))
        {
            Car.CloseSettings();
            Car.FinishMenuPage(true);
            Car.OpenMenuQuitConfirm(false);
            return false;
        }
    }

    // Horizontal 7-Category Tab Bar
    if (Y >= 100.f && Y < 146.f)
    {
        for (int32 I = 0; I < CategoryCount; ++I)
        {
            if (SettingsCategoryTabArea(I, bInMenu).Contains(Pt))
            {
                M.MoveCategory(I - M.Category);
                M.FocusZone = (M.RowCount() > 0 || M.IsBindingsCategory())
                    ? ESettingsFocusZone::Options
                    : ESettingsFocusZone::CategoryBar;
                return false;
            }
        }
        if (X < WS.X + 46.f) { M.MoveCategory(-1); return false; }
        if (X > WS.X + WS.W - 46.f) { M.MoveCategory(1); return false; }
        return false;
    }

    // 06 Bindings internal segmented switchers (Gamepad | Keyboard, Driving | Spectate)
    if (bIsBindings)
    {
        for (int32 SIdx = 0; SIdx < 2; ++SIdx)
        {
            if (SettingsBindingsViewSegArea(SIdx, bInMenu).Contains(Pt))
            {
                M.SetBindingsTab(SIdx == 0 ? TourBindings::EBindingViewTab::Gamepad : TourBindings::EBindingViewTab::Keyboard);
                M.FocusZone = ESettingsFocusZone::Options;
                return false;
            }
        }
        if (M.BindingsTab == TourBindings::EBindingViewTab::Gamepad)
        {
            for (int32 CIdx = 0; CIdx < 2; ++CIdx)
            {
                if (SettingsBindingsContextSegArea(CIdx, bInMenu).Contains(Pt))
                {
                    M.SetBindingsContext(CIdx == 0 ? TourBindings::EBindingPadContext::Driving : TourBindings::EBindingPadContext::Spectate);
                    M.FocusZone = ESettingsFocusZone::Options;
                    return false;
                }
            }
        }
        return false;
    }

    const float ListW = WS.W - 496.f - 28.f;
    if (bReadOnly || X < WS.X || X > WS.X + ListW || Y < 164.f || Y >= 164.f + float(SettingsVisibleRows) * 58.f) return false;
    const int32 Row = FirstRow(M) + int32((Y - 164.f) / 58.f);
    if (Row >= M.RowCount()) return false;
    M.FocusZone = ESettingsFocusZone::Options;
    M.MoveSelection(Row - M.Selection);
    const auto* Def = FindOption(M.SelectedId());
    if (!Def) return false;
    if (Def->Kind == EOptionKind::Toggle)
    {
        const float SegX = WS.X + ListW - 184.f - 14.f;
        if (X >= SegX && X <= SegX + 184.f)
        {
            Car.AdjustSettingsDraft(Def->Id, (X < SegX + 92.f) ? -1 : 1);
            return false;
        }
        return true;
    }
    if (Def->Kind == EOptionKind::Slider && Def->Max > Def->Min)
    {
        const float CtrlX = WS.X + ListW - SettingsSliderTotalW - 14.f;
        const float BarX = CtrlX + SettingsSliderBarOffsetX;
        const float BarW = SettingsSliderBarW;
        const float PlusX = CtrlX + SettingsSliderPlusOffsetX;
        if (X >= CtrlX && X < BarX - 4.f)
        {
            // Clicked [-] stepper button.
            Car.AdjustSettingsDraft(Def->Id, -1);
            return false;
        }
        if (X >= PlusX - 4.f && X <= PlusX + SettingsSliderPlusBtnW + 4.f)
        {
            // Clicked [+] stepper button.
            Car.AdjustSettingsDraft(Def->Id, 1);
            return false;
        }
        if (X >= BarX - 4.f && X <= BarX + BarW + 4.f)
        {
            // Direct click-to-set along slider track: converge via AdjustSettingsDraft to nearest step.
            const double TargetVal = ComputeSliderTargetValueFromClick(X, BarX, BarW, Def->Min, Def->Max);
            double CurVal = NumericValue(M.Draft, Def->Id);
            const int32 Dir = (TargetVal > CurVal) ? 1 : -1;
            for (int32 Iter = 0; Iter < 64; ++Iter)
            {
                const double DistBefore = FMath::Abs(TargetVal - CurVal);
                if (DistBefore <= 1.e-6) break;
                const FTourSettings PrevDraft = M.Draft;
                const bool bWasDirty = M.bDirty;
                if (!Car.AdjustSettingsDraft(Def->Id, Dir))
                {
                    break;
                }
                const double NextVal = NumericValue(M.Draft, Def->Id);
                const double DistAfter = FMath::Abs(TargetVal - NextVal);
                if (DistAfter > DistBefore + 1.e-6)
                {
                    // Overshot: restore closer previous quantized step.
                    M.Draft = PrevDraft;
                    M.bDirty = bWasDirty;
                    break;
                }
                CurVal = NextVal;
                if ((Dir > 0 && CurVal >= TargetVal - 1.e-6) || (Dir < 0 && CurVal <= TargetVal + 1.e-6))
                {
                    break;
                }
            }
            return false;
        }
        return false;
    }
    if (Def->Kind == EOptionKind::Choice)
    {
        const float StepX = WS.X + ListW - 248.f - 14.f;
        if (X >= StepX)
        {
            Car.AdjustSettingsDraft(Def->Id, X < (StepX + 124.f) ? -1 : 1);
            return false;
        }
        return false;
    }
    return true;
}
