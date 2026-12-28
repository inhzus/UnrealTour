#pragma once

#include "CoreMinimal.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/DateTime.h"
#include "Misc/Parse.h"

namespace TourAtmosphere
{
    // Player-selectable time-of-day setting (defaults to Auto using local OS hour on first launch).
    enum class ETourTimeOfDaySetting : uint8
    {
        Auto    = 0, // Auto (Local Time)
        Morning = 1, // Morning
        Noon    = 2, // Noon
        Dusk    = 3, // Dusk
        Count   = 4
    };

    // Deterministic three-state time-of-day consumed by rendering and lighting (no Auto ambiguity).
    enum class ETourResolvedTimeOfDay : uint8
    {
        Morning = 0, // Morning
        Noon    = 1, // Noon
        Dusk    = 2, // Dusk
        Count   = 3
    };

    // Player-selectable weather condition (defaults to Clear on first launch).
    enum class ETourWeather : uint8
    {
        Clear    = 0, // Clear
        Cloudy   = 1, // Cloudy
        Overcast = 2, // Overcast
        Count    = 3
    };

    struct FTourAtmosphereSelection
    {
        ETourTimeOfDaySetting TimeOfDaySetting = ETourTimeOfDaySetting::Auto;
        ETourWeather Weather = ETourWeather::Clear;

        bool operator==(const FTourAtmosphereSelection& O) const
        {
            return TimeOfDaySetting == O.TimeOfDaySetting && Weather == O.Weather;
        }
        bool operator!=(const FTourAtmosphereSelection& O) const { return !(*this == O); }
    };

    struct FTourResolvedAtmosphere
    {
        ETourResolvedTimeOfDay TimeOfDay = ETourResolvedTimeOfDay::Noon;
        ETourWeather Weather = ETourWeather::Clear;
        bool bResolvedFromAuto = true;       // True when resolved from Auto setting
        bool bDeterministicFallback = false; // True when CI/automation fallback forced Noon
        int32 LocalHourUsed = -1;            // 0..23 (-1 when manual or deterministic fallback)

        bool VisualEquals(const FTourResolvedAtmosphere& O) const
        {
            return TimeOfDay == O.TimeOfDay && Weather == O.Weather;
        }
        bool operator==(const FTourResolvedAtmosphere& O) const
        {
            return TimeOfDay == O.TimeOfDay && Weather == O.Weather
                && bResolvedFromAuto == O.bResolvedFromAuto
                && bDeterministicFallback == O.bDeterministicFallback
                && LocalHourUsed == O.LocalHourUsed;
        }
        bool operator!=(const FTourResolvedAtmosphere& O) const { return !(*this == O); }
    };

    // --- Pure deterministic 24-hour local clock -> 3-period mapping ---
    // [05:00 .. 10:59] -> Morning (6h)
    // [11:00 .. 15:59] -> Noon    (5h)
    // [16:00 .. 23:59] & [00:00 .. 04:59] -> Dusk (13h)
    // Out-of-range values (<0 or >23) safely fall back to Noon.
    inline constexpr int32 MorningStartHour = 5;
    inline constexpr int32 NoonStartHour    = 11;
    inline constexpr int32 DuskStartHour    = 16;

    inline ETourResolvedTimeOfDay ResolveLocalHourToTimeOfDay(int32 Hour24)
    {
        if (Hour24 < 0 || Hour24 > 23) return ETourResolvedTimeOfDay::Noon;
        if (Hour24 >= MorningStartHour && Hour24 < NoonStartHour) return ETourResolvedTimeOfDay::Morning;
        if (Hour24 >= NoonStartHour && Hour24 < DuskStartHour)    return ETourResolvedTimeOfDay::Noon;
        return ETourResolvedTimeOfDay::Dusk;
    }

    // Stable lowercase serialization IDs (used by MainMenu.ini and CLI).
    inline const TCHAR* TimeOfDaySettingId(ETourTimeOfDaySetting Setting)
    {
        switch (Setting)
        {
            case ETourTimeOfDaySetting::Morning: return TEXT("morning");
            case ETourTimeOfDaySetting::Noon:    return TEXT("noon");
            case ETourTimeOfDaySetting::Dusk:    return TEXT("dusk");
            case ETourTimeOfDaySetting::Auto:
            default:                             return TEXT("auto");
        }
    }

    inline const TCHAR* ResolvedTimeOfDayId(ETourResolvedTimeOfDay Tod)
    {
        switch (Tod)
        {
            case ETourResolvedTimeOfDay::Morning: return TEXT("morning");
            case ETourResolvedTimeOfDay::Dusk:    return TEXT("dusk");
            case ETourResolvedTimeOfDay::Noon:
            default:                              return TEXT("noon");
        }
    }

    inline const TCHAR* WeatherId(ETourWeather Weather)
    {
        switch (Weather)
        {
            case ETourWeather::Cloudy:   return TEXT("cloudy");
            case ETourWeather::Overcast: return TEXT("overcast");
            case ETourWeather::Clear:
            default:                     return TEXT("clear");
        }
    }

    inline bool ParseTimeOfDaySetting(const FString& Raw, ETourTimeOfDaySetting& Out)
    {
        const FString Clean = Raw.TrimStartAndEnd().ToLower();
        if (Clean == TEXT("auto") || Clean == TEXT("local") || Clean == TEXT("system"))
        { Out = ETourTimeOfDaySetting::Auto; return true; }
        if (Clean == TEXT("morning") || Clean == TEXT("dawn") || Clean == TEXT("am"))
        { Out = ETourTimeOfDaySetting::Morning; return true; }
        if (Clean == TEXT("noon") || Clean == TEXT("midday") || Clean == TEXT("day"))
        { Out = ETourTimeOfDaySetting::Noon; return true; }
        if (Clean == TEXT("dusk") || Clean == TEXT("sunset") || Clean == TEXT("evening"))
        { Out = ETourTimeOfDaySetting::Dusk; return true; }
        return false;
    }

    inline bool ParseWeather(const FString& Raw, ETourWeather& Out)
    {
        const FString Clean = Raw.TrimStartAndEnd().ToLower();
        if (Clean == TEXT("clear") || Clean == TEXT("sunny") || Clean == TEXT("fine"))
        { Out = ETourWeather::Clear; return true; }
        if (Clean == TEXT("cloudy") || Clean == TEXT("partlycloudy") || Clean == TEXT("clouds"))
        { Out = ETourWeather::Cloudy; return true; }
        if (Clean == TEXT("overcast") || Clean == TEXT("gloomy") || Clean == TEXT("stratus"))
        { Out = ETourWeather::Overcast; return true; }
        return false;
    }

    // CI / automation / benchmark determinism guard: keeps Auto pinned to Noon under headless/automated runs.
    inline bool ShouldUseDeterministicAutoFallback(const TCHAR* CmdLine = nullptr)
    {
        if (GIsAutomationTesting || GUsingNullRHI || FApp::IsUnattended()
            || FApp::IsBenchmarking() || FApp::UseFixedTimeStep())
        {
            return true;
        }
        const TCHAR* Args = CmdLine ? CmdLine : FCommandLine::Get();
        if (!Args || !*Args) return false;
        int32 AiLaps = 0;
        FString StrVal;
        return FParse::Param(Args, TEXT("TourAI"))
            || (FParse::Value(Args, TEXT("TourAILaps="), AiLaps) && AiLaps > 0)
            || FParse::Param(Args, TEXT("TourSmoke"))
            || FParse::Param(Args, TEXT("TourProbe"))
            || FParse::Param(Args, TEXT("TourLapTest"))
            || FParse::Param(Args, TEXT("TourPhoto"))
            || FParse::Param(Args, TEXT("TourStraight"))
            || FParse::Param(Args, TEXT("TourStraightTest"))
            || FParse::Param(Args, TEXT("TourSequence"))
            || FParse::Param(Args, TEXT("TourStability"))
            || FParse::Param(Args, TEXT("TourLookShots"))
            || FParse::Param(Args, TEXT("TourMeasure"))
            || FParse::Param(Args, TEXT("TourGroundCheck"))
            || FParse::Param(Args, TEXT("TourC4Replay"))
            || FParse::Param(Args, TEXT("TourManualReplay"))
            || FParse::Param(Args, TEXT("TourKestrel"))
            || FParse::Param(Args, TEXT("TourSettingsShot"))
            || FParse::Param(Args, TEXT("TourMenuCapture"))
            || FParse::Param(Args, TEXT("TourCircuitPhotos"))
            || FParse::Param(Args, TEXT("RenderOffscreen"))
            || (FParse::Value(Args, TEXT("TourMenuShot="), StrVal, false) && !StrVal.IsEmpty())
            || (FParse::Value(Args, TEXT("TourMenuBench="), StrVal, false) && !StrVal.IsEmpty())
            || (FParse::Value(Args, TEXT("TourTaillightAudit="), StrVal, false) && !StrVal.IsEmpty())
            || (FParse::Value(Args, TEXT("TourGantryShot="), StrVal, false) && !StrVal.IsEmpty())
            || (FParse::Value(Args, TEXT("TourPhysicsDebugShot="), StrVal, false) && !StrVal.IsEmpty());
    }

    // Pure resolver (unit tests inject LocalHour24 and bDeterministicAuto directly).
    inline FTourResolvedAtmosphere ResolveAtmosphere(
        const FTourAtmosphereSelection& Selection,
        int32 LocalHour24,
        bool bDeterministicAuto,
        int32 MockHourOverride = -1)
    {
        FTourResolvedAtmosphere Out;
        Out.Weather = Selection.Weather;
        if (Selection.TimeOfDaySetting == ETourTimeOfDaySetting::Auto)
        {
            Out.bResolvedFromAuto = true;
            if (MockHourOverride >= 0 && MockHourOverride <= 23)
            {
                Out.TimeOfDay = ResolveLocalHourToTimeOfDay(MockHourOverride);
                Out.bDeterministicFallback = false;
                Out.LocalHourUsed = MockHourOverride;
            }
            else if (bDeterministicAuto)
            {
                Out.TimeOfDay = ETourResolvedTimeOfDay::Noon;
                Out.bDeterministicFallback = true;
                Out.LocalHourUsed = -1;
            }
            else
            {
                const int32 SafeHour = FMath::Clamp(LocalHour24, 0, 23);
                Out.TimeOfDay = ResolveLocalHourToTimeOfDay(SafeHour);
                Out.bDeterministicFallback = false;
                Out.LocalHourUsed = SafeHour;
            }
            return Out;
        }

        Out.bResolvedFromAuto = false;
        Out.bDeterministicFallback = false;
        Out.LocalHourUsed = -1;
        switch (Selection.TimeOfDaySetting)
        {
            case ETourTimeOfDaySetting::Morning: Out.TimeOfDay = ETourResolvedTimeOfDay::Morning; break;
            case ETourTimeOfDaySetting::Dusk:    Out.TimeOfDay = ETourResolvedTimeOfDay::Dusk;    break;
            case ETourTimeOfDaySetting::Noon:
            default:                             Out.TimeOfDay = ETourResolvedTimeOfDay::Noon;    break;
        }
        return Out;
    }

    // Runtime entry point: samples local OS clock while respecting -TourMockLocalHour=<0..23> and determinism guard.
    inline FTourResolvedAtmosphere ResolveAtmosphereNow(
        const FTourAtmosphereSelection& Selection,
        const TCHAR* CmdLine = nullptr)
    {
        const TCHAR* Args = CmdLine ? CmdLine : FCommandLine::Get();
        int32 MockHour = -1;
        if (Args && *Args)
        {
            int32 ParsedHour = -1;
            if (FParse::Value(Args, TEXT("TourMockLocalHour="), ParsedHour) && ParsedHour >= 0 && ParsedHour <= 23)
            {
                MockHour = ParsedHour;
            }
        }
        const bool bDet = ShouldUseDeterministicAutoFallback(Args);
        const int32 WallHour = (MockHour >= 0 || bDet) ? 12 : FDateTime::Now().GetHour();
        return ResolveAtmosphere(Selection, WallHour, bDet, MockHour);
    }
}

using ETourTimeOfDaySetting  = TourAtmosphere::ETourTimeOfDaySetting;
using ETourResolvedTimeOfDay = TourAtmosphere::ETourResolvedTimeOfDay;
using ETourWeather           = TourAtmosphere::ETourWeather;
