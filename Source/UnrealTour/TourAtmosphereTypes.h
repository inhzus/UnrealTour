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
    // Preserves 0=Clear, 1=Cloudy, 2=Overcast verbatim for backward compatibility.
    enum class ETourWeather : uint8
    {
        Clear     = 0, // Clear (dry)
        Cloudy    = 1, // Cloudy (dry)
        Overcast  = 2, // Overcast (dry)
        LightRain = 3, // Light Rain (static rain)
        HeavyRain = 4, // Heavy Rain (static downpour)
        DryToRain = 5, // Dynamic: Dry start -> Rain
        RainToDry = 6, // Dynamic: Wet start -> Drying / Dynamic Dry Line
        Dynamic   = 7, // Dynamic: deterministic seeded multi-phase weather
        Count     = 8
    };

    // Deterministic instantaneous static weather state (no Dynamic ambiguity; preserves 36-recipe tests).
    enum class ETourResolvedWeatherState : uint8
    {
        Clear     = 0,
        Cloudy    = 1,
        Overcast  = 2,
        LightRain = 3,
        HeavyRain = 4,
        Count     = 5
    };

    // Dynamic weather progression direction (consumed by HUD forecast arrow & weather subsystem).
    enum class ETourWeatherTrend : uint8
    {
        Steady    = 0,
        Clearing  = 1,
        Worsening = 2
    };

    // Discrete track surface wetness classification (consumed by HUD & telemetry).
    enum class ETourTrackWetnessTier : uint8
    {
        Dry    = 0,
        Damp   = 1,
        Wet    = 2,
        Soaked = 3
    };

    // Player/menu tire compound selection (decoupled from binary bWetMode).
    enum class ETourTireCompoundSetting : uint8
    {
        Auto  = 0, // Automatically matches starting weather (Slick for dry/DryToRain, Wet for rain/RainToDry)
        Slick = 1, // Force Dry Slick (Pirelli DHF on GT3; Road Sport on SU7)
        Wet   = 2, // Force Full Wet (Pirelli WHB on GT3; Road Sport on SU7)
        Count = 3
    };

    // Session-active resolved tire compound (fixed at race start; exposed read-only to Physics/AI/HUD).
    enum class ETourTireCompound : uint8
    {
        Slick = 0,
        Wet   = 1,
        Count = 2
    };

    // Dynamic weather progression speed multiplier (-TourWeatherRate=auto|1x|2x|4x).
    enum class ETourWeatherRate : uint8
    {
        Auto   = 0, // Scales smoothly to session lap count (3-lap races experience full transitions)
        Rate1x = 1,
        Rate2x = 2,
        Rate4x = 3,
        Count  = 4
    };

    // Default deterministic weather RNG seed (used by CI & default Dynamic sessions).
    inline constexpr uint32 DefaultWeatherSeed = 1u;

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
        // Visuals 3.0 Wave 1: Optional continuous solar arc override (e.g. Golden Hour 5 deg, Twilight 1 deg)
        bool bUseCustomSolarArc = false;
        float SolarElevationDeg = 48.0f;     // deg above horizon [-4..85]
        float SolarAzimuthDeg = -46.0f;      // deg world yaw [-180..180]

        bool VisualEquals(const FTourResolvedAtmosphere& O) const
        {
            return TimeOfDay == O.TimeOfDay && Weather == O.Weather
                && bUseCustomSolarArc == O.bUseCustomSolarArc
                && (!bUseCustomSolarArc
                    || (FMath::IsNearlyEqual(SolarElevationDeg, O.SolarElevationDeg, 1.e-2f)
                        && FMath::IsNearlyEqual(SolarAzimuthDeg, O.SolarAzimuthDeg, 1.e-2f)));
        }
        bool operator==(const FTourResolvedAtmosphere& O) const
        {
            return TimeOfDay == O.TimeOfDay && Weather == O.Weather
                && bResolvedFromAuto == O.bResolvedFromAuto
                && bDeterministicFallback == O.bDeterministicFallback
                && LocalHourUsed == O.LocalHourUsed
                && bUseCustomSolarArc == O.bUseCustomSolarArc
                && (!bUseCustomSolarArc
                    || (FMath::IsNearlyEqual(SolarElevationDeg, O.SolarElevationDeg, 1.e-2f)
                        && FMath::IsNearlyEqual(SolarAzimuthDeg, O.SolarAzimuthDeg, 1.e-2f)));
        }
        bool operator!=(const FTourResolvedAtmosphere& O) const { return !(*this == O); }
    };

    // Unified CLI atmosphere/weather/tire override payload shared by TourMenuModel and TourMode.cpp.
    struct FTourAtmosphereCliOverrides
    {
        bool bHasTimeOfDay     = false;
        bool bHasWeather       = false;
        bool bHasTireCompound  = false;
        bool bHasWeatherRate   = false;
        bool bHasWeatherSeed   = false;
        bool bHasMockLocalHour = false;
        bool bHasSolarElevation = false;
        bool bHasSolarAzimuth   = false;
        bool bHasSolarDrift     = false;

        ETourTimeOfDaySetting    TimeOfDay     = ETourTimeOfDaySetting::Auto;
        ETourWeather             Weather       = ETourWeather::Clear;
        ETourTireCompoundSetting TireCompound  = ETourTireCompoundSetting::Auto;
        ETourWeatherRate         WeatherRate   = ETourWeatherRate::Auto;
        uint32                   WeatherSeed   = DefaultWeatherSeed;
        int32                    MockLocalHour = -1;
        float                    SolarElevationDeg = 48.0f;
        float                    SolarAzimuthDeg   = -46.0f;
        float                    SolarDriftDegPerMin = 0.0f; // Visuals 3.2B: opt-in continuous daylight-to-dusk race drift (0 = OFF)
    };

    // Visuals 3.2B: Optional continuous daylight-to-dusk race solar-arc drift constants & pure solver.
    // Default OFF (0 deg/min) so all deterministic tests, benchmarks, and RenderStability are untouched.
    inline constexpr float DefaultOptInSolarDriftDegPerMin = 1.8f; // deg/min (~10.8 deg over 6-min 3-lap race)
    inline constexpr float MaxSolarDriftDegPerMin          = 24.0f; // deg/min upper clamp
    inline constexpr float MinSolarDriftElevationDeg       = 4.0f;  // deg warm golden-dusk floor (never pitch-black night)

    inline void EvaluateSolarArcDrift(
        float BaseElevationDeg,
        float BaseAzimuthDeg,
        float ElapsedRaceSeconds,
        float DriftDegPerMin,
        float& OutElevationDeg,
        float& OutAzimuthDeg)
    {
        const float SafeBaseElev = FMath::IsFinite(BaseElevationDeg) ? FMath::Clamp(BaseElevationDeg, -4.0f, 85.0f) : 48.0f;
        const float SafeBaseAz   = FMath::IsFinite(BaseAzimuthDeg) ? FMath::UnwindDegrees(BaseAzimuthDeg) : -46.0f;
        if (!FMath::IsFinite(DriftDegPerMin) || DriftDegPerMin <= 1.e-4f
            || !FMath::IsFinite(ElapsedRaceSeconds) || ElapsedRaceSeconds <= 0.0f)
        {
            OutElevationDeg = SafeBaseElev;
            OutAzimuthDeg   = SafeBaseAz;
            return;
        }
        const float ClampedRate = FMath::Clamp(DriftDegPerMin, 0.0f, MaxSolarDriftDegPerMin);
        const float RawDropDeg  = (ElapsedRaceSeconds / 60.0f) * ClampedRate;
        const float FloorElev   = FMath::Min(SafeBaseElev, MinSolarDriftElevationDeg);
        OutElevationDeg         = FMath::Max(FloorElev, SafeBaseElev - RawDropDeg);
        const float ActualDrop  = FMath::Max(0.0f, SafeBaseElev - OutElevationDeg);
        // Sweep azimuth gently westward as the sun descends toward golden dusk.
        OutAzimuthDeg           = FMath::UnwindDegrees(SafeBaseAz - ActualDrop * 1.55f);
    }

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

    inline bool IsDynamicWeatherPreset(ETourWeather Weather)
    {
        return Weather == ETourWeather::DryToRain
            || Weather == ETourWeather::RainToDry
            || Weather == ETourWeather::Dynamic;
    }

    inline bool IsRainWeatherState(ETourResolvedWeatherState State)
    {
        return State == ETourResolvedWeatherState::LightRain
            || State == ETourResolvedWeatherState::HeavyRain;
    }

    // Deterministic initial static weather state for any preset & seed (t = 0).
    inline ETourResolvedWeatherState ResolveInitialWeatherState(
        ETourWeather Preset, uint32 WeatherSeed = DefaultWeatherSeed)
    {
        switch (Preset)
        {
            case ETourWeather::Clear:     return ETourResolvedWeatherState::Clear;
            case ETourWeather::Cloudy:    return ETourResolvedWeatherState::Cloudy;
            case ETourWeather::Overcast:  return ETourResolvedWeatherState::Overcast;
            case ETourWeather::LightRain: return ETourResolvedWeatherState::LightRain;
            case ETourWeather::HeavyRain: return ETourResolvedWeatherState::HeavyRain;
            case ETourWeather::DryToRain: return ETourResolvedWeatherState::Cloudy;
            case ETourWeather::RainToDry: return ETourResolvedWeatherState::LightRain;
            case ETourWeather::Dynamic:
            {
                // Deterministic splitmix-style hash of WeatherSeed -> starting state.
                // Seed == 1 maps deterministically to Cloudy (dry start -> dynamic shower).
                const uint32 SafeSeed = (WeatherSeed == 0u) ? DefaultWeatherSeed : WeatherSeed;
                if (SafeSeed == DefaultWeatherSeed)
                {
                    return ETourResolvedWeatherState::Cloudy;
                }
                const uint32 Mix = (SafeSeed * 2654435761u) ^ (SafeSeed >> 16);
                static constexpr ETourResolvedWeatherState States[4] = {
                    ETourResolvedWeatherState::Clear,
                    ETourResolvedWeatherState::Cloudy,
                    ETourResolvedWeatherState::Overcast,
                    ETourResolvedWeatherState::LightRain
                };
                return States[Mix & 3u];
            }
            default:
                return ETourResolvedWeatherState::Clear;
        }
    }

    // Deterministic starting tire compound resolution (Auto + Clear -> Slick).
    inline ETourTireCompound ResolveStartingTireCompound(
        ETourTireCompoundSetting Setting,
        ETourWeather Preset,
        ETourResolvedWeatherState InitialResolved)
    {
        if (Setting == ETourTireCompoundSetting::Slick) return ETourTireCompound::Slick;
        if (Setting == ETourTireCompoundSetting::Wet)   return ETourTireCompound::Wet;
        switch (Preset)
        {
            case ETourWeather::LightRain:
            case ETourWeather::HeavyRain:
            case ETourWeather::RainToDry:
                return ETourTireCompound::Wet;
            case ETourWeather::Dynamic:
                return IsRainWeatherState(InitialResolved)
                    ? ETourTireCompound::Wet
                    : ETourTireCompound::Slick;
            case ETourWeather::Clear:
            case ETourWeather::Cloudy:
            case ETourWeather::Overcast:
            case ETourWeather::DryToRain:
            default:
                return ETourTireCompound::Slick;
        }
    }

    inline ETourTrackWetnessTier ClassifyTrackWetness(float TrackWetness01, float WaterDepthMm)
    {
        const float SafeWet   = FMath::IsFinite(TrackWetness01) ? TrackWetness01 : 0.f;
        const float SafeDepth = FMath::IsFinite(WaterDepthMm)   ? WaterDepthMm   : 0.f;
        if (SafeDepth >= 2.0f || SafeWet >= 0.85f) return ETourTrackWetnessTier::Soaked;
        if (SafeDepth >= 0.35f || SafeWet >= 0.35f) return ETourTrackWetnessTier::Wet;
        if (SafeDepth >= 0.05f || SafeWet >= 0.05f) return ETourTrackWetnessTier::Damp;
        return ETourTrackWetnessTier::Dry;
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
            case ETourWeather::Cloudy:    return TEXT("cloudy");
            case ETourWeather::Overcast:  return TEXT("overcast");
            case ETourWeather::LightRain: return TEXT("light-rain");
            case ETourWeather::HeavyRain: return TEXT("heavy-rain");
            case ETourWeather::DryToRain: return TEXT("dry-to-rain");
            case ETourWeather::RainToDry: return TEXT("rain-to-dry");
            case ETourWeather::Dynamic:   return TEXT("dynamic");
            case ETourWeather::Clear:
            default:                      return TEXT("clear");
        }
    }

    inline const TCHAR* ResolvedWeatherStateId(ETourResolvedWeatherState State)
    {
        switch (State)
        {
            case ETourResolvedWeatherState::Cloudy:    return TEXT("cloudy");
            case ETourResolvedWeatherState::Overcast:  return TEXT("overcast");
            case ETourResolvedWeatherState::LightRain: return TEXT("light-rain");
            case ETourResolvedWeatherState::HeavyRain: return TEXT("heavy-rain");
            case ETourResolvedWeatherState::Clear:
            default:                                   return TEXT("clear");
        }
    }

    inline const TCHAR* TireCompoundSettingId(ETourTireCompoundSetting Setting)
    {
        switch (Setting)
        {
            case ETourTireCompoundSetting::Slick: return TEXT("slick");
            case ETourTireCompoundSetting::Wet:   return TEXT("wet");
            case ETourTireCompoundSetting::Auto:
            default:                              return TEXT("auto");
        }
    }

    inline const TCHAR* TireCompoundId(ETourTireCompound Compound)
    {
        return (Compound == ETourTireCompound::Wet) ? TEXT("wet") : TEXT("slick");
    }

    inline const TCHAR* WeatherRateId(ETourWeatherRate Rate)
    {
        switch (Rate)
        {
            case ETourWeatherRate::Rate1x: return TEXT("1x");
            case ETourWeatherRate::Rate2x: return TEXT("2x");
            case ETourWeatherRate::Rate4x: return TEXT("4x");
            case ETourWeatherRate::Auto:
            default:                       return TEXT("auto");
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
        if (Clean == TEXT("light-rain") || Clean == TEXT("lightrain") || Clean == TEXT("light_rain")
            || Clean == TEXT("drizzle") || Clean == TEXT("rain"))
        { Out = ETourWeather::LightRain; return true; }
        if (Clean == TEXT("heavy-rain") || Clean == TEXT("heavyrain") || Clean == TEXT("heavy_rain")
            || Clean == TEXT("downpour") || Clean == TEXT("storm"))
        { Out = ETourWeather::HeavyRain; return true; }
        if (Clean == TEXT("dry-to-rain") || Clean == TEXT("drytorain") || Clean == TEXT("dry_to_rain"))
        { Out = ETourWeather::DryToRain; return true; }
        if (Clean == TEXT("rain-to-dry") || Clean == TEXT("raintodry") || Clean == TEXT("rain_to_dry")
            || Clean == TEXT("drying"))
        { Out = ETourWeather::RainToDry; return true; }
        if (Clean == TEXT("dynamic") || Clean == TEXT("variable"))
        { Out = ETourWeather::Dynamic; return true; }
        return false;
    }

    inline bool ParseTireCompoundSetting(const FString& Raw, ETourTireCompoundSetting& Out)
    {
        const FString Clean = Raw.TrimStartAndEnd().ToLower();
        if (Clean == TEXT("auto") || Clean == TEXT("default"))
        { Out = ETourTireCompoundSetting::Auto; return true; }
        if (Clean == TEXT("slick") || Clean == TEXT("dry") || Clean == TEXT("dhf") || Clean == TEXT("dhe"))
        { Out = ETourTireCompoundSetting::Slick; return true; }
        if (Clean == TEXT("wet") || Clean == TEXT("rain") || Clean == TEXT("whb")
            || Clean == TEXT("full-wet") || Clean == TEXT("fullwet"))
        { Out = ETourTireCompoundSetting::Wet; return true; }
        return false;
    }

    inline bool ParseWeatherRate(const FString& Raw, ETourWeatherRate& Out)
    {
        const FString Clean = Raw.TrimStartAndEnd().ToLower();
        if (Clean == TEXT("auto"))
        { Out = ETourWeatherRate::Auto; return true; }
        if (Clean == TEXT("1x") || Clean == TEXT("1") || Clean == TEXT("normal"))
        { Out = ETourWeatherRate::Rate1x; return true; }
        if (Clean == TEXT("2x") || Clean == TEXT("2") || Clean == TEXT("fast"))
        { Out = ETourWeatherRate::Rate2x; return true; }
        if (Clean == TEXT("4x") || Clean == TEXT("4") || Clean == TEXT("rapid"))
        { Out = ETourWeatherRate::Rate4x; return true; }
        return false;
    }

    // Unified single-source CLI override parser shared by TourMenuModel and TourMode.cpp.
    inline FTourAtmosphereCliOverrides ParseAtmosphereCliOverrides(const TCHAR* CmdLine = nullptr)
    {
        FTourAtmosphereCliOverrides Out;
        const TCHAR* Args = CmdLine ? CmdLine : FCommandLine::Get();
        if (!Args || !*Args) return Out;

        FString StrVal;
        if (FParse::Value(Args, TEXT("TourTimeOfDay="), StrVal))
        {
            ETourTimeOfDaySetting Parsed = ETourTimeOfDaySetting::Auto;
            if (ParseTimeOfDaySetting(StrVal, Parsed))
            {
                Out.bHasTimeOfDay = true;
                Out.TimeOfDay = Parsed;
            }
        }
        if (FParse::Value(Args, TEXT("TourWeather="), StrVal))
        {
            ETourWeather Parsed = ETourWeather::Clear;
            if (ParseWeather(StrVal, Parsed))
            {
                Out.bHasWeather = true;
                Out.Weather = Parsed;
            }
        }
        if (FParse::Value(Args, TEXT("TourTireCompound="), StrVal))
        {
            ETourTireCompoundSetting Parsed = ETourTireCompoundSetting::Auto;
            if (ParseTireCompoundSetting(StrVal, Parsed))
            {
                Out.bHasTireCompound = true;
                Out.TireCompound = Parsed;
            }
        }
        if (FParse::Value(Args, TEXT("TourWeatherRate="), StrVal))
        {
            ETourWeatherRate Parsed = ETourWeatherRate::Auto;
            if (ParseWeatherRate(StrVal, Parsed))
            {
                Out.bHasWeatherRate = true;
                Out.WeatherRate = Parsed;
            }
        }
        uint32 ParsedSeed = 0u;
        if (FParse::Value(Args, TEXT("TourWeatherSeed="), ParsedSeed))
        {
            Out.bHasWeatherSeed = true;
            Out.WeatherSeed = (ParsedSeed == 0u) ? DefaultWeatherSeed : ParsedSeed;
        }
        int32 ParsedHour = -1;
        if (FParse::Value(Args, TEXT("TourMockLocalHour="), ParsedHour) && ParsedHour >= 0 && ParsedHour <= 23)
        {
            Out.bHasMockLocalHour = true;
            Out.MockLocalHour = ParsedHour;
        }
        float ParsedElev = 0.0f;
        if (FParse::Value(Args, TEXT("TourSunElevation="), ParsedElev) && FMath::IsFinite(ParsedElev))
        {
            Out.bHasSolarElevation = true;
            Out.SolarElevationDeg = FMath::Clamp(ParsedElev, -4.0f, 85.0f);
        }
        float ParsedAz = 0.0f;
        if (FParse::Value(Args, TEXT("TourSunAzimuth="), ParsedAz) && FMath::IsFinite(ParsedAz))
        {
            Out.bHasSolarAzimuth = true;
            Out.SolarAzimuthDeg = FMath::UnwindDegrees(ParsedAz);
        }
        float ParsedDrift = 0.0f;
        if (FParse::Value(Args, TEXT("TourSolarDrift="), ParsedDrift) && FMath::IsFinite(ParsedDrift))
        {
            Out.bHasSolarDrift = true;
            Out.SolarDriftDegPerMin = FMath::Clamp(ParsedDrift, 0.0f, MaxSolarDriftDegPerMin);
        }
        else if (FParse::Param(Args, TEXT("TourSolarDrift")))
        {
            Out.bHasSolarDrift = true;
            Out.SolarDriftDegPerMin = DefaultOptInSolarDriftDegPerMin;
        }
        return Out;
    }

    // CI / automation / benchmark determinism guard: keeps Auto + Clear pinned to Noon + Clear + Slick
    // and WeatherSeed = 1 under headless/automated runs.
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

    // Runtime entry point: samples local OS clock while respecting -TourMockLocalHour=<0..23>,
    // -TourSunElevation=<deg>, -TourSunAzimuth=<deg>, and determinism guard.
    inline FTourResolvedAtmosphere ResolveAtmosphereNow(
        const FTourAtmosphereSelection& Selection,
        const TCHAR* CmdLine = nullptr)
    {
        const TCHAR* Args = CmdLine ? CmdLine : FCommandLine::Get();
        const FTourAtmosphereCliOverrides Cli = ParseAtmosphereCliOverrides(Args);
        const int32 MockHour = Cli.bHasMockLocalHour ? Cli.MockLocalHour : -1;
        const bool bDet = ShouldUseDeterministicAutoFallback(Args);
        const int32 WallHour = (MockHour >= 0 || bDet) ? 12 : FDateTime::Now().GetHour();
        FTourResolvedAtmosphere Resolved = ResolveAtmosphere(Selection, WallHour, bDet, MockHour);
        if (Cli.bHasSolarElevation || Cli.bHasSolarAzimuth)
        {
            Resolved.bUseCustomSolarArc = true;
            Resolved.SolarElevationDeg = Cli.bHasSolarElevation
                ? Cli.SolarElevationDeg
                : (Resolved.TimeOfDay == ETourResolvedTimeOfDay::Dusk ? 9.5f
                   : (Resolved.TimeOfDay == ETourResolvedTimeOfDay::Morning ? 16.0f : 48.0f));
            Resolved.SolarAzimuthDeg = Cli.bHasSolarAzimuth
                ? Cli.SolarAzimuthDeg
                : (Resolved.TimeOfDay == ETourResolvedTimeOfDay::Dusk ? -126.0f
                   : (Resolved.TimeOfDay == ETourResolvedTimeOfDay::Morning ? 64.0f : -46.0f));
        }
        return Resolved;
    }
}

using ETourTimeOfDaySetting    = TourAtmosphere::ETourTimeOfDaySetting;
using ETourResolvedTimeOfDay   = TourAtmosphere::ETourResolvedTimeOfDay;
using ETourWeather             = TourAtmosphere::ETourWeather;
using ETourResolvedWeatherState = TourAtmosphere::ETourResolvedWeatherState;
using ETourWeatherTrend        = TourAtmosphere::ETourWeatherTrend;
using ETourTrackWetnessTier    = TourAtmosphere::ETourTrackWetnessTier;
using ETourTireCompoundSetting = TourAtmosphere::ETourTireCompoundSetting;
using ETourTireCompound        = TourAtmosphere::ETourTireCompound;
using ETourWeatherRate         = TourAtmosphere::ETourWeatherRate;
