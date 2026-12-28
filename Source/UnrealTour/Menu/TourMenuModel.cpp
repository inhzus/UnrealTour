#include "TourMenuModel.h"
#include "TourLocalization.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "../Track/CircuitLayout.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include "../Vehicle/TourVehicleRegistry.h"

namespace TourMenu
{
    namespace
    {
        const TCHAR* SectionMenu = TEXT("MainMenu");
        const TCHAR* SectionSettings = TEXT("Settings");

        bool SameId(const FString& A, const TCHAR* B)
        {
            return A.Equals(B, ESearchCase::IgnoreCase);
        }

        int32 FindId(const TArray<FString>& Ids, const FString& Wanted)
        {
            if (Wanted.IsEmpty()) return INDEX_NONE;
            for (int32 I = 0; I < Ids.Num(); ++I)
                if (Ids[I].Equals(Wanted, ESearchCase::IgnoreCase)) return I;
            return INDEX_NONE;
        }

        FString ReadValue(const FConfigFile& File, const TCHAR* Section, const TCHAR* Key)
        {
            FString Value;
            if (File.GetString(Section, Key, Value)) Value.TrimStartAndEndInline();
            return Value;
        }

        void ComputeSurveyMetrics(const TourCircuit::FTourCircuitSurvey& Survey,
            double& OutLengthM, int32& OutMinWidthCm, int32& OutMaxWidthCm)
        {
            double LengthCm = 0.;
            int32 MinW = MAX_int32, MaxW = 0;
            const int32 N = Survey.Line.Num();
            for (int32 I = 0; I < N; ++I)
            {
                LengthCm += FVector::Dist2D(Survey.At(I), Survey.At(I + 1));
                const int32 W = int32(FMath::RoundToDouble(Survey.Width(I)));
                MinW = FMath::Min(MinW, W);
                MaxW = FMath::Max(MaxW, W);
            }
            OutLengthM = LengthCm * 0.01;
            OutMinWidthCm = MinW == MAX_int32 ? 0 : MinW;
            OutMaxWidthCm = MaxW;
        }

        TArray<FVehicleEntry> BuildVehicles()
        {
            using namespace TourUltra;
            TArray<FVehicleEntry> Out;
            for (const TourVehicleRegistry::FVehicleEntry& Reg : TourVehicleRegistry::All())
            {
                FVehicleEntry Entry;
                Entry.Id = Reg.MenuId;
                Entry.RegistryId = Reg.Id;
                Entry.Brand = Reg.Brand;
                Entry.BannerTag = Reg.BannerTag;
                Entry.HeroTitle = Reg.HeroTitle;
                Entry.Name = Reg.DisplayName;
                Entry.Category = Reg.Category;
                Entry.Drivetrain = Reg.DrivetrainLabel;
                Entry.PhysicsModel = Reg.PhysicsLabel;
                Entry.Finish = Reg.Finish;
                Entry.CreditLine = Reg.CreditLine;
                Entry.VehicleClass = Reg.VehicleClass;
                Entry.bCombustion = Reg.IsGt3Class();
                Entry.LengthM = Reg.LengthM;
                Entry.WidthM = Reg.WidthM;
                Entry.HeightM = Reg.HeightM;
                Entry.WheelbaseM = Reg.DisplayWheelbaseM > 0. ? Reg.DisplayWheelbaseM : Reg.WheelbaseM;
                Entry.MassKg = Reg.DisplayMassKg > 0. ? Reg.DisplayMassKg : Reg.MassKg;
                Entry.ZeroTo100S = Reg.DisplayZeroTo100S;
                Entry.TopSpeedKph = Reg.DisplayTopSpeedKph;

                if (!Reg.IsGt3Class())
                {
                    Entry.MotorCount = 3;
                    Entry.RatedPowerKw = FSpec::RatedW * 0.001;
                    Entry.PeakPowerKw = FSpec::PeakW * 0.001;
                    Entry.MotorPowerKw = (FrontMotor.PeakW + 2. * RearMotor.PeakW) * 0.001;
                    Entry.TorqueNm = FrontMotor.StallNm + 2. * RearMotor.StallNm;
                    Entry.BatteryKwh = FSpec::UsableJ / 3600000.;
                    Entry.InitialSoc = 0.96;
                }
                else
                {
                    Entry.MotorCount = 0;
                    Entry.PeakPowerKw = Reg.DisplayPeakPowerKw > 0. ? Reg.DisplayPeakPowerKw : (Reg.PeakPowerW * 0.001);
                    Entry.RatedPowerKw = Entry.PeakPowerKw;
                    Entry.MotorPowerKw = 0.;
                    Entry.TorqueNm = Reg.DisplayTorqueNm > 0. ? Reg.DisplayTorqueNm : Reg.PeakTorqueNm;
                    Entry.BatteryKwh = 0.;
                    Entry.InitialSoc = 0.;
                }

                Entry.Paints.Reserve(Reg.Paints.Num());
                for (const TourVehicleRegistry::FVehiclePaintDescriptor& Paint : Reg.Paints)
                {
                    FPaintVariant V;
                    V.Id = Paint.Id;
                    V.Name = Paint.Name;
                    V.NameZh = Paint.NameZh ? FString(Paint.NameZh) : FString();
                    V.Kind = Paint.Kind;
                    V.Color = Paint.Color;
                    V.AccentColor = Paint.AccentColor;
                    V.Metallic = Paint.Metallic;
                    V.Roughness = Paint.Roughness;
                    V.Coat = Paint.Coat;
                    V.CoatRoughness = Paint.CoatRoughness;
                    V.FlakeStrength = Paint.FlakeStrength;
                    V.bShowStripe = Paint.bShowStripe;
                    V.bUniqueOnGrid = Paint.bUniqueOnGrid;
                    V.HueBucket = Paint.HueBucket;
                    V.BodyBaseColorPath = Paint.BodyBaseColorPath ? FString(Paint.BodyBaseColorPath) : FString();
                    V.GlassBaseColorPath = Paint.GlassBaseColorPath ? FString(Paint.GlassBaseColorPath) : FString();
                    V.CaliperColor = Paint.CaliperColor;
                    Entry.Paints.Add(MoveTemp(V));
                }
                Out.Add(MoveTemp(Entry));
            }
            return Out;
        }

        TArray<FTrackEntry> BuildTracks()
        {
            TArray<FTrackEntry> Out;
            for (const TourTrackRegistry::FTourTrackDescriptor* Desc : TourTrackRegistry::MenuTracks())
            {
                if (!Desc) continue;
                const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
                    TourTrackRegistry::GetSurvey(Desc->CircuitId);
                double LengthM = 0.;
                int32 MinHalfCm = 0, MaxHalfCm = 0;
                ComputeSurveyMetrics(*Survey, LengthM, MinHalfCm, MaxHalfCm);

                FTrackEntry Entry;
                Entry.CircuitId = Desc->CircuitId;
                Entry.Id = Desc->TrackId.ToString();
                Entry.Name = Desc->DisplayName;
                Entry.CountryTag = Desc->CountryTag;
                Entry.Direction = Desc->Direction;
                Entry.Region = Desc->Region;
                Entry.LayoutName = Desc->LayoutName;
                Entry.LayoutTag = Desc->LayoutTag;
                Entry.Description = Desc->Description;
                Entry.LayoutSource = Desc->LayoutSource;
                const double SurveyReliefM = (Survey->MaxZCm - Survey->MinZCm) * 0.01;
                Entry.LengthM = LengthM > 1. ? LengthM : Desc->LengthM;
                Entry.FiaLengthM = Desc->LengthM > 1. ? Desc->LengthM : Entry.LengthM;
                Entry.ElevationGainM = Desc->ElevationGainM > 0.1 ? Desc->ElevationGainM : (SurveyReliefM > 0.1 ? SurveyReliefM : 0.0);
                Entry.CornerCount = Survey->Bends.Num() > 0 ? Survey->Bends.Num() : Desc->CornerCount;
                Entry.SectorCount = Desc->SectorCount;
                Entry.SampleCount = Survey->NumSamples();
                Entry.MinWidthM = MinHalfCm * 2. * 0.01;
                Entry.MaxWidthM = MaxHalfCm * 2. * 0.01;
                Entry.CornerNames = Desc->CornerNames;
                Entry.BendLabels = Desc->BendLabels;
                Entry.CharacterSummary = (Desc->CharacterSummary && *Desc->CharacterSummary)
                    ? FString(Desc->CharacterSummary) : FString();
                Entry.Highlights.Reserve(Desc->Highlights.Num());
                for (const TourTrackRegistry::FTrackHighlightDesc& H : Desc->Highlights)
                {
                    Entry.Highlights.Add({H.Code, H.Name, H.Note});
                }
                Entry.Variations = {
                    {Desc->LayoutId, Desc->LayoutName, Desc->LayoutDescription}
                };
                Out.Add(MoveTemp(Entry));
            }
            return Out;
        }
    }

    const TArray<FVehicleEntry>& Vehicles()
    {
        static const TArray<FVehicleEntry> List = BuildVehicles();
        return List;
    }

    const TArray<FTrackEntry>& Tracks()
    {
        static const TArray<FTrackEntry> List = BuildTracks();
        return List;
    }

    const FPaintVariant& FVehicleEntry::Paint(int32 Index) const
    {
        static const FPaintVariant Empty;
        if (Paints.IsEmpty()) return Empty;
        return Paints[WrapIndex(Index, Paints.Num())];
    }

    const FTrackVariant& FTrackEntry::Variation(int32 Index) const
    {
        static const FTrackVariant Empty;
        if (Variations.IsEmpty()) return Empty;
        return Variations[WrapIndex(Index, Variations.Num())];
    }

    const TArray<FString>& MapViewNames()
    {
        static const TArray<FString> Names = {TEXT("Orbit"), TEXT("Top-Down"), TEXT("Cinematic")};
        return Names;
    }

    FString MapViewId(EMapView View)
    {
        switch (View)
        {
            case EMapView::Orbit: return TEXT("orbit");
            case EMapView::TopDown: return TEXT("topdown");
            case EMapView::Cinematic: return TEXT("cinematic");
            default: return TEXT("orbit");
        }
    }

    FString MapViewLabel(EMapView View)
    {
        return MapViewNames()[WrapIndex(int32(View), MapViewNames().Num())];
    }

    FString MapViewShortLabel(EMapView View)
    {
        switch (EMapView(WrapIndex(int32(View), int32(EMapView::Count))))
        {
            case EMapView::Orbit: return TourLoc::Pick(TEXT("AERIAL"), TEXT("\u822A\u62CD"));
            case EMapView::TopDown: return TourLoc::Pick(TEXT("OVERVIEW"), TEXT("\u4FEF\u77B0"));
            case EMapView::Cinematic: return TourLoc::Pick(TEXT("TRACKSIDE"), TEXT("\u8D5B\u9053\u8FB9"));
            default: return TourLoc::Pick(TEXT("AERIAL"), TEXT("\u822A\u62CD"));
        }
    }

    FString MapViewLocationCaption(EMapView View, const FTrackEntry* Track)
    {
        const TourTrackRegistry::ETourCircuitId Id = Track
            ? Track->CircuitId
            : TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        const int32 ViewIdx = WrapIndex(int32(View), int32(EMapView::Count));
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Id);
        if (TourLoc::IsChinese())
        {
            const TCHAR* CapZh = Desc.ShowcaseCameras[ViewIdx].CaptionZh;
            if (CapZh && *CapZh) return FString(CapZh);
        }
        const TCHAR* RawCaption = Desc.ShowcaseCameras[ViewIdx].Caption;
        if (RawCaption && *RawCaption)
        {
            FString Caption(RawCaption);
            int32 SlashIdx = INDEX_NONE;
            if (Caption.FindChar(TEXT('/'), SlashIdx))
            {
                FString Location = Caption.Mid(SlashIdx + 1).TrimStartAndEnd();
                if (!Location.IsEmpty()) return Location;
            }
            return Caption.TrimStartAndEnd();
        }
        return MapViewShortLabel(View);
    }

    FString MapViewDescription(EMapView View, const FTrackEntry* Track)
    {
        const TourTrackRegistry::ETourCircuitId Id = Track
            ? Track->CircuitId
            : TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        const int32 ViewIdx = WrapIndex(int32(View), int32(EMapView::Count));
        const TCHAR* Desc = TourTrackRegistry::ById(Id).ShowcaseCameras[ViewIdx].ShortDescription;
        if (Desc && *Desc) return FString(Desc);
        return MapViewLabel(View);
    }

    bool ParseMapView(const FString& Text, EMapView& Out)
    {
        for (int32 I = 0; I < int32(EMapView::Count); ++I)
        {
            const auto View = EMapView(I);
            if (SameId(Text, *MapViewId(View)) || SameId(Text, *MapViewLabel(View)))
            {
                Out = View;
                return true;
            }
        }
        return false;
    }

    namespace
    {
        bool IsLegacySoloAlias(const FString& Text)
        {
            const FString Clean = Text.TrimStartAndEnd();
            return SameId(Clean, TEXT("solo")) || SameId(Clean, TEXT("practice")) || SameId(Clean, TEXT("solo practice"));
        }
    }

    FString RaceModeId(ERaceMode Mode)
    {
        switch (Mode)
        {
            case ERaceMode::Qualifying: return TEXT("qualifying");
            case ERaceMode::Spectate:   return TEXT("spectate");
            case ERaceMode::Race:
            default:                    return TEXT("race");
        }
    }

    FString RaceModeLabel(ERaceMode Mode)
    {
        switch (Mode)
        {
            case ERaceMode::Qualifying: return TourLoc::Pick(TEXT("Qualifying"), TEXT("\u6392\u4F4D\u8D5B"));
            case ERaceMode::Spectate:   return TourLoc::Pick(TEXT("Spectate"), TEXT("\u89C2\u6218"));
            case ERaceMode::Race:
            default:                    return TourLoc::Pick(TEXT("Race"), TEXT("\u6B63\u8D5B"));
        }
    }

    FString RaceModeDescription(ERaceMode Mode)
    {
        switch (Mode)
        {
            case ERaceMode::Qualifying: return TourLoc::Pick(
                TEXT("Solo or 1-AI hotlap session with unlimited laps and strict lap-invalidation rules"),
                TEXT("\u5355\u4EBA\u6216 1 \u540D AI \u65E0\u9650\u5708\u5237\u5708\u6A21\u5F0F\uFF0C\u4E25\u683C\u5355\u5708\u65E0\u6548\u5224\u5B9A"));
            case ERaceMode::Spectate: return TourLoc::Pick(
                TEXT("Watch multiple AI drivers battle live with free camera and car switching"),
                TEXT("\u89C2\u770B\u591A\u8F86 AI \u8D5B\u8F66\u5B9E\u65F6\u7F20\u6597\uFF0C\u652F\u6301\u81EA\u7531\u5207\u8F66\u89C2\u6218"));
            case ERaceMode::Race:
            default: return TourLoc::Pick(
                TEXT("Drive against AI opponents on a staggered grid with FIA track-limits rules and finish standings"),
                TEXT("\u4E0E AI \u5BF9\u624B\u540C\u573A\u53D1\u8F66\u7ADE\u901F\uFF0C\u542B FIA \u8D5B\u9053\u8D8A\u754C\u5224\u7F5A\u4E0E\u51B2\u7EBF\u6392\u884C\u699C"));
        }
    }

    FString QualifyingAutoUpgradeToast()
    {
        return TourLoc::Pick(
            TEXT("Switched to Race mode (2+ AI opponents)"),
            TEXT("\u5DF2\u5207\u6362\u4E3A\u6B63\u8D5B\u6A21\u5F0F\uFF082 \u540D\u53CA\u4EE5\u4E0A AI\uFF09"));
    }

    bool ParseRaceMode(const FString& Text, ERaceMode& Out)
    {
        const FString Clean = Text.TrimStartAndEnd();
        if (SameId(Clean, TEXT("race")) || SameId(Clean, TEXT("vsai")) || SameId(Clean, TEXT("player+ai")) || SameId(Clean, TEXT("race vs ai")))
        {
            Out = ERaceMode::Race;
            return true;
        }
        if (SameId(Clean, TEXT("qualifying")) || SameId(Clean, TEXT("quali")) || SameId(Clean, TEXT("hotlap"))
            || IsLegacySoloAlias(Clean))
        {
            Out = ERaceMode::Qualifying;
            return true;
        }
        if (SameId(Clean, TEXT("spectate")) || SameId(Clean, TEXT("spectator")) || SameId(Clean, TEXT("aionly")) || SameId(Clean, TEXT("ai spectator")))
        {
            Out = ERaceMode::Spectate;
            return true;
        }
        return false;
    }

    FString TimeOfDayRowLabel()
    {
        return TourLoc::Pick(TEXT("Time of Day"), TEXT("\u65F6\u6BB5"));
    }

    FString WeatherRowLabel()
    {
        return TourLoc::Pick(TEXT("Weather"), TEXT("\u5929\u6C14"));
    }

    FString TireCompoundRowLabel()
    {
        return TourLoc::Pick(TEXT("Tire Compound"), TEXT("\u8F6E\u80CE\u914D\u65B9"));
    }

    FString TimeOfDayCompactPrefix()
    {
        return TourLoc::Pick(TEXT("TIME"), TEXT("\u65F6\u6BB5"));
    }

    FString WeatherCompactPrefix()
    {
        return TourLoc::Pick(TEXT("WX"), TEXT("\u5929\u6C14"));
    }

    FString ResolvedTimeOfDayLabel(ETourResolvedTimeOfDay Tod)
    {
        switch (Tod)
        {
            case ETourResolvedTimeOfDay::Morning: return TourLoc::Pick(TEXT("Morning"), TEXT("\u65E9\u6668"));
            case ETourResolvedTimeOfDay::Dusk:    return TourLoc::Pick(TEXT("Dusk"),    TEXT("\u9EC4\u660F"));
            case ETourResolvedTimeOfDay::Noon:
            default:                              return TourLoc::Pick(TEXT("Noon"),    TEXT("\u4E2D\u5348"));
        }
    }

    FString TimeOfDayStaticLabel(ETourTimeOfDaySetting Setting)
    {
        switch (Setting)
        {
            case ETourTimeOfDaySetting::Morning: return ResolvedTimeOfDayLabel(ETourResolvedTimeOfDay::Morning);
            case ETourTimeOfDaySetting::Noon:    return ResolvedTimeOfDayLabel(ETourResolvedTimeOfDay::Noon);
            case ETourTimeOfDaySetting::Dusk:    return ResolvedTimeOfDayLabel(ETourResolvedTimeOfDay::Dusk);
            case ETourTimeOfDaySetting::Auto:
            default:                             return TourLoc::Pick(TEXT("Auto (Local)"), TEXT("\u81EA\u52A8 (\u672C\u5730\u65F6\u95F4)"));
        }
    }

    FString TimeOfDayDisplayLabel(ETourTimeOfDaySetting Setting, ETourResolvedTimeOfDay ResolvedAuto)
    {
        if (Setting == ETourTimeOfDaySetting::Auto)
        {
            return TourLoc::IsChinese()
                ? FString::Printf(TEXT("\u81EA\u52A8 \u00B7 %s"), *ResolvedTimeOfDayLabel(ResolvedAuto))
                : FString::Printf(TEXT("Auto \u00B7 %s"), *ResolvedTimeOfDayLabel(ResolvedAuto));
        }
        return TimeOfDayStaticLabel(Setting);
    }

    FString TimeOfDayDisplayLabel(const FMenuState& State)
    {
        return TimeOfDayDisplayLabel(State.TimeOfDaySetting, State.ResolvedAutoTimeOfDay);
    }

    FString WeatherLabel(ETourWeather Weather)
    {
        switch (Weather)
        {
            case ETourWeather::Cloudy:    return TourLoc::Pick(TEXT("Cloudy"),        TEXT("\u591A\u4E91"));
            case ETourWeather::Overcast:  return TourLoc::Pick(TEXT("Overcast"),      TEXT("\u9634\u5929"));
            case ETourWeather::LightRain: return TourLoc::Pick(TEXT("Light Rain"),    TEXT("\u5C0F\u96E8"));
            case ETourWeather::HeavyRain: return TourLoc::Pick(TEXT("Heavy Rain"),    TEXT("\u66B4\u96E8"));
            case ETourWeather::DryToRain: return TourLoc::Pick(TEXT("Dry \u2192 Rain"), TEXT("\u6674\u8F6C\u96E8"));
            case ETourWeather::RainToDry: return TourLoc::Pick(TEXT("Rain \u2192 Dry"), TEXT("\u96E8\u8F6C\u6674"));
            case ETourWeather::Dynamic:   return TourLoc::Pick(TEXT("Dynamic"),       TEXT("\u52A8\u6001\u5929\u6C14"));
            case ETourWeather::Clear:
            default:                      return TourLoc::Pick(TEXT("Clear"),         TEXT("\u6674\u5929"));
        }
    }

    ETourResolvedWeatherState EffectiveResolvedWeatherState(const FMenuState& State)
    {
        return TourAtmosphere::ResolveInitialWeatherState(State.Weather, State.WeatherSeed);
    }

    ETourTireCompound EffectiveStartingTireCompound(const FMenuState& State)
    {
        return TourAtmosphere::ResolveStartingTireCompound(
            State.TireCompound, State.Weather, EffectiveResolvedWeatherState(State));
    }

    FString TireCompoundDisplayLabel(ETourTireCompoundSetting Setting, ETourWeather Weather, uint32 WeatherSeed)
    {
        if (Setting == ETourTireCompoundSetting::Slick)
        {
            return TourLoc::Pick(TEXT("Slick"), TEXT("\u70ED\u7194\u5E72\u80CE"));
        }
        if (Setting == ETourTireCompoundSetting::Wet)
        {
            return TourLoc::Pick(TEXT("Wet"), TEXT("\u96E8\u80CE"));
        }
        const ETourResolvedWeatherState Initial = TourAtmosphere::ResolveInitialWeatherState(Weather, WeatherSeed);
        const ETourTireCompound Resolved = TourAtmosphere::ResolveStartingTireCompound(Setting, Weather, Initial);
        if (Resolved == ETourTireCompound::Wet)
        {
            return TourLoc::Pick(TEXT("Auto \u00B7 Wet"), TEXT("\u81EA\u52A8 \u00B7 \u96E8\u80CE"));
        }
        return TourLoc::Pick(TEXT("Auto \u00B7 Slick"), TEXT("\u81EA\u52A8 \u00B7 \u5E72\u80CE"));
    }

    FString TireCompoundDisplayLabel(const FMenuState& State)
    {
        return TireCompoundDisplayLabel(State.TireCompound, State.Weather, State.WeatherSeed);
    }

    bool IsTireCompoundMismatch(ETourTireCompoundSetting Setting, ETourWeather Weather, uint32 WeatherSeed)
    {
        if (Setting == ETourTireCompoundSetting::Auto) return false;
        const ETourResolvedWeatherState Initial = TourAtmosphere::ResolveInitialWeatherState(Weather, WeatherSeed);
        const bool bWetStart = TourAtmosphere::IsRainWeatherState(Initial);
        if (Setting == ETourTireCompoundSetting::Slick && bWetStart) return true;
        if (Setting == ETourTireCompoundSetting::Wet && !bWetStart && !TourAtmosphere::IsDynamicWeatherPreset(Weather)) return true;
        return false;
    }

    bool IsTireCompoundMismatch(const FMenuState& State)
    {
        return IsTireCompoundMismatch(State.TireCompound, State.Weather, State.WeatherSeed);
    }

    FString TireCompoundMismatchHint(ETourTireCompoundSetting Setting, ETourWeather Weather, uint32 WeatherSeed)
    {
        if (!IsTireCompoundMismatch(Setting, Weather, WeatherSeed)) return FString();
        if (Setting == ETourTireCompoundSetting::Slick)
        {
            return TourLoc::Pick(TEXT("Slick on Wet"), TEXT("\u5E72\u80CE\u914D\u6E7F\u5730"));
        }
        return TourLoc::Pick(TEXT("Wet on Dry"), TEXT("\u96E8\u80CE\u914D\u5E72\u5730"));
    }

    FString TireCompoundMismatchHint(const FMenuState& State)
    {
        return TireCompoundMismatchHint(State.TireCompound, State.Weather, State.WeatherSeed);
    }

    ETourResolvedTimeOfDay EffectiveResolvedTimeOfDay(const FMenuState& State)
    {
        switch (State.TimeOfDaySetting)
        {
            case ETourTimeOfDaySetting::Morning: return ETourResolvedTimeOfDay::Morning;
            case ETourTimeOfDaySetting::Noon:    return ETourResolvedTimeOfDay::Noon;
            case ETourTimeOfDaySetting::Dusk:    return ETourResolvedTimeOfDay::Dusk;
            case ETourTimeOfDaySetting::Auto:
            default:                             return State.ResolvedAutoTimeOfDay;
        }
    }

    FString AtmosphereSummaryTag(const FMenuState& State)
    {
        return FString::Printf(TEXT("%s \u00B7 %s"),
            *ResolvedTimeOfDayLabel(EffectiveResolvedTimeOfDay(State)),
            *WeatherLabel(State.Weather));
    }

    FString FocusLabel(EFocus Focus)
    {
        switch (Focus)
        {
            case EFocus::Vehicle: return TourLoc::Pick(TEXT("Vehicle"), TEXT("\u8F66\u8F86"));
            case EFocus::Paint: return TourLoc::Pick(TEXT("Paint"), TEXT("\u8F66\u6F06"));
            case EFocus::Track: return TourLoc::Pick(TEXT("Circuit"), TEXT("\u8D5B\u9053"));
            case EFocus::Variation: return TourLoc::Pick(TEXT("Layout"), TEXT("\u5E03\u5C40"));
            case EFocus::MapView: return TourLoc::Pick(TEXT("Map view"), TEXT("\u8D5B\u9053\u89C6\u89D2"));
            case EFocus::RaceMode: return TourLoc::Pick(TEXT("Session mode"), TEXT("\u8D5B\u4E8B\u6A21\u5F0F"));
            case EFocus::LapCount: return TourLoc::Pick(TEXT("Laps"), TEXT("\u5708\u6570"));
            case EFocus::AICount: return TourLoc::Pick(TEXT("Opponents"), TEXT("AI \u8F66\u624B"));
            case EFocus::AILineup: return TourLoc::Pick(TEXT("AI Cars"), TEXT("AI \u9635\u5BB9"));
            case EFocus::Difficulty: return TourLoc::Pick(TEXT("Difficulty"), TEXT("AI \u96BE\u5EA6"));
            case EFocus::TimeOfDay: return TimeOfDayRowLabel();
            case EFocus::Weather: return WeatherRowLabel();
            case EFocus::TireCompound: return TireCompoundRowLabel();
            case EFocus::Start: return TourLoc::Pick(TEXT("Start drive"), TEXT("\u5F00\u59CB\u9A7E\u9A76"));
            case EFocus::Settings: return TourLoc::Pick(TEXT("Settings"), TEXT("\u8BBE\u7F6E"));
            case EFocus::Quit: return TourLoc::Pick(TEXT("Quit"), TEXT("\u9000\u51FA"));
            default: return TEXT("");
        }
    }

    FString LocalizedVehicleBannerTag(const FVehicleEntry& Vehicle)
    {
        if (!TourLoc::IsChinese()) return Vehicle.BannerTag;
        if (Vehicle.BannerTag.Equals(TEXT("ELECTRIC"), ESearchCase::IgnoreCase))
            return TEXT("EV \u7EAF\u7535");
        return Vehicle.BannerTag; // Keep "GT3" authentic!
    }

    FString LocalizedVehicleDrivetrain(const FVehicleEntry& Vehicle)
    {
        if (!TourLoc::IsChinese()) return Vehicle.Drivetrain;
        if (Vehicle.Id == TEXT("su7-ultra")) return TEXT("\u4E09\u7535\u673A AWD");
        if (Vehicle.Id == TEXT("huracan-gt3")) return TEXT("5.2L V10 RWD (6 \u901F\u5E8F\u5217\u5F0F)");
        if (Vehicle.Id == TEXT("porsche-992-gt3-r")) return TEXT("4.2L Flat-6 RWD (6 \u901F\u5E8F\u5217\u5F0F)");
        if (Vehicle.Id == TEXT("mercedes-amg-gt3-evo")) return TEXT("6.2L NA V8 RWD (6 \u901F\u5E8F\u5217\u5F0F)");
        if (Vehicle.Id == TEXT("bmw-m4-gt3")) return TEXT("3.0L \u53CC\u6DA1\u8F6E I6 RWD (6 \u901F\u5E8F\u5217\u5F0F)");
        if (Vehicle.Id == TEXT("mclaren-720s-gt3")) return TEXT("4.0L \u5E73\u9762\u66F2\u8F74\u53CC\u6DA1\u8F6E V8 RWD (6 \u901F\u5E8F\u5217\u5F0F)");
        return Vehicle.Drivetrain;
    }

    FString LocalizedPaintName(const FPaintVariant& Paint)
    {
        if (TourLoc::IsChinese() && !Paint.NameZh.IsEmpty())
        {
            return Paint.NameZh;
        }
        return Paint.Name;
    }

    bool IsMatteOrSatinPaint(const FPaintVariant& Paint)
    {
        return Paint.Kind != ELiveryKind::RaceLivery && (Paint.Coat <= 0.45f || Paint.CoatRoughness >= 0.18f);
    }

    FString LocalizedPaintCategoryTag(const FPaintVariant& Paint)
    {
        switch (Paint.Kind)
        {
            case ELiveryKind::RaceLivery:
                return TourLoc::Pick(TEXT("WORKS"), TEXT("\u5382\u961F\u6D82\u88C5"));
            case ELiveryKind::MinimalistStripe:
                return TourLoc::Pick(TEXT("STRIPE"), TEXT("\u8D5B\u9053\u6761\u7EB9"));
            case ELiveryKind::FactoryPaint:
            default:
                if (IsMatteOrSatinPaint(Paint))
                    return TourLoc::Pick(TEXT("MATTE"), TEXT("\u54D1\u5149\u6F06\u9762"));
                return TourLoc::Pick(TEXT("FACTORY"), TEXT("\u539F\u5382\u7EAF\u8272"));
        }
    }

    FString LocalizedTrackName(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.Name;
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (Desc.DisplayNameZh && *Desc.DisplayNameZh) return FString(Desc.DisplayNameZh);
        if (Desc.ShortNameZh && *Desc.ShortNameZh) return FString(Desc.ShortNameZh);
        return Track.Name;
    }

    FString LocalizedTrackTabName(const FTrackEntry& Track)
    {
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (TourLoc::IsChinese())
        {
            if (Desc.ShortNameZh && *Desc.ShortNameZh) return FString(Desc.ShortNameZh);
            if (Desc.DisplayNameZh && *Desc.DisplayNameZh) return FString(Desc.DisplayNameZh);
            return Track.Name;
        }
        if (Desc.ShortName && *Desc.ShortName) return FString(Desc.ShortName);
        return Track.Name;
    }

    FString LocalizedTrackCountry(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.CountryTag;
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (Desc.CountryZh && *Desc.CountryZh) return FString(Desc.CountryZh);
        return Track.CountryTag;
    }

    FString LocalizedTrackLayoutTag(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.LayoutTag;
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (Desc.LayoutTagZh && *Desc.LayoutTagZh && Track.LayoutTag.Equals(Desc.LayoutTag, ESearchCase::IgnoreCase))
            return FString(Desc.LayoutTagZh);
        if (Track.LayoutTag.Equals(TEXT("GRAND PRIX"), ESearchCase::IgnoreCase)) return TEXT("GP \u8D5B\u9053");
        return Track.LayoutTag;
    }

    FString LocalizedTrackVariationName(const FTrackVariant& Var)
    {
        if (!TourLoc::IsChinese()) return Var.Name;
        for (const TourTrackRegistry::FTourTrackDescriptor& Desc : TourTrackRegistry::All())
        {
            if (Desc.LayoutId && *Desc.LayoutId && Var.Id.Equals(Desc.LayoutId, ESearchCase::IgnoreCase))
            {
                if (Desc.LayoutNameZh && *Desc.LayoutNameZh) return FString(Desc.LayoutNameZh);
            }
        }
        return Var.Name;
    }

    FString LocalizedTrackDirection(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.Direction;
        if (Track.Direction.Equals(TEXT("Figure-8"), ESearchCase::IgnoreCase)) return TEXT("8\u5B57\u5F62");
        if (Track.Direction.Equals(TEXT("Clockwise"), ESearchCase::IgnoreCase)) return TEXT("\u987A\u65F6\u9488");
        if (Track.Direction.Equals(TEXT("Counterclockwise"), ESearchCase::IgnoreCase)) return TEXT("\u9006\u65F6\u9488");
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (Desc.DirectionZh && *Desc.DirectionZh) return FString(Desc.DirectionZh);
        return Track.Direction;
    }

    FString LocalizedTrackSummary(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.CharacterSummary;
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (Desc.CharacterSummaryZh && *Desc.CharacterSummaryZh) return FString(Desc.CharacterSummaryZh);
        return Track.CharacterSummary;
    }

    FString LocalizedCornerNote(const FTrackEntry& Track, int32 HighlightIndex)
    {
        if (!Track.Highlights.IsValidIndex(HighlightIndex)) return FString();
        if (!TourLoc::IsChinese()) return Track.Highlights[HighlightIndex].Note;
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(Track.CircuitId);
        if (Desc.Highlights.IsValidIndex(HighlightIndex)
            && Desc.Highlights[HighlightIndex].NoteZh && *Desc.Highlights[HighlightIndex].NoteZh)
        {
            return FString(Desc.Highlights[HighlightIndex].NoteZh);
        }
        return Track.Highlights[HighlightIndex].Note;
    }

    int32 WrapIndex(int32 Value, int32 Count)
    {
        if (Count <= 0) return 0;
        return ((Value % Count) + Count) % Count;
    }

    void MoveVehicle(FMenuState& State, int32 Delta)
    {
        State.PaintByVehicle.Add(GetVehicle(State).Id, GetPaint(State).Id);
        State.Vehicle = WrapIndex(State.Vehicle + Delta, Vehicles().Num());
        const FVehicleEntry& Vehicle = GetVehicle(State);
        const FString Saved = State.PaintByVehicle.FindRef(Vehicle.Id);
        State.Paint = FMath::Max(0, Vehicle.Paints.IndexOfByPredicate(
            [&](const FPaintVariant& P) { return P.Id == Saved; }));
    }

    void MovePaint(FMenuState& State, int32 Delta)
    {
        const FVehicleEntry& Vehicle = GetVehicle(State);
        State.Paint = WrapIndex(State.Paint + Delta, Vehicle.Paints.Num());
    }

    void SetPaint(FMenuState& State, int32 Index)
    {
        State.Paint = WrapIndex(Index, GetVehicle(State).Paints.Num());
    }

    void MoveTrack(FMenuState& State, int32 Delta)
    {
        const int32 NextTrack = WrapIndex(State.Track + Delta, Tracks().Num());
        if (NextTrack != State.Track)
        {
            State.Track = NextTrack;
            State.MapView = EMapView::Orbit;
        }
        State.Variation = WrapIndex(State.Variation, GetTrack(State).Variations.Num());
    }

    void MoveVariation(FMenuState& State, int32 Delta)
    {
        State.Variation = WrapIndex(State.Variation + Delta, GetTrack(State).Variations.Num());
    }

    void MoveMapView(FMenuState& State, int32 Delta)
    {
        State.MapView = EMapView(WrapIndex(int32(State.MapView) + Delta, int32(EMapView::Count)));
    }

    void SetMapView(FMenuState& State, EMapView View)
    {
        State.MapView = EMapView(WrapIndex(int32(View), int32(EMapView::Count)));
    }

    int32 MinAICount(ERaceMode Mode)
    {
        switch (Mode)
        {
            case ERaceMode::Race:       return 1;
            case ERaceMode::Spectate:   return 2;
            case ERaceMode::Qualifying:
            default:                    return 0;
        }
    }

    int32 MaxAICount(ERaceMode Mode)
    {
        switch (Mode)
        {
            case ERaceMode::Race:       return MaxGridCars - 1;
            case ERaceMode::Spectate:   return MaxGridCars;
            case ERaceMode::Qualifying:
            default:                    return 1;
        }
    }

    bool UsesFiniteLaps(ERaceMode Mode)
    {
        return Mode != ERaceMode::Qualifying;
    }

    void SetRaceMode(FMenuState& State, ERaceMode Mode)
    {
        const ERaceMode PrevMode = State.RaceMode;
        if (PrevMode == ERaceMode::Race)
            State.LastRaceAICount = FMath::Clamp(State.AICount, 1, MaxGridCars - 1);
        else if (PrevMode == ERaceMode::Qualifying)
            State.LastQualifyingAICount = FMath::Clamp(State.AICount, 0, 1);

        const ERaceMode NextMode = ERaceMode(WrapIndex(int32(Mode), int32(ERaceMode::Count)));
        State.RaceMode = NextMode;
        const int32 MinAi = MinAICount(NextMode);
        const int32 MaxAi = MaxAICount(NextMode);

        if (NextMode == ERaceMode::Qualifying)
        {
            if (PrevMode == ERaceMode::Race && State.AICount == 1)
                State.AICount = 1;
            else if (PrevMode != ERaceMode::Qualifying)
                State.AICount = FMath::Clamp(State.LastQualifyingAICount, MinAi, MaxAi);
            else
                State.AICount = FMath::Clamp(State.AICount, MinAi, MaxAi);
            State.LastQualifyingAICount = State.AICount;
        }
        else if (NextMode == ERaceMode::Race)
        {
            if (PrevMode != ERaceMode::Race)
                State.AICount = FMath::Clamp(State.LastRaceAICount, MinAi, MaxAi);
            else
                State.AICount = FMath::Clamp(State.AICount <= 0 ? DefaultRaceAICount : State.AICount, MinAi, MaxAi);
            State.LastRaceAICount = State.AICount;
        }
        else
        {
            State.AICount = FMath::Clamp(State.AICount < MinAi ? DefaultSpectateAICount : State.AICount, MinAi, MaxAi);
        }
    }

    void MoveRaceMode(FMenuState& State, int32 Delta)
    {
        SetRaceMode(State, ERaceMode(WrapIndex(int32(State.RaceMode) + Delta, int32(ERaceMode::Count))));
    }

    void SetAICount(FMenuState& State, int32 Count)
    {
        if (State.RaceMode == ERaceMode::Qualifying && Count >= 2)
        {
            State.LastQualifyingAICount = FMath::Clamp(State.AICount, 0, 1);
            State.RaceMode = ERaceMode::Race;
            State.AICount = FMath::Clamp(Count, MinAICount(ERaceMode::Race), MaxAICount(ERaceMode::Race));
            State.LastRaceAICount = State.AICount;
            State.Status = QualifyingAutoUpgradeToast();
            State.StatusUntil = State.Clock + QualifyingAutoUpgradeToastSeconds;
            return;
        }
        State.AICount = FMath::Clamp(Count, MinAICount(State.RaceMode), MaxAICount(State.RaceMode));
        if (State.RaceMode == ERaceMode::Race)
            State.LastRaceAICount = State.AICount;
        else if (State.RaceMode == ERaceMode::Qualifying)
            State.LastQualifyingAICount = State.AICount;
    }

    void MoveAICount(FMenuState& State, int32 Delta)
    {
        if (Delta == 0) return;
        if (State.RaceMode == ERaceMode::Qualifying)
        {
            if (Delta > 0)
            {
                if (State.AICount <= 0)
                    SetAICount(State, 1);
                else
                    SetAICount(State, 2); // Auto-upgrades Qualifying -> Race (2 AI) + emits toast
            }
            else
            {
                SetAICount(State, 0);
            }
            return;
        }
        const int32 MinAi = MinAICount(State.RaceMode);
        const int32 MaxAi = MaxAICount(State.RaceMode);
        if (MaxAi <= MinAi) return;
        const int32 Span = MaxAi - MinAi + 1;
        const int32 Cur = FMath::Clamp(State.AICount, MinAi, MaxAi) - MinAi;
        SetAICount(State, MinAi + WrapIndex(Cur + Delta, Span));
    }

    void SetLapCount(FMenuState& State, int32 Laps)
    {
        State.LapCount = (Laps <= 0) ? 0 : FMath::Clamp(Laps, MinCustomLapCount, MaxCustomLapCount);
    }

    void StepLapCount(FMenuState& State, int32 Delta)
    {
        if (Delta == 0) return;
        int32 ExactIdx = INDEX_NONE;
        for (int32 I = 0; I < LapCountPresetCount; ++I)
        {
            if (State.LapCount == LapCountPresets[I])
            {
                ExactIdx = I;
                break;
            }
        }
        if (ExactIdx != INDEX_NONE)
        {
            State.LapCount = LapCountPresets[WrapIndex(ExactIdx + Delta, LapCountPresetCount)];
            return;
        }
        if (Delta > 0)
        {
            for (int32 I = 0; I < LapCountPresetCount; ++I)
            {
                if (LapCountPresets[I] > State.LapCount)
                {
                    State.LapCount = LapCountPresets[I];
                    return;
                }
            }
            State.LapCount = LapCountPresets[0];
        }
        else
        {
            for (int32 I = LapCountPresetCount - 1; I >= 0; --I)
            {
                if (LapCountPresets[I] < State.LapCount)
                {
                    State.LapCount = LapCountPresets[I];
                    return;
                }
            }
            State.LapCount = LapCountPresets[LapCountPresetCount - 1];
        }
    }

    int32 EffectiveAICount(const FMenuState& State)
    {
        const int32 MinAi = MinAICount(State.RaceMode);
        const int32 MaxAi = MaxAICount(State.RaceMode);
        if (MaxAi <= 0) return 0;
        return FMath::Clamp(State.AICount < MinAi ? MinAi : State.AICount, MinAi, MaxAi);
    }

    int32 EffectiveLapCount(const FMenuState& State)
    {
        if (!UsesFiniteLaps(State.RaceMode)) return 0;
        return (State.LapCount <= 0) ? 0 : FMath::Clamp(State.LapCount, MinCustomLapCount, MaxCustomLapCount);
    }

    int32 TotalGridCars(const FMenuState& State)
    {
        const int32 HumanCount = (State.RaceMode == ERaceMode::Spectate) ? 0 : 1;
        return HumanCount + EffectiveAICount(State);
    }

    void RefreshResolvedAutoTimeOfDay(FMenuState& State, const TCHAR* CmdLine)
    {
        const TourAtmosphere::FTourResolvedAtmosphere Resolved =
            TourAtmosphere::ResolveAtmosphereNow({ ETourTimeOfDaySetting::Auto, State.Weather }, CmdLine);
        State.ResolvedAutoTimeOfDay = Resolved.TimeOfDay;
    }

    void SetTimeOfDay(FMenuState& State, ETourTimeOfDaySetting Setting, const TCHAR* CmdLine)
    {
        const ETourTimeOfDaySetting Next = ETourTimeOfDaySetting(
            WrapIndex(int32(Setting), int32(ETourTimeOfDaySetting::Count)));
        State.TimeOfDaySetting = Next;
        if (Next == ETourTimeOfDaySetting::Auto)
        {
            RefreshResolvedAutoTimeOfDay(State, CmdLine);
        }
    }

    void MoveTimeOfDay(FMenuState& State, int32 Delta, const TCHAR* CmdLine)
    {
        if (Delta == 0) return;
        SetTimeOfDay(State, ETourTimeOfDaySetting(
            WrapIndex(int32(State.TimeOfDaySetting) + Delta, int32(ETourTimeOfDaySetting::Count))), CmdLine);
    }

    void SetWeather(FMenuState& State, ETourWeather Weather)
    {
        State.Weather = ETourWeather(WrapIndex(int32(Weather), int32(ETourWeather::Count)));
    }

    void MoveWeather(FMenuState& State, int32 Delta)
    {
        if (Delta == 0) return;
        SetWeather(State, ETourWeather(WrapIndex(int32(State.Weather) + Delta, int32(ETourWeather::Count))));
    }

    void SetTireCompound(FMenuState& State, ETourTireCompoundSetting Setting)
    {
        State.TireCompound = ETourTireCompoundSetting(
            WrapIndex(int32(Setting), int32(ETourTireCompoundSetting::Count)));
    }

    void MoveTireCompound(FMenuState& State, int32 Delta)
    {
        if (Delta == 0) return;
        SetTireCompound(State, ETourTireCompoundSetting(
            WrapIndex(int32(State.TireCompound) + Delta, int32(ETourTireCompoundSetting::Count))));
    }

    void SetWeatherRate(FMenuState& State, ETourWeatherRate Rate)
    {
        State.WeatherRate = ETourWeatherRate(
            WrapIndex(int32(Rate), int32(ETourWeatherRate::Count)));
    }

    void SetWeatherSeed(FMenuState& State, uint32 Seed)
    {
        State.WeatherSeed = (Seed == 0u) ? TourAtmosphere::DefaultWeatherSeed : Seed;
    }

    namespace
    {
        uint32 NextLineupRand(uint32& InOutState)
        {
            uint32 X = InOutState;
            if (X == 0u) X = 0x9E3779B9u;
            X ^= X << 13;
            X ^= X >> 17;
            X ^= X << 5;
            InOutState = X;
            return X;
        }

        bool ParseBoolFlag(const FString& Text, bool& OutValue)
        {
            const FString Clean = Text.TrimStartAndEnd();
            if (Clean.Equals(TEXT("true"), ESearchCase::IgnoreCase) || Clean == TEXT("1") || Clean.Equals(TEXT("yes"), ESearchCase::IgnoreCase))
            {
                OutValue = true;
                return true;
            }
            if (Clean.Equals(TEXT("false"), ESearchCase::IgnoreCase) || Clean == TEXT("0") || Clean.Equals(TEXT("no"), ESearchCase::IgnoreCase))
            {
                OutValue = false;
                return true;
            }
            return false;
        }

        bool TryResolveVehicleToken(const FString& Token, ETourVehicleId& OutId)
        {
            const FString Clean = Token.TrimStartAndEnd();
            if (Clean.IsEmpty()) return false;
            if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(Clean))
            {
                OutId = Reg->Model;
                return true;
            }
            return false;
        }

        TArray<ETourVehicleId> BuildPoolModelsFromMask(uint32 Mask)
        {
            TArray<ETourVehicleId> Out;
            const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
            const int32 Count = FMath::Min(All.Num(), 32);
            for (int32 I = 0; I < Count; ++I)
            {
                if ((Mask & (1u << I)) != 0u)
                {
                    Out.Add(All[I].Model);
                }
            }
            if (Out.IsEmpty() && !All.IsEmpty())
            {
                Out.Add(All[0].Model);
            }
            return Out;
        }

        void FillSlotsWithSeed(const TArray<ETourVehicleId>& Pool, int32 ActiveCount, uint32 Seed, TArray<ETourVehicleId>& OutSlots)
        {
            OutSlots.SetNum(MaxGridCars);
            if (Pool.IsEmpty()) return;

            const int32 PoolSize = Pool.Num();
            if (PoolSize == 1)
            {
                for (int32 I = 0; I < MaxGridCars; ++I)
                    OutSlots[I] = Pool[0];
                return;
            }

            uint32 Rng = Seed * 0x9E3779B9u + 0x85EBCA6Bu;
            if (Rng == 0u) Rng = 0x27D4EB2Du;

            const int32 ClampedActive = FMath::Clamp(ActiveCount <= 0 ? MaxGridCars : ActiveCount, 1, MaxGridCars);
            TArray<ETourVehicleId> ShuffledPool = Pool;
            for (int32 I = ShuffledPool.Num() - 1; I > 0; --I)
            {
                const int32 J = int32(NextLineupRand(Rng) % uint32(I + 1));
                ShuffledPool.Swap(I, J);
            }

            // Fill active window [0 .. ClampedActive - 1]:
            // - If ActiveCount >= PoolSize, include every checked model at least once,
            //   then draw remaining active slots randomly from Pool, and Fisher-Yates shuffle.
            // - If ActiveCount < PoolSize, take distinct models from the shuffled pool.
            TArray<ETourVehicleId> ActiveList;
            ActiveList.Reserve(ClampedActive);
            if (ClampedActive >= PoolSize)
            {
                for (int32 I = 0; I < PoolSize; ++I)
                {
                    ActiveList.Add(Pool[I]);
                }
                for (int32 I = PoolSize; I < ClampedActive; ++I)
                {
                    const int32 Pick = int32(NextLineupRand(Rng) % uint32(PoolSize));
                    ActiveList.Add(Pool[Pick]);
                }
                for (int32 I = ActiveList.Num() - 1; I > 0; --I)
                {
                    const int32 J = int32(NextLineupRand(Rng) % uint32(I + 1));
                    ActiveList.Swap(I, J);
                }
            }
            else
            {
                for (int32 I = 0; I < ClampedActive; ++I)
                {
                    ActiveList.Add(ShuffledPool[I]);
                }
            }

            for (int32 I = 0; I < ClampedActive; ++I)
            {
                OutSlots[I] = ActiveList[I];
            }

            // Fill tail slots [ClampedActive .. MaxGridCars - 1] so increasing AICount later
            // immediately reveals varied cars (including any pool models not yet used in ActiveList).
            TArray<ETourVehicleId> TailList;
            const int32 TailCount = MaxGridCars - ClampedActive;
            if (TailCount > 0)
            {
                TailList.Reserve(TailCount);
                if (ClampedActive < PoolSize)
                {
                    for (int32 I = ClampedActive; I < PoolSize && TailList.Num() < TailCount; ++I)
                    {
                        TailList.Add(ShuffledPool[I]);
                    }
                }
                while (TailList.Num() < TailCount)
                {
                    const int32 Pick = int32(NextLineupRand(Rng) % uint32(PoolSize));
                    TailList.Add(Pool[Pick]);
                }
                for (int32 I = TailList.Num() - 1; I > 0; --I)
                {
                    const int32 J = int32(NextLineupRand(Rng) % uint32(I + 1));
                    TailList.Swap(I, J);
                }
                for (int32 I = 0; I < TailCount; ++I)
                {
                    OutSlots[ClampedActive + I] = TailList[I];
                }
            }
        }
    }

    int32 VehicleRegistryIndex(ETourVehicleId Id)
    {
        const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
        for (int32 I = 0; I < All.Num(); ++I)
        {
            if (All[I].Model == Id) return I;
        }
        return INDEX_NONE;
    }

    uint32 AllAIVehiclePoolMask()
    {
        const int32 Count = TourVehicleRegistry::All().Num();
        if (Count <= 0) return 0u;
        if (Count >= 32) return 0xFFFFFFFFu;
        return (1u << Count) - 1u;
    }

    uint32 SanitizeAIVehiclePoolMask(uint32 Mask)
    {
        return Mask & AllAIVehiclePoolMask();
    }

    uint32 DefaultAIVehiclePoolMask(const FMenuState& State)
    {
        const FVehicleEntry& SelectedVeh = GetVehicle(State);
        const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
        const int32 Count = FMath::Min(All.Num(), 32);
        uint32 Mask = 0u;
        if (SelectedVeh.VehicleClass == ETourVehicleClass::Gt3)
        {
            for (int32 I = 0; I < Count; ++I)
            {
                if (All[I].VehicleClass == ETourVehicleClass::Gt3)
                {
                    Mask |= (1u << I);
                }
            }
        }
        else
        {
            for (int32 I = 0; I < Count; ++I)
            {
                if (SelectedVeh.RegistryId.Equals(All[I].Id, ESearchCase::IgnoreCase))
                {
                    Mask |= (1u << I);
                    break;
                }
            }
        }
        if (Mask == 0u && Count > 0) Mask = 1u;
        return Mask;
    }

    uint32 EffectiveAIVehiclePoolMask(const FMenuState& State)
    {
        const uint32 Clean = SanitizeAIVehiclePoolMask(State.AIVehiclePoolMask);
        return Clean != 0u ? Clean : DefaultAIVehiclePoolMask(State);
    }

    int32 CountAIVehiclePoolModels(uint32 Mask)
    {
        uint32 Clean = SanitizeAIVehiclePoolMask(Mask);
        int32 Count = 0;
        while (Clean != 0u)
        {
            Count += int32(Clean & 1u);
            Clean >>= 1;
        }
        return Count;
    }

    ETourVehicleId DefaultAIVehicleForSlot(const FMenuState& State, int32 SlotIndex)
    {
        const FVehicleEntry& SelectedVeh = GetVehicle(State);
        const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
        if (All.IsEmpty()) return ETourVehicleId::Su7Ultra;

        TArray<ETourVehicleId> ClassPool;
        ETourVehicleId SelectedModel = All[0].Model;
        for (const auto& Entry : All)
        {
            if (SelectedVeh.RegistryId.Equals(Entry.Id, ESearchCase::IgnoreCase))
            {
                SelectedModel = Entry.Model;
                break;
            }
        }
        ClassPool.Add(SelectedModel);
        if (SelectedVeh.VehicleClass == ETourVehicleClass::Gt3)
        {
            for (const auto& Entry : All)
            {
                if (Entry.VehicleClass == ETourVehicleClass::Gt3 && Entry.Model != SelectedModel)
                {
                    ClassPool.Add(Entry.Model);
                }
            }
        }
        const int32 PoolIdx = (State.RaceMode == ERaceMode::Spectate)
            ? WrapIndex(SlotIndex, ClassPool.Num())
            : WrapIndex(SlotIndex + 1, ClassPool.Num());
        return ClassPool[PoolIdx];
    }

    ETourVehicleId ResolveAIVehicleSlot(const FMenuState& State, int32 SlotIndex)
    {
        if (State.bUseCustomAILineup && State.AIVehicleSlots.IsValidIndex(SlotIndex) &&
            VehicleRegistryIndex(State.AIVehicleSlots[SlotIndex]) != INDEX_NONE)
        {
            return State.AIVehicleSlots[SlotIndex];
        }
        return DefaultAIVehicleForSlot(State, SlotIndex);
    }

    void EnsureAIVehicleSlotsInitialized(FMenuState& State)
    {
        const int32 Existing = State.AIVehicleSlots.Num();
        if (Existing == MaxGridCars)
        {
            for (int32 I = 0; I < MaxGridCars; ++I)
            {
                if (VehicleRegistryIndex(State.AIVehicleSlots[I]) == INDEX_NONE)
                {
                    State.AIVehicleSlots[I] = DefaultAIVehicleForSlot(State, I);
                }
            }
            return;
        }
        State.AIVehicleSlots.SetNum(MaxGridCars);
        for (int32 I = 0; I < MaxGridCars; ++I)
        {
            if (I >= Existing || VehicleRegistryIndex(State.AIVehicleSlots[I]) == INDEX_NONE)
            {
                State.AIVehicleSlots[I] = DefaultAIVehicleForSlot(State, I);
            }
        }
    }

    bool ToggleAIVehiclePool(FMenuState& State, ETourVehicleId Id)
    {
        const int32 RegIdx = VehicleRegistryIndex(Id);
        if (RegIdx == INDEX_NONE || RegIdx >= 32) return false;

        const uint32 Bit = (1u << RegIdx);
        uint32 Mask = EffectiveAIVehiclePoolMask(State);
        if ((Mask & Bit) != 0u)
        {
            // Enforce invariant: at least 1 vehicle model must remain checked.
            if ((Mask & ~Bit) == 0u)
            {
                return false;
            }
            Mask &= ~Bit;
        }
        else
        {
            Mask |= Bit;
        }

        State.AIVehiclePoolMask = SanitizeAIVehiclePoolMask(Mask);
        State.bUseCustomAILineup = true;
        AutoFillAIVehiclesFromPool(State, true);
        return true;
    }

    void SetAIVehiclePoolMask(FMenuState& State, uint32 Mask, bool bAutoFill)
    {
        uint32 Clean = SanitizeAIVehiclePoolMask(Mask);
        if (Clean == 0u)
        {
            Clean = DefaultAIVehiclePoolMask(State);
        }
        State.AIVehiclePoolMask = Clean;
        State.bUseCustomAILineup = true;
        if (bAutoFill)
        {
            AutoFillAIVehiclesFromPool(State, true);
        }
        else
        {
            EnsureAIVehicleSlotsInitialized(State);
        }
    }

    void AutoFillAIVehiclesFromPool(FMenuState& State, bool bAdvanceSeed)
    {
        const uint32 Mask = EffectiveAIVehiclePoolMask(State);
        State.AIVehiclePoolMask = Mask;
        State.bUseCustomAILineup = true;
        const TArray<ETourVehicleId> Pool = BuildPoolModelsFromMask(Mask);
        const int32 ActiveCount = EffectiveAICount(State);
        const TArray<ETourVehicleId> PrevSlots = State.AIVehicleSlots;

        auto AdvanceSeed = [&State]()
        {
            ++State.AILineupSeed;
            if (State.AILineupSeed == 0u) State.AILineupSeed = 1u;
        };

        if (bAdvanceSeed)
        {
            AdvanceSeed();
        }
        else if (State.AILineupSeed == 0u)
        {
            State.AILineupSeed = 1u;
        }

        FillSlotsWithSeed(Pool, ActiveCount, State.AILineupSeed, State.AIVehicleSlots);

        // When user clicks Random Fill with >=2 models & >=2 active slots, guarantee a visibly
        // fresh permutation if by coincidence the new seed produced an identical active lineup.
        const int32 CheckN = FMath::Clamp(ActiveCount <= 0 ? MaxGridCars : ActiveCount, 1, MaxGridCars);
        if (bAdvanceSeed && Pool.Num() >= 2 && CheckN >= 2 && PrevSlots.Num() >= CheckN)
        {
            for (int32 Attempt = 0; Attempt < 4; ++Attempt)
            {
                bool bSame = true;
                for (int32 I = 0; I < CheckN; ++I)
                {
                    if (State.AIVehicleSlots[I] != PrevSlots[I]) { bSame = false; break; }
                }
                if (!bSame) break;
                AdvanceSeed();
                FillSlotsWithSeed(Pool, ActiveCount, State.AILineupSeed, State.AIVehicleSlots);
            }
        }
    }

    void StepAIVehicleSlot(FMenuState& State, int32 SlotIndex, int32 Delta)
    {
        if (SlotIndex < 0 || SlotIndex >= MaxGridCars || Delta == 0) return;
        const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
        if (All.IsEmpty()) return;

        if (!State.bUseCustomAILineup)
        {
            State.AIVehicleSlots.SetNum(MaxGridCars);
            for (int32 I = 0; I < MaxGridCars; ++I)
            {
                State.AIVehicleSlots[I] = DefaultAIVehicleForSlot(State, I);
            }
            if (SanitizeAIVehiclePoolMask(State.AIVehiclePoolMask) == 0u)
            {
                State.AIVehiclePoolMask = DefaultAIVehiclePoolMask(State);
            }
        }
        else
        {
            EnsureAIVehicleSlotsInitialized(State);
        }

        const int32 CurIdx = FMath::Max(0, VehicleRegistryIndex(State.AIVehicleSlots[SlotIndex]));
        const int32 NextIdx = WrapIndex(CurIdx + Delta, All.Num());
        State.AIVehicleSlots[SlotIndex] = All[NextIdx].Model;
        State.bUseCustomAILineup = true;
    }

    void SetAIVehicleSlot(FMenuState& State, int32 SlotIndex, ETourVehicleId Id)
    {
        if (SlotIndex < 0 || SlotIndex >= MaxGridCars) return;
        if (VehicleRegistryIndex(Id) == INDEX_NONE) return;

        if (!State.bUseCustomAILineup)
        {
            State.AIVehicleSlots.SetNum(MaxGridCars);
            for (int32 I = 0; I < MaxGridCars; ++I)
            {
                State.AIVehicleSlots[I] = DefaultAIVehicleForSlot(State, I);
            }
            if (SanitizeAIVehiclePoolMask(State.AIVehiclePoolMask) == 0u)
            {
                State.AIVehiclePoolMask = DefaultAIVehiclePoolMask(State);
            }
        }
        else
        {
            EnsureAIVehicleSlotsInitialized(State);
        }

        State.AIVehicleSlots[SlotIndex] = Id;
        State.bUseCustomAILineup = true;
    }

    void ResetAILineupToDefault(FMenuState& State)
    {
        State.bUseCustomAILineup = false;
        State.AIVehiclePoolMask = 0u;
        State.AIVehicleSlots.Reset();
        State.AILineupSeed = 1u;
    }

    FString FormatAILineupSummary(const FMenuState& State)
    {
        if (!State.bUseCustomAILineup)
        {
            return TourLoc::Pick(TEXT("AUTO"), TEXT("\u81EA\u52A8"));
        }

        const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
        const int32 TotalModels = All.Num();
        const int32 ActiveN = FMath::Clamp(EffectiveAICount(State), 1, MaxGridCars);
        uint32 ActiveModelsMask = 0u;
        for (int32 I = 0; I < ActiveN; ++I)
        {
            const int32 RegIdx = VehicleRegistryIndex(ResolveAIVehicleSlot(State, I));
            if (RegIdx >= 0 && RegIdx < 32)
            {
                ActiveModelsMask |= (1u << RegIdx);
            }
        }

        const uint32 PoolMask = SanitizeAIVehiclePoolMask(State.AIVehiclePoolMask);
        const bool bOutsidePool = (PoolMask != 0u) && ((ActiveModelsMask & ~PoolMask) != 0u);
        if (bOutsidePool)
        {
            return TourLoc::Pick(TEXT("CUSTOM"), TEXT("\u81EA\u5B9A\u4E49"));
        }

        TArray<FString> Tags;
        for (int32 I = 0; I < FMath::Min(TotalModels, 32); ++I)
        {
            if ((ActiveModelsMask & (1u << I)) != 0u)
            {
                const TCHAR* ShortTag = (All[I].HudShortTag && *All[I].HudShortTag) ? All[I].HudShortTag : All[I].Id;
                Tags.Add(FString(ShortTag));
            }
        }

        if (Tags.IsEmpty())
        {
            return TourLoc::Pick(TEXT("AUTO"), TEXT("\u81EA\u52A8"));
        }
        if (Tags.Num() == 1)
        {
            return Tags[0];
        }
        if (Tags.Num() == TotalModels && TotalModels >= 3)
        {
            return TourLoc::IsChinese()
                ? FString(TEXT("\u5168\u90E8\u8F66\u578B"))
                : FString::Printf(TEXT("ALL %d"), TotalModels);
        }
        if (Tags.Num() == 2)
        {
            return FString::Printf(TEXT("%s \u00B7 %s"), *Tags[0], *Tags[1]);
        }
        return TourLoc::Pick(TEXT("CUSTOM"), TEXT("\u81EA\u5B9A\u4E49"));
    }

    FString SerializeAIVehiclePool(uint32 Mask)
    {
        const uint32 Clean = SanitizeAIVehiclePoolMask(Mask);
        if (Clean == 0u) return FString();
        const TArray<TourVehicleRegistry::FVehicleEntry>& All = TourVehicleRegistry::All();
        TArray<FString> Parts;
        for (int32 I = 0; I < FMath::Min(All.Num(), 32); ++I)
        {
            if ((Clean & (1u << I)) != 0u)
            {
                Parts.Add(FString(All[I].MenuId));
            }
        }
        return FString::Join(Parts, TEXT(","));
    }

    uint32 ParseAIVehiclePool(const FString& Text)
    {
        if (Text.TrimStartAndEnd().IsEmpty()) return 0u;
        TArray<FString> Tokens;
        Text.ParseIntoArray(Tokens, TEXT(","), true);
        uint32 Mask = 0u;
        for (const FString& Tok : Tokens)
        {
            ETourVehicleId Id = ETourVehicleId::Su7Ultra;
            if (TryResolveVehicleToken(Tok, Id))
            {
                const int32 RegIdx = VehicleRegistryIndex(Id);
                if (RegIdx >= 0 && RegIdx < 32)
                {
                    Mask |= (1u << RegIdx);
                }
            }
        }
        return SanitizeAIVehiclePoolMask(Mask);
    }

    FString SerializeAIVehicleSlots(const TArray<ETourVehicleId>& Slots)
    {
        if (Slots.IsEmpty()) return FString();
        TArray<FString> Parts;
        const int32 Count = FMath::Min(Slots.Num(), MaxGridCars);
        Parts.Reserve(Count);
        for (int32 I = 0; I < Count; ++I)
        {
            const auto& Spec = TourVehicleRegistry::ByKind(Slots[I]);
            Parts.Add(FString(Spec.MenuId));
        }
        return FString::Join(Parts, TEXT(","));
    }

    TArray<ETourVehicleId> ParseAIVehicleSlots(const FString& Text)
    {
        TArray<ETourVehicleId> Out;
        if (Text.TrimStartAndEnd().IsEmpty()) return Out;
        TArray<FString> Tokens;
        Text.ParseIntoArray(Tokens, TEXT(","), true);
        for (const FString& Tok : Tokens)
        {
            if (Out.Num() >= MaxGridCars) break;
            ETourVehicleId Id = ETourVehicleId::Su7Ultra;
            if (TryResolveVehicleToken(Tok, Id))
            {
                Out.Add(Id);
            }
        }
        return Out;
    }

    void MoveFocus(FMenuState& State, int32 Delta)
    {
        State.Focus = WrapIndex(State.Focus + Delta, int32(EFocus::Count));
    }

    void SetFocus(FMenuState& State, EFocus Focus)
    {
        State.Focus = int32(Focus);
    }

    bool AdjustFocus(FMenuState& State, int32 Delta)
    {
        if (Delta == 0) return false;
        switch (EFocus(State.Focus))
        {
            case EFocus::Vehicle: MoveVehicle(State, Delta); return true;
            case EFocus::Paint: MovePaint(State, Delta); return true;
            case EFocus::Track: MoveTrack(State, Delta); return true;
            case EFocus::Variation: MoveVariation(State, Delta); return true;
            case EFocus::MapView: MoveMapView(State, Delta); return true;
            case EFocus::RaceMode: MoveRaceMode(State, Delta); return true;
            case EFocus::LapCount:
                if (UsesFiniteLaps(State.RaceMode))
                {
                    StepLapCount(State, Delta);
                    return true;
                }
                return false;
            case EFocus::AICount:
                MoveAICount(State, Delta);
                return true;
            case EFocus::TimeOfDay:
                MoveTimeOfDay(State, Delta);
                return true;
            case EFocus::Weather:
                MoveWeather(State, Delta);
                return true;
            case EFocus::TireCompound:
                MoveTireCompound(State, Delta);
                return true;
            default: return false;
        }
    }

    EMenuCommand ActivateFocus(FMenuState& State)
    {
        switch (EFocus(State.Focus))
        {
            case EFocus::Vehicle:
            case EFocus::Paint:
            case EFocus::Track:
            case EFocus::Variation:
            case EFocus::MapView:
            case EFocus::RaceMode:
            case EFocus::LapCount:
            case EFocus::AICount:
            case EFocus::TimeOfDay:
            case EFocus::Weather:
            case EFocus::TireCompound:
                return AdjustFocus(State, 1) ? EMenuCommand::Changed : EMenuCommand::None;
            case EFocus::Start: return EMenuCommand::Start;
            case EFocus::Settings: return EMenuCommand::Settings;
            case EFocus::Quit: return EMenuCommand::Quit;
            default: return EMenuCommand::None;
        }
    }

    bool HasStatus(const FMenuState& State)
    {
        return !State.Status.IsEmpty() && State.StatusUntil > State.Clock;
    }

    const FVehicleEntry& GetVehicle(const FMenuState& State)
    {
        static const FVehicleEntry Empty;
        if (Vehicles().IsEmpty()) return Empty;
        return Vehicles()[WrapIndex(State.Vehicle, Vehicles().Num())];
    }

    const FTrackEntry& GetTrack(const FMenuState& State)
    {
        static const FTrackEntry Empty;
        if (Tracks().IsEmpty()) return Empty;
        return Tracks()[WrapIndex(State.Track, Tracks().Num())];
    }

    const FPaintVariant& GetPaint(const FMenuState& State)
    {
        return GetVehicle(State).Paint(State.Paint);
    }

    const FTrackVariant& GetVariation(const FMenuState& State)
    {
        return GetTrack(State).Variation(State.Variation);
    }

    bool FConfigValues::AnySelection() const
    {
        return !ConfigVersion.IsEmpty() || !Vehicle.IsEmpty() || !PaintByVehicle.IsEmpty() || !Paint.IsEmpty()
            || !Track.IsEmpty() || !Variation.IsEmpty() || !MapView.IsEmpty()
            || !RaceMode.IsEmpty() || !AICount.IsEmpty() || !LapCount.IsEmpty()
            || !CustomAILineup.IsEmpty() || !AIVehiclePool.IsEmpty() || !AIVehicleSlots.IsEmpty()
            || !TimeOfDay.IsEmpty() || !Weather.IsEmpty()
            || !TireCompound.IsEmpty() || !WeatherRate.IsEmpty() || !WeatherSeed.IsEmpty();
    }

    bool MigrateLegacyUserConfig(FConfigValues& InOutUser)
    {
        if (!InOutUser.AnySelection()) return false;
        const int32 Version = InOutUser.ConfigVersion.IsNumeric() ? FCString::Atoi(*InOutUser.ConfigVersion) : 1;
        if (Version >= CurrentConfigVersion) return false;

        // One-time v1 -> v2 migration: preserve Vehicle, Paint, PaintByVehicle, Track,
        // Variation, and MapView, while upgrading legacy automatic RaceMode=solo defaults
        // to Race / 7 AI / 3 Laps.
        const bool bWasLegacySolo = InOutUser.RaceMode.IsEmpty() || IsLegacySoloAlias(InOutUser.RaceMode);
        if (bWasLegacySolo)
        {
            InOutUser.RaceMode.Reset();
            InOutUser.AICount.Reset();
        }
        if (InOutUser.LapCount.IsEmpty())
        {
            InOutUser.LapCount = FString::FromInt(DefaultLapCount);
        }
        InOutUser.ConfigVersion = FString::FromInt(CurrentConfigVersion);
        return true;
    }

    FConfigValues ReadConfigFile(const FString& Path)
    {
        FConfigValues Values;
        if (!IFileManager::Get().FileExists(*Path)) return Values;
        FConfigFile File;
        File.Read(Path);
        Values.ConfigVersion = ReadValue(File, SectionMenu, TEXT("ConfigVersion"));
        Values.Vehicle = ReadValue(File, SectionMenu, TEXT("Vehicle"));
        Values.Paint = ReadValue(File, SectionMenu, TEXT("Paint"));
        for (const auto& Vehicle : Vehicles())
        {
            const FString Id = ReadValue(File, TEXT("VehiclePaint"), *Vehicle.Id);
            if (!Id.IsEmpty()) Values.PaintByVehicle.Add(Vehicle.Id, Id);
        }
        Values.Track = ReadValue(File, SectionMenu, TEXT("Track"));
        Values.Variation = ReadValue(File, SectionMenu, TEXT("Variation"));
        Values.MapView = ReadValue(File, SectionMenu, TEXT("MapView"));
        Values.RaceMode = ReadValue(File, SectionMenu, TEXT("RaceMode"));
        Values.AICount = ReadValue(File, SectionMenu, TEXT("AICount"));
        Values.LapCount = ReadValue(File, SectionMenu, TEXT("LapCount"));
        Values.CustomAILineup = ReadValue(File, SectionMenu, TEXT("CustomAILineup"));
        Values.AIVehiclePool = ReadValue(File, SectionMenu, TEXT("AIVehiclePool"));
        Values.AIVehicleSlots = ReadValue(File, SectionMenu, TEXT("AIVehicleSlots"));
        Values.TimeOfDay = ReadValue(File, SectionMenu, TEXT("TimeOfDay"));
        Values.Weather = ReadValue(File, SectionMenu, TEXT("Weather"));
        Values.TireCompound = ReadValue(File, SectionMenu, TEXT("TireCompound"));
        Values.WeatherRate = ReadValue(File, SectionMenu, TEXT("WeatherRate"));
        Values.WeatherSeed = ReadValue(File, SectionMenu, TEXT("WeatherSeed"));
        Values.SettingsCommand = ReadValue(File, SectionSettings, TEXT("Command"));
        return Values;
    }

    bool WriteUserConfig(const FString& Path, const FMenuState& State, const FString& SettingsCommand)
    {
        const FString Dir = FPaths::GetPath(Path);
        if (!Dir.IsEmpty()) IFileManager::Get().MakeDirectory(*Dir, true);
        FConfigFile File;
        File.SetString(SectionMenu, TEXT("ConfigVersion"), *FString::FromInt(CurrentConfigVersion));
        File.SetString(SectionMenu, TEXT("Vehicle"), *GetVehicle(State).Id);
        File.SetString(SectionMenu, TEXT("Paint"), *GetPaint(State).Id);
        for (const auto& Pair : State.PaintByVehicle)
            if (Pair.Key != GetVehicle(State).Id)
                File.SetString(TEXT("VehiclePaint"), *Pair.Key, *Pair.Value);
        File.SetString(SectionMenu, TEXT("Track"), *GetTrack(State).Id);
        File.SetString(SectionMenu, TEXT("Variation"), *GetVariation(State).Id);
        File.SetString(SectionMenu, TEXT("MapView"), *MapViewId(State.MapView));
        File.SetString(SectionMenu, TEXT("RaceMode"), *RaceModeId(State.RaceMode));
        File.SetString(SectionMenu, TEXT("AICount"), *FString::FromInt(EffectiveAICount(State)));
        File.SetString(SectionMenu, TEXT("LapCount"), *FString::FromInt(State.LapCount));
        File.SetString(SectionMenu, TEXT("CustomAILineup"), State.bUseCustomAILineup ? TEXT("true") : TEXT("false"));
        File.SetString(SectionMenu, TEXT("AIVehiclePool"), *SerializeAIVehiclePool(State.bUseCustomAILineup ? State.AIVehiclePoolMask : 0u));
        File.SetString(SectionMenu, TEXT("AIVehicleSlots"), State.bUseCustomAILineup ? *SerializeAIVehicleSlots(State.AIVehicleSlots) : TEXT(""));
        File.SetString(SectionMenu, TEXT("TimeOfDay"), TourAtmosphere::TimeOfDaySettingId(State.TimeOfDaySetting));
        File.SetString(SectionMenu, TEXT("Weather"), TourAtmosphere::WeatherId(State.Weather));
        File.SetString(SectionMenu, TEXT("TireCompound"), TourAtmosphere::TireCompoundSettingId(State.TireCompound));
        File.SetString(SectionSettings, TEXT("Command"), SettingsCommand.IsEmpty() ? TEXT("") : *SettingsCommand);
        return File.Write(Path, false, TEXT("; UnrealTour main menu selections (generated)\n"));
    }

    void ApplyConfig(FMenuState& State, const FConfigValues& Layer)
    {
        if (!Layer.Vehicle.IsEmpty())
        {
            int32 Found = INDEX_NONE;
            const TArray<FVehicleEntry>& List = Vehicles();
            for (int32 I = 0; I < List.Num(); ++I)
            {
                if (List[I].Id.Equals(Layer.Vehicle, ESearchCase::IgnoreCase) ||
                    List[I].RegistryId.Equals(Layer.Vehicle, ESearchCase::IgnoreCase))
                {
                    Found = I;
                    break;
                }
            }
            if (Found == INDEX_NONE)
            {
                if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(Layer.Vehicle))
                {
                    for (int32 I = 0; I < List.Num(); ++I)
                    {
                        if (List[I].RegistryId.Equals(Reg->Id, ESearchCase::IgnoreCase))
                        {
                            Found = I;
                            break;
                        }
                    }
                }
            }
            if (Found != INDEX_NONE)
            {
                MoveVehicle(State, Found - State.Vehicle);
            }
        }
        State.PaintByVehicle.Append(Layer.PaintByVehicle);
        if (!Layer.Paint.IsEmpty())
        {
            const FVehicleEntry& Vehicle = GetVehicle(State);
            TArray<FString> Ids;
            for (const FPaintVariant& Paint : Vehicle.Paints) Ids.Add(Paint.Id);
            const int32 Found = FindId(Ids, Layer.Paint);
            if (Found != INDEX_NONE) State.Paint = Found;
        }
        if (!Layer.Track.IsEmpty())
        {
            TArray<FString> Ids;
            for (const FTrackEntry& Entry : Tracks()) Ids.Add(Entry.Id);
            int32 Found = FindId(Ids, Layer.Track);
            if (Found == INDEX_NONE)
            {
                if (const TourTrackRegistry::FTourTrackDescriptor* Reg = TourTrackRegistry::Find(Layer.Track))
                {
                    Found = FindId(Ids, Reg->TrackId.ToString());
                }
            }
            if (Found != INDEX_NONE)
            {
                State.Track = Found;
                State.Variation = WrapIndex(State.Variation, GetTrack(State).Variations.Num());
            }
        }
        if (!Layer.Variation.IsEmpty())
        {
            const FTrackEntry& Track = GetTrack(State);
            TArray<FString> Ids;
            for (const FTrackVariant& Variant : Track.Variations) Ids.Add(Variant.Id);
            const int32 Found = FindId(Ids, Layer.Variation);
            if (Found != INDEX_NONE) State.Variation = Found;
        }
        if (!Layer.MapView.IsEmpty())
        {
            EMapView View = EMapView::Orbit;
            if (ParseMapView(Layer.MapView, View)) State.MapView = View;
        }
        if (!Layer.RaceMode.IsEmpty())
        {
            ERaceMode Mode = ERaceMode::Race;
            if (ParseRaceMode(Layer.RaceMode, Mode))
            {
                SetRaceMode(State, Mode);
                if (IsLegacySoloAlias(Layer.RaceMode) && Layer.AICount.IsEmpty())
                    SetAICount(State, 0);
            }
        }
        if (!Layer.AICount.IsEmpty() && Layer.AICount.IsNumeric())
        {
            const int32 ParsedCount = FCString::Atoi(*Layer.AICount);
            if (ParsedCount >= 2 && State.RaceMode == ERaceMode::Qualifying)
            {
                UE_LOG(LogTemp, Warning, TEXT("TOUR MENU Qualifying mode allows 0-1 AI only; auto-upgrading to Race mode with %d AI"),
                    ParsedCount);
            }
            SetAICount(State, ParsedCount);
        }
        if (!Layer.LapCount.IsEmpty() && Layer.LapCount.IsNumeric())
        {
            SetLapCount(State, FCString::Atoi(*Layer.LapCount));
        }
        bool bHasParsedPool = false;
        if (!Layer.AIVehiclePool.IsEmpty())
        {
            const uint32 ParsedPool = ParseAIVehiclePool(Layer.AIVehiclePool);
            if (ParsedPool != 0u)
            {
                State.AIVehiclePoolMask = ParsedPool;
                bHasParsedPool = true;
            }
        }
        bool bHasParsedSlots = false;
        if (!Layer.AIVehicleSlots.IsEmpty())
        {
            TArray<ETourVehicleId> ParsedSlots = ParseAIVehicleSlots(Layer.AIVehicleSlots);
            if (!ParsedSlots.IsEmpty())
            {
                State.AIVehicleSlots = MoveTemp(ParsedSlots);
                EnsureAIVehicleSlotsInitialized(State);
                bHasParsedSlots = true;
            }
        }
        if (!Layer.CustomAILineup.IsEmpty())
        {
            bool bParsedCustom = false;
            if (ParseBoolFlag(Layer.CustomAILineup, bParsedCustom))
            {
                State.bUseCustomAILineup = bParsedCustom;
                if (bParsedCustom)
                {
                    if (!bHasParsedSlots && bHasParsedPool)
                    {
                        AutoFillAIVehiclesFromPool(State, false);
                    }
                    else
                    {
                        EnsureAIVehicleSlotsInitialized(State);
                    }
                }
            }
        }
        else if (bHasParsedSlots)
        {
            State.bUseCustomAILineup = true;
        }
        else if (bHasParsedPool)
        {
            State.bUseCustomAILineup = true;
            AutoFillAIVehiclesFromPool(State, false);
        }
        if (!Layer.TimeOfDay.IsEmpty())
        {
            ETourTimeOfDaySetting ParsedTod = ETourTimeOfDaySetting::Auto;
            if (TourAtmosphere::ParseTimeOfDaySetting(Layer.TimeOfDay, ParsedTod))
            {
                State.TimeOfDaySetting = ParsedTod;
            }
        }
        if (!Layer.Weather.IsEmpty())
        {
            ETourWeather ParsedWeather = ETourWeather::Clear;
            if (TourAtmosphere::ParseWeather(Layer.Weather, ParsedWeather))
            {
                State.Weather = ParsedWeather;
            }
        }
        if (!Layer.TireCompound.IsEmpty())
        {
            ETourTireCompoundSetting ParsedTire = ETourTireCompoundSetting::Auto;
            if (TourAtmosphere::ParseTireCompoundSetting(Layer.TireCompound, ParsedTire))
            {
                State.TireCompound = ParsedTire;
            }
        }
        if (!Layer.WeatherRate.IsEmpty())
        {
            ETourWeatherRate ParsedRate = ETourWeatherRate::Auto;
            if (TourAtmosphere::ParseWeatherRate(Layer.WeatherRate, ParsedRate))
            {
                State.WeatherRate = ParsedRate;
            }
        }
        if (!Layer.WeatherSeed.IsEmpty() && Layer.WeatherSeed.IsNumeric())
        {
            const uint32 ParsedSeed = static_cast<uint32>(FCString::Strtoui64(*Layer.WeatherSeed, nullptr, 10));
            SetWeatherSeed(State, ParsedSeed);
        }
    }

    void ResolveConfig(FMenuState& State, const FConfigValues& Defaults, const FConfigValues& User,
                       const FConfigValues& Cli, FString* OutSettingsCommand, const TCHAR* CmdLineOverride)
    {
        State = FMenuState();
        ApplyConfig(State, Defaults);
        FConfigValues MigratedUser = User;
        MigrateLegacyUserConfig(MigratedUser);
        ApplyConfig(State, MigratedUser);
        ApplyConfig(State, Cli);
        RefreshResolvedAutoTimeOfDay(State, CmdLineOverride);
        if (OutSettingsCommand)
        {
            *OutSettingsCommand = !User.SettingsCommand.IsEmpty() ? User.SettingsCommand : Defaults.SettingsCommand;
        }
    }

    FConfigValues CliConfigFrom(const TCHAR* Cmd)
    {
        FConfigValues Values;
        if (!Cmd || !*Cmd) return Values;
        if (!FParse::Value(Cmd, TEXT("TourCar="), Values.Vehicle) || Values.Vehicle.IsEmpty())
            FParse::Value(Cmd, TEXT("TourVehicle="), Values.Vehicle);
        FParse::Value(Cmd, TEXT("TourPaint="), Values.Paint);
        if (!FParse::Value(Cmd, TEXT("TourTrack="), Values.Track) || Values.Track.IsEmpty())
            FParse::Value(Cmd, TEXT("Track="), Values.Track);
        FParse::Value(Cmd, TEXT("TourVariation="), Values.Variation);
        FParse::Value(Cmd, TEXT("TourMapView="), Values.MapView);
        FParse::Value(Cmd, TEXT("TourRaceMode="), Values.RaceMode);
        if (Values.RaceMode.IsEmpty() && FParse::Param(Cmd, TEXT("TourSpectate")))
            Values.RaceMode = TEXT("spectate");
        int32 ParsedAiCount = -1;
        if (FParse::Value(Cmd, TEXT("TourAICount="), ParsedAiCount))
            Values.AICount = FString::FromInt(ParsedAiCount);
        int32 ParsedLaps = -1;
        if (FParse::Value(Cmd, TEXT("TourLaps="), ParsedLaps) && ParsedLaps >= 0)
            Values.LapCount = FString::FromInt(ParsedLaps);
        FParse::Value(Cmd, TEXT("TourCustomAILineup="), Values.CustomAILineup);
        FParse::Value(Cmd, TEXT("TourAIVehiclePool="), Values.AIVehiclePool, false);
        FParse::Value(Cmd, TEXT("TourAIVehicleSlots="), Values.AIVehicleSlots, false);
        // Single-source atmosphere/weather/tire CLI parser shared with TourMode.cpp.
        const TourAtmosphere::FTourAtmosphereCliOverrides AtmosCli = TourAtmosphere::ParseAtmosphereCliOverrides(Cmd);
        if (AtmosCli.bHasTimeOfDay)
            Values.TimeOfDay = TourAtmosphere::TimeOfDaySettingId(AtmosCli.TimeOfDay);
        if (AtmosCli.bHasWeather)
            Values.Weather = TourAtmosphere::WeatherId(AtmosCli.Weather);
        if (AtmosCli.bHasTireCompound)
            Values.TireCompound = TourAtmosphere::TireCompoundSettingId(AtmosCli.TireCompound);
        if (AtmosCli.bHasWeatherRate)
            Values.WeatherRate = TourAtmosphere::WeatherRateId(AtmosCli.WeatherRate);
        if (AtmosCli.bHasWeatherSeed)
            Values.WeatherSeed = FString::Printf(TEXT("%u"), AtmosCli.WeatherSeed);
        return Values;
    }

    FConfigValues CliConfig()
    {
        return CliConfigFrom(FCommandLine::Get());
    }

    FString DefaultMenuConfigPath()
    {
        return FPaths::ProjectConfigDir() / TEXT("DefaultMenu.ini");
    }

    FString UserMenuConfigPath()
    {
        return FPaths::ProjectSavedDir() / TEXT("Config") / TEXT("MainMenu.ini");
    }

    void LoadMenuState(FMenuState& State, FString* OutSettingsCommand)
    {
        const FConfigValues Defaults = ReadConfigFile(DefaultMenuConfigPath());
        const FConfigValues User = ReadConfigFile(UserMenuConfigPath());
        const FConfigValues Cli = CliConfig();
        ResolveConfig(State, Defaults, User, Cli, OutSettingsCommand);
        State.Clock = 0.;
        State.Status.Reset();
        State.StatusUntil = -1.;
    }

    bool SaveMenuState(const FMenuState& State, const FString& SettingsCommand)
    {
        return WriteUserConfig(UserMenuConfigPath(), State, SettingsCommand);
    }
}
