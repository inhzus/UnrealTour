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
                Entry.WheelbaseM = Reg.WheelbaseM;
                Entry.MassKg = Reg.MassKg;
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
                    Entry.PeakPowerKw = Reg.PeakPowerW * 0.001;
                    Entry.RatedPowerKw = Entry.PeakPowerKw;
                    Entry.MotorPowerKw = 0.;
                    Entry.TorqueNm = Reg.PeakTorqueNm;
                    Entry.BatteryKwh = 0.;
                    Entry.InitialSoc = 0.;
                }

                Entry.Paints.Reserve(Reg.Paints.Num());
                for (const TourVehicleRegistry::FVehiclePaintDescriptor& Paint : Reg.Paints)
                {
                    Entry.Paints.Add({
                        Paint.Id, Paint.Name, Paint.Color,
                        Paint.Metallic, Paint.Roughness, Paint.Coat, Paint.CoatRoughness
                    });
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
                if (Desc->CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
                {
                    Entry.CharacterSummary = TEXT("Ardennes forest roller-coaster · 102.2 m relief · high-speed climbs");
                    Entry.Highlights = {
                        {TEXT("T2–T4"),   TEXT("Eau Rouge / Raidillon"), TEXT("245+ km/h compression into 16.8% blind climb")},
                        {TEXT("T4–T5"),   TEXT("Kemmel Straight"),       TEXT("Full-throttle slipstream into heavy braking")},
                        {TEXT("T5–T7"),   TEXT("Les Combes"),            TEXT("102.2 m summit R–L–R chicane onto Malmedy")},
                        {TEXT("T10–T11"), TEXT("Pouhon"),                TEXT("Fast double-apex downhill left; commit early")},
                        {TEXT("T16–T17"), TEXT("Blanchimont"),           TEXT("Flat-out left sweep; watch outer exit kerb")},
                        {TEXT("T18–T19"), TEXT("Bus Stop Chicane"),      TEXT("Heavy trail-brake final chicane onto S/F")},
                    };
                }
                else
                {
                    Entry.CharacterSummary = TEXT("High-downforce British GP classic · fast aero sweeps · rapid Esses");
                    Entry.Highlights = {
                        {TEXT("T1–T2"),   TEXT("Abbey / Farm"),          TEXT("High-speed right-left entry; carry apex speed")},
                        {TEXT("T3–T5"),   TEXT("Village / The Loop"),    TEXT("Technical infield sequence onto Wellington")},
                        {TEXT("T6–T7"),   TEXT("Brooklands / Luffield"), TEXT("Trail-brake left into long opening right")},
                        {TEXT("T9"),      TEXT("Copse"),                 TEXT("250+ km/h aero commitment right-hander")},
                        {TEXT("T10–T14"), TEXT("Maggotts / Becketts"),   TEXT("Rapid L–R–L–R Esses; prioritize Chapel exit")},
                        {TEXT("T15–T18"), TEXT("Stowe / Vale / Club"),   TEXT("Late-brake sweeping right to final chicane")},
                    };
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
        if (TourLoc::IsChinese())
        {
            if (Id == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
            {
                static const TCHAR* SpaCaps[3] = {
                    TEXT("Eau Rouge & Raidillon \u722C\u5761"),
                    TEXT("\u65AF\u5E15\u8D5B\u9053\u5168\u666F"),
                    TEXT("Pouhon \u53CC\u5F2F\u5FC3")
                };
                return SpaCaps[ViewIdx];
            }
            static const TCHAR* SilverCaps[3] = {
                TEXT("\u6C49\u5BC6\u5C14\u987F\u76F4\u9053 \u00B7 The Wing"),
                TEXT("\u94F6\u77F3 GP \u5168\u666F"),
                TEXT("Maggotts & Becketts \u8FDE\u7EED\u5F2F")
            };
            return SilverCaps[ViewIdx];
        }
        const TCHAR* RawCaption = TourTrackRegistry::ById(Id).ShowcaseCameras[ViewIdx].Caption;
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
            case EFocus::Difficulty: return TourLoc::Pick(TEXT("Difficulty"), TEXT("AI \u96BE\u5EA6"));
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
        return Vehicle.Drivetrain;
    }

    FString LocalizedPaintName(const FPaintVariant& Paint)
    {
        if (!TourLoc::IsChinese()) return Paint.Name;
        if (Paint.Id == TEXT("lightning-yellow")) return TEXT("\u95EA\u7535\u9EC4");
        if (Paint.Id == TEXT("space-silver")) return TEXT("\u592A\u7A7A\u94F6");
        if (Paint.Id == TEXT("pearl-white")) return TEXT("\u73CD\u73E0\u767D");
        if (Paint.Id == TEXT("obsidian-black")) return TEXT("\u66DC\u77F3\u9ED1");
        if (Paint.Id == TEXT("ferrari-red")) return TEXT("\u6CD5\u62C9\u5229\u7EA2");
        if (Paint.Id == TEXT("guards-red")) return TEXT("\u536B\u58EB\u7EA2");
        if (Paint.Id == TEXT("shark-blue")) return TEXT("\u9CA8\u9C7C\u84DD");
        if (Paint.Id == TEXT("racing-yellow")) return TEXT("\u7ADE\u901F\u9EC4");
        if (Paint.Id == TEXT("gt-silver")) return TEXT("GT \u94F6");
        if (Paint.Id == TEXT("carrara-white")) return TEXT("\u5361\u62C9\u62C9\u767D");
        // Keep iconic racing liveries (Iron Dames #83, AO Racing #80 Rexy, Roxy #77 Pink)
        // and authentic Italian factory paint names untouched.
        return Paint.Name;
    }

    FString LocalizedTrackName(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.Name;
        if (Track.CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
            return TEXT("\u65AF\u5E15\u8D5B\u9053");
        if (Track.CircuitId == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
            return TEXT("\u94F6\u77F3\u8D5B\u9053 GP");
        return Track.Name;
    }

    FString LocalizedTrackCountry(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.CountryTag;
        if (Track.CountryTag.Equals(TEXT("UK"), ESearchCase::IgnoreCase)) return TEXT("\u82F1\u56FD");
        if (Track.CountryTag.Equals(TEXT("BELGIUM"), ESearchCase::IgnoreCase)) return TEXT("\u6BD4\u5229\u65F6");
        return Track.CountryTag;
    }

    FString LocalizedTrackLayoutTag(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.LayoutTag;
        if (Track.LayoutTag.Equals(TEXT("GRAND PRIX"), ESearchCase::IgnoreCase)) return TEXT("GP \u8D5B\u9053");
        return Track.LayoutTag; // Keep "FIA 24H GP" authentic!
    }

    FString LocalizedTrackVariationName(const FTrackVariant& Var)
    {
        if (!TourLoc::IsChinese()) return Var.Name;
        if (Var.Id == TEXT("gp-2024")) return TEXT("2024 \u5927\u5956\u8D5B\u5E03\u5C40");
        if (Var.Id == TEXT("gp-24h")) return TEXT("FIA GT3 24 \u5C0F\u65F6\u5927\u5956\u8D5B\u5E03\u5C40");
        return Var.Name;
    }

    FString LocalizedTrackDirection(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.Direction;
        if (Track.Direction.Equals(TEXT("Clockwise"), ESearchCase::IgnoreCase)) return TEXT("\u987A\u65F6\u9488");
        return Track.Direction;
    }

    FString LocalizedTrackSummary(const FTrackEntry& Track)
    {
        if (!TourLoc::IsChinese()) return Track.CharacterSummary;
        if (Track.CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
            return TEXT("\u963F\u767B\u68EE\u6797\u8FC7\u5C71\u8F66\u8D5B\u9053 \u00B7 102.2 m \u6D77\u62D4\u843D\u5DEE \u00B7 \u9AD8\u901F\u722C\u5761");
        if (Track.CircuitId == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
            return TEXT("\u9AD8\u4E0B\u538B\u529B\u82F1\u56FD\u5927\u5956\u8D5B\u7ECF\u5178\u8D5B\u9053 \u00B7 \u9AD8\u901F\u6C14\u52A8\u5F2F \u00B7 \u8FDE\u7EED S \u5F2F");
        return Track.CharacterSummary;
    }

    FString LocalizedCornerNote(const FTrackEntry& Track, int32 HighlightIndex)
    {
        if (!Track.Highlights.IsValidIndex(HighlightIndex)) return FString();
        if (!TourLoc::IsChinese()) return Track.Highlights[HighlightIndex].Note;
        if (Track.CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
        {
            static const TCHAR* SpaNotes[6] = {
                TEXT("245+ km/h \u8C37\u5E95\u538B\u7F29\u63A5 16.8% \u76F2\u9876\u722C\u5761"),
                TEXT("\u5168\u6CB9\u95E8\u5C3E\u6D41\u5927\u76F4\u9053\uFF0C\u672B\u7AEF\u91CD\u5239\u8D85\u8F66\u70B9"),
                TEXT("102.2 m \u6700\u9AD8\u70B9\u53F3\u5DE6\u53F3\u7EC4\u5408\u5F2F\u63A5 Malmedy"),
                TEXT("\u9AD8\u901F\u4E0B\u5761\u53CC\u5F2F\u5FC3\u5DE6\u5F2F\uFF0C\u9700\u63D0\u524D\u5207\u5165"),
                TEXT("\u5168\u6CB9\u95E8\u9AD8\u901F\u5DE6\u5F2F\uFF0C\u7559\u610F\u51FA\u5F2F\u5916\u4FA7\u8DEF\u80A9"),
                TEXT("\u91CD\u5239\u5FAA\u8FF9\u5165\u5F2F\uFF0C\u63A5\u8D77\u7EC8\u70B9\u5927\u76F4\u9053")
            };
            if (HighlightIndex < 6) return SpaNotes[HighlightIndex];
        }
        else if (Track.CircuitId == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
        {
            static const TCHAR* SilverNotes[6] = {
                TEXT("\u9AD8\u901F\u53F3\u5DE6\u8FDE\u7EED\u5165\u5F2F\uFF0C\u4FDD\u6301\u5F2F\u5FC3\u901F\u5EA6"),
                TEXT("\u5185\u573A\u6280\u672F\u7EC4\u5408\u5F2F\uFF0C\u8854\u63A5\u60E0\u7075\u987F\u76F4\u9053"),
                TEXT("\u5E26\u5239\u5165\u5DE6\u5F2F\uFF0C\u8854\u63A5\u957F\u5F27\u5EA6\u53F3\u5F2F\u51FA\u5F2F"),
                TEXT("250+ km/h \u9AD8\u901F\u6C14\u52A8\u53F3\u5F2F\uFF0C\u8003\u9A8C\u4E0B\u538B\u529B"),
                TEXT("\u5FEB\u901F\u5DE6\u53F3\u8FDE\u7EED S \u5F2F\uFF0C\u91CD\u5728 Chapel \u51FA\u5F2F"),
                TEXT("\u665A\u5239\u8F66\u9AD8\u901F\u53F3\u5F2F\uFF0C\u63A5\u7EC8\u70B9\u524D\u7EC4\u5408\u5F2F")
            };
            if (HighlightIndex < 6) return SilverNotes[HighlightIndex];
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
            || !RaceMode.IsEmpty() || !AICount.IsEmpty() || !LapCount.IsEmpty();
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
    }

    void ResolveConfig(FMenuState& State, const FConfigValues& Defaults, const FConfigValues& User,
                       const FConfigValues& Cli, FString* OutSettingsCommand)
    {
        State = FMenuState();
        ApplyConfig(State, Defaults);
        FConfigValues MigratedUser = User;
        MigrateLegacyUserConfig(MigratedUser);
        ApplyConfig(State, MigratedUser);
        ApplyConfig(State, Cli);
        if (OutSettingsCommand)
        {
            *OutSettingsCommand = !User.SettingsCommand.IsEmpty() ? User.SettingsCommand : Defaults.SettingsCommand;
        }
    }

    FConfigValues CliConfig()
    {
        FConfigValues Values;
        const TCHAR* Cmd = FCommandLine::Get();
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
        return Values;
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
