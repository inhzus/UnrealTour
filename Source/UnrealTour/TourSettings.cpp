#include "TourSettings.h"
#include "Rendering/TourLookDev.h"
#include "Track/TourTrackRegistry.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourAssists.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourBrakeGrip.h"
#include "Vehicle/Physics/TourBrakeController.h"
#include "Vehicle/Physics/TourBrakeAero.h"
#include "Vehicle/Physics/TourBrakeDrivetrain.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"

namespace TourSettings
{
bool IsDlssUpscaler(EUpscaler Mode)
{
    return Mode == EUpscaler::DlssQuality || Mode == EUpscaler::DlssBalanced || Mode == EUpscaler::DlssPerformance;
}

static bool TryParseUpscaler(const FString& Raw, EUpscaler& Out)
{
    const FString Key = Raw.TrimStartAndEnd();
    if (Key.Equals(TEXT("Native"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("TSRNative"), ESearchCase::IgnoreCase) ||
        Key.Equals(TEXT("tsr_native"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("off"), ESearchCase::IgnoreCase))
    {
        Out = EUpscaler::Native;
        return true;
    }
    if (Key.Equals(TEXT("TSRQuality"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("tsr_quality"), ESearchCase::IgnoreCase))
    {
        Out = EUpscaler::TsrQuality;
        return true;
    }
    if (Key.Equals(TEXT("TSRBalanced"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("tsr_balanced"), ESearchCase::IgnoreCase))
    {
        Out = EUpscaler::TsrBalanced;
        return true;
    }
    if (Key.Equals(TEXT("DLSSQuality"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("dlss_quality"), ESearchCase::IgnoreCase))
    {
        Out = EUpscaler::DlssQuality;
        return true;
    }
    if (Key.Equals(TEXT("DLSSBalanced"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("dlss_balanced"), ESearchCase::IgnoreCase))
    {
        Out = EUpscaler::DlssBalanced;
        return true;
    }
    if (Key.Equals(TEXT("DLSSPerformance"), ESearchCase::IgnoreCase) || Key.Equals(TEXT("dlss_performance"), ESearchCase::IgnoreCase))
    {
        Out = EUpscaler::DlssPerformance;
        return true;
    }
    return false;
}

static EUpscaler ParseUpscaler(const FString& Value)
{
    EUpscaler Out = EUpscaler::Native;
    TryParseUpscaler(Value, Out);
    return Out;
}

static bool TryParseFrameGen(const FString& Raw, int32& Out)
{
    const FString Key = Raw.TrimStartAndEnd().ToLower();
    if (Key == TEXT("0") || Key == TEXT("off") || Key == TEXT("false") || Key == TEXT("no"))
    {
        Out = 0;
        return true;
    }
    if (Key == TEXT("2") || Key == TEXT("2x")) { Out = 2; return true; }
    if (Key == TEXT("3") || Key == TEXT("3x")) { Out = 3; return true; }
    if (Key == TEXT("4") || Key == TEXT("4x")) { Out = 4; return true; }
    return false;
}

static bool IsTsrDynamicAlias(const FString& Raw)
{
    const FString Key = Raw.TrimStartAndEnd();
    return Key.Equals(TEXT("TSRDynamic"), ESearchCase::IgnoreCase) ||
        Key.Equals(TEXT("tsr_dynamic"), ESearchCase::IgnoreCase) ||
        Key.Equals(TEXT("DynamicTSR"), ESearchCase::IgnoreCase) ||
        Key.Equals(TEXT("dynamic"), ESearchCase::IgnoreCase);
}

static void ClampDynamicResFields(int32& TargetFps, float& MinPct, float& MaxPct)
{
    TargetFps = FMath::Clamp(TargetFps, 30, 240);
    MinPct = FMath::IsFinite(MinPct) ? FMath::Clamp(MinPct, 50.f, 95.f) : 75.f;
    MaxPct = FMath::IsFinite(MaxPct) ? FMath::Clamp(MaxPct, MinPct, 100.f) : 100.f;
}

FUpscaling ReadDefaultGameUpscaling()
{
    FUpscaling Defaults;
    if (!GConfig) return Defaults;
    const TCHAR* Section = TEXT("Tour.Upscaling");
    FString Mode;
    GConfig->GetString(Section, TEXT("Mode"), Mode, GGameIni);
    if (IsTsrDynamicAlias(Mode))
    {
        Defaults.Mode = EUpscaler::Native;
        Defaults.bDynamicResolution = true;
    }
    else
    {
        Defaults.Mode = ParseUpscaler(Mode);
    }
    GConfig->GetBool(Section, TEXT("RayReconstruction"), Defaults.bRayReconstruction, GGameIni);
    GConfig->GetBool(Section, TEXT("Reflex"), Defaults.bReflex, GGameIni);
    GConfig->GetInt(Section, TEXT("FrameGeneration"), Defaults.FrameGeneration, GGameIni);
    GConfig->GetBool(Section, TEXT("DynamicRes"), Defaults.bDynamicResolution, GGameIni);
    GConfig->GetInt(Section, TEXT("DynamicResTargetFps"), Defaults.DynamicResTargetFps, GGameIni);
    GConfig->GetFloat(Section, TEXT("DynamicResMinPct"), Defaults.DynamicResMinScreenPercentage, GGameIni);
    GConfig->GetFloat(Section, TEXT("DynamicResMaxPct"), Defaults.DynamicResMaxScreenPercentage, GGameIni);
    if (Defaults.FrameGeneration < 2 || Defaults.FrameGeneration > 4) Defaults.FrameGeneration = 0;
    ClampDynamicResFields(Defaults.DynamicResTargetFps, Defaults.DynamicResMinScreenPercentage, Defaults.DynamicResMaxScreenPercentage);
    return Defaults;
}

FUpscaling ResolveUpscaling(const TCHAR* Args, const FUpscaling& Defaults)
{
    FUpscaling Out = Defaults;
    const TCHAR* Stream = Args ? Args : TEXT("");
    FString Value;
    if (FParse::Value(Stream, TEXT("TourUpscaler="), Value))
    {
        if (IsTsrDynamicAlias(Value))
        {
            Out.Mode = EUpscaler::Native;
            Out.bDynamicResolution = true;
        }
        else
        {
            Out.Mode = ParseUpscaler(Value);
        }
    }
    FParse::Bool(Stream, TEXT("TourRR="), Out.bRayReconstruction);
    FParse::Bool(Stream, TEXT("TourReflex="), Out.bReflex);
    if (!FParse::Bool(Stream, TEXT("TourDynamicRes="), Out.bDynamicResolution))
    {
        FParse::Bool(Stream, TEXT("TourDynRes="), Out.bDynamicResolution);
    }
    int32 ParsedTargetFps = 0;
    if (FParse::Value(Stream, TEXT("TourDynamicResTargetFps="), ParsedTargetFps))
    {
        Out.DynamicResTargetFps = ParsedTargetFps;
    }
    float ParsedMinPct = 0.f;
    if (FParse::Value(Stream, TEXT("TourDynamicResMinPct="), ParsedMinPct))
    {
        Out.DynamicResMinScreenPercentage = ParsedMinPct;
    }
    float ParsedMaxPct = 0.f;
    if (FParse::Value(Stream, TEXT("TourDynamicResMaxPct="), ParsedMaxPct))
    {
        Out.DynamicResMaxScreenPercentage = ParsedMaxPct;
    }
    if (FParse::Value(Stream, TEXT("TourFG="), Value))
    {
        int32 ParsedFg = 0;
        Out.FrameGeneration = TryParseFrameGen(Value, ParsedFg) ? ParsedFg : 0;
    }
    if (Out.FrameGeneration < 2 || Out.FrameGeneration > 4) Out.FrameGeneration = 0;
    ClampDynamicResFields(Out.DynamicResTargetFps, Out.DynamicResMinScreenPercentage, Out.DynamicResMaxScreenPercentage);
    return Out;
}

FUpscaling ReadUpscaling()
{
    return ResolveUpscaling(FCommandLine::Get(), ReadDefaultGameUpscaling());
}

FUpscalingCapabilities QueryUpscalingCapabilities()
{
    return FTourLookDev::QueryUpscalingCapabilities();
}

bool IsDLSSAvailable(FString* OutReason)
{
    const FUpscalingCapabilities Caps = QueryUpscalingCapabilities();
    if (OutReason) *OutReason = Caps.bDlssAvailable ? FString() : Caps.DlssUnavailableReason;
    return Caps.bDlssAvailable;
}

bool IsRRAvailable(FString* OutReason)
{
    const FUpscalingCapabilities Caps = QueryUpscalingCapabilities();
    if (OutReason) *OutReason = Caps.bRayReconstructionAvailable ? FString() : Caps.RayReconstructionUnavailableReason;
    return Caps.bRayReconstructionAvailable;
}

bool IsReflexAvailable(FString* OutReason)
{
    const FUpscalingCapabilities Caps = QueryUpscalingCapabilities();
    if (OutReason) *OutReason = Caps.bReflexAvailable ? FString() : Caps.ReflexUnavailableReason;
    return Caps.bReflexAvailable;
}

bool IsFGAvailable(FString* OutReason)
{
    const FUpscalingCapabilities Caps = QueryUpscalingCapabilities();
    if (OutReason) *OutReason = Caps.bFrameGenerationAvailable ? FString() : Caps.FrameGenerationUnavailableReason;
    return Caps.bFrameGenerationAvailable;
}

bool IsUpscalerModeAvailable(EUpscaler Mode, FString* OutReason)
{
    if (!IsDlssUpscaler(Mode))
    {
        if (OutReason) OutReason->Reset();
        return true;
    }
    const FUpscalingCapabilities Caps = QueryUpscalingCapabilities();
    if (!Caps.bDlssAvailable)
    {
        if (OutReason) *OutReason = Caps.DlssUnavailableReason;
        return false;
    }
    const bool bOk = (Mode == EUpscaler::DlssQuality && Caps.bDlssQualitySupported) ||
        (Mode == EUpscaler::DlssBalanced && Caps.bDlssBalancedSupported) ||
        (Mode == EUpscaler::DlssPerformance && Caps.bDlssPerformanceSupported);
    if (OutReason) *OutReason = bOk ? FString() : FString(TEXT("Selected DLSS quality mode not supported on this GPU"));
    return bOk;
}

bool IsFGMultiplierAvailable(int32 Multiplier, FString* OutReason)
{
    if (Multiplier == 0)
    {
        if (OutReason) OutReason->Reset();
        return true;
    }
    const FUpscalingCapabilities Caps = QueryUpscalingCapabilities();
    if (!Caps.bFrameGenerationAvailable)
    {
        if (OutReason) *OutReason = Caps.FrameGenerationUnavailableReason;
        return false;
    }
    const bool bOk = (Multiplier == 2 && Caps.bFg2xSupported) ||
        (Multiplier == 3 && Caps.bFg3xSupported) ||
        (Multiplier == 4 && Caps.bFg4xSupported);
    if (OutReason) *OutReason = bOk ? FString() : FString::Printf(TEXT("DLSS Frame Generation %dx not supported on this GPU"), Multiplier);
    return bOk;
}

ETcLevel QuantizeTcLevel(double TcLevel)
{
    if (!FMath::IsFinite(TcLevel) || TcLevel <= 0.05) return ETcLevel::Off;
    if (TcLevel <= 0.40) return ETcLevel::Low;
    if (TcLevel <= 0.70) return ETcLevel::Medium;
    return ETcLevel::High;
}

double TcLevelToScalar(ETcLevel Level)
{
    switch (Level)
    {
    case ETcLevel::Off:    return 0.00;
    case ETcLevel::Low:    return 0.25;
    case ETcLevel::Medium: return 0.55;
    case ETcLevel::High:   return 0.85;
    default:               return 0.25;
    }
}

double Tc2LevelForVehicle(ETcLevel Level, ETourVehicleId VehicleId)
{
    if (VehicleId == ETourVehicleId::Su7Ultra) return -1.0;

    // Clean per-vehicle TC2 calibration seam (Wave 1B physics replaces fallback cases for new GT3s).
    double LowTc2 = TourAssists::Constants::Gt3DefaultTc2Level;
    double MedTc2 = 0.65;
    double HighTc2 = 0.80;
    switch (VehicleId)
    {
    case ETourVehicleId::Porsche992Gt3R:
        LowTc2 = TourUltra::Porsche992DefaultTc2Level;
        MedTc2 = 0.60;
        HighTc2 = 0.75;
        break;
    case ETourVehicleId::MercedesAmgGt3Evo:
        LowTc2 = TourUltra::MercedesAmgDefaultTc2Level;
        MedTc2 = TourUltra::MercedesAmgMedTc2Level;
        HighTc2 = TourUltra::MercedesAmgHighTc2Level;
        break;
    case ETourVehicleId::BmwM4Gt3:
        LowTc2 = TourUltra::BmwM4DefaultTc2Level;
        MedTc2 = TourUltra::BmwM4MedTc2Level;
        HighTc2 = TourUltra::BmwM4HighTc2Level;
        break;
    case ETourVehicleId::McLaren720SGt3:
        LowTc2 = TourUltra::McLaren720SDefaultTc2Level;
        MedTc2 = TourUltra::McLaren720SMedTc2Level;
        HighTc2 = TourUltra::McLaren720SHighTc2Level;
        break;
    case ETourVehicleId::HuracanGt3:
    default:
        break;
    }

    switch (Level)
    {
    case ETcLevel::Off:    return 0.00;
    case ETcLevel::Low:    return LowTc2;
    case ETcLevel::Medium: return MedTc2;
    case ETcLevel::High:   return HighTc2;
    default:               return LowTc2;
    }
}

EEspLevel QuantizeEspLevel(double EscLevel)
{
    if (!FMath::IsFinite(EscLevel) || EscLevel <= 0.10) return EEspLevel::Off;
    if (EscLevel <= 0.55) return EEspLevel::Weak;
    return EEspLevel::Strong;
}

double EspLevelToScalar(EEspLevel Level)
{
    switch (Level)
    {
    case EEspLevel::Off:    return 0.00;
    case EEspLevel::Weak:   return 0.35;
    case EEspLevel::Strong: return 0.80;
    default:                return 0.35;
    }
}

bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, const FUpscalingCapabilities& Caps,
    bool /*bIsGT3*/, FString* OutReason)
{
    return IsSettingAvailable(Id, Draft, Caps, OutReason);
}

bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, const FUpscalingCapabilities& Caps, FString* OutReason)
{
    if (OutReason) OutReason->Reset();
    switch (Id)
    {
    case ESettingId::Upscaler:
        if (IsDlssUpscaler(Draft.Upscaler) && !Caps.bDlssAvailable)
        {
            if (OutReason) *OutReason = Caps.DlssUnavailableReason;
            return false;
        }
        return true;
    case ESettingId::Reflex:
        if (!Caps.bReflexAvailable)
        {
            if (OutReason) *OutReason = Caps.ReflexUnavailableReason;
            return false;
        }
        return true;
    case ESettingId::RayReconstruction:
        if (!Caps.bRayReconstructionAvailable)
        {
            if (OutReason) *OutReason = Caps.RayReconstructionUnavailableReason;
            return false;
        }
        if (!IsDlssUpscaler(Draft.Upscaler))
        {
            if (OutReason) *OutReason = TourLoc::Pick(
                TEXT("Requires a DLSS upscaler mode"),
                TEXT("\u9700\u8981\u5148\u542F\u7528 DLSS \u8D85\u5206\u6A21\u5F0F"));
            return false;
        }
        return true;
    case ESettingId::FrameGeneration:
        if (!Caps.bFrameGenerationAvailable)
        {
            if (OutReason) *OutReason = Caps.FrameGenerationUnavailableReason;
            return false;
        }
        return true;
    default:
        return true;
    }
}

bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, FString* OutReason)
{
    return IsSettingAvailable(Id, Draft, QueryUpscalingCapabilities(), OutReason);
}

namespace
{
    inline bool Nearly(double A, double B) { return FMath::IsNearlyEqual(A, B, 1.0e-6); }
    inline double ClampFinite(double V, double Lo, double Hi, double Fallback)
    {
        return FMath::Clamp(FMath::IsFinite(V) ? V : Fallback, Lo, Hi);
    }
    inline FString LowerTrim(const FString& In) { return In.TrimStartAndEnd().ToLower(); }

    TourAI::EDriverArchetype SanitizeArchetype(TourAI::EDriverArchetype Arch)
    {
        const int32 Idx = int32(Arch);
        return (Idx >= 0 && Idx < TourAI::DriverArchetypeCount) ? Arch : TourAI::EDriverArchetype::Balanced;
    }

    const TCHAR* ArchetypeIniKey(TourAI::EDriverArchetype Arch)
    {
        switch (SanitizeArchetype(Arch))
        {
        case TourAI::EDriverArchetype::ApexHunter:        return TEXT("ApexHunter");
        case TourAI::EDriverArchetype::PrecisionPace:     return TEXT("PrecisionPace");
        case TourAI::EDriverArchetype::DefensiveWall:     return TEXT("DefensiveWall");
        case TourAI::EDriverArchetype::TireWhisperer:     return TEXT("TireWhisperer");
        case TourAI::EDriverArchetype::SwitchbackArtist:  return TEXT("SwitchbackArtist");
        case TourAI::EDriverArchetype::QualifyingCharger: return TEXT("QualifyingCharger");
        case TourAI::EDriverArchetype::Opportunist:       return TEXT("Opportunist");
        case TourAI::EDriverArchetype::Balanced:
        default:                                          return TEXT("Balanced");
        }
    }

    bool ParseAiSlotKey(const FString& Key, int32& OutSlotIdx, bool& bOutIsDna)
    {
        if (!Key.StartsWith(TEXT("Slot"), ESearchCase::IgnoreCase)) return false;
        const FString Rest = Key.Mid(4);
        if (Rest.Len() < 4 || !FChar::IsDigit(Rest[0])) return false;
        const int32 SlotIdx = int32(Rest[0] - TEXT('0'));
        if (SlotIdx < 0 || SlotIdx >= FTourSettings::AiPersonalitySlotCount) return false;
        const FString Suffix = Rest.Mid(1);
        if (Suffix.Equals(TEXT("Archetype"), ESearchCase::IgnoreCase))
        {
            OutSlotIdx = SlotIdx;
            bOutIsDna = false;
            return true;
        }
        if (Suffix.Equals(TEXT("DNA"), ESearchCase::IgnoreCase))
        {
            OutSlotIdx = SlotIdx;
            bOutIsDna = true;
            return true;
        }
        return false;
    }

    bool ParseDriverDnaCsv(const FString& Value, TourAI::EDriverArchetype BaseArch, TourAI::FDriverDNA& OutDna)
    {
        TArray<FString> Parts;
        Value.ParseIntoArray(Parts, TEXT(","), true);
        if (Parts.Num() != 6) return false;
        double Vals[6] = {};
        for (int32 I = 0; I < 6; ++I)
        {
            const FString Tok = Parts[I].TrimStartAndEnd();
            if (Tok.IsEmpty()) return false;
            for (int32 C = 0; C < Tok.Len(); ++C)
            {
                const TCHAR Ch = Tok[C];
                if (!FChar::IsDigit(Ch) && Ch != TEXT('+') && Ch != TEXT('-') && Ch != TEXT('.') && Ch != TEXT('e') && Ch != TEXT('E'))
                    return false;
            }
            Vals[I] = FCString::Atod(*Tok);
            if (!FMath::IsFinite(Vals[I])) return false;
        }
        OutDna = TourAI::FDriverDNA::ForArchetype(SanitizeArchetype(BaseArch));
        OutDna.LineStyleVU = Vals[0];
        OutDna.BrakeAggression = Vals[1];
        OutDna.RacecraftBoldness = Vals[2];
        OutDna.DefenseCommitment = Vals[3];
        OutDna.PressureComposure = Vals[4];
        OutDna.TireManagement = Vals[5];
        OutDna = ClampDriverDNA(OutDna);
        return true;
    }

    bool IsNumericText(const FString& Text)
    {
        if (Text.IsEmpty()) return false;
        for (int32 I = 0; I < Text.Len(); ++I)
        {
            const TCHAR C = Text[I];
            if (!FChar::IsDigit(C) && C != TEXT('+') && C != TEXT('-') && C != TEXT('.') &&
                C != TEXT('e') && C != TEXT('E'))
                return false;
        }
        return true;
    }

    bool ParseBoolText(const FString& Raw, bool& Out)
    {
        const FString Text = LowerTrim(Raw);
        if (Text == TEXT("1") || Text == TEXT("true") || Text == TEXT("on") || Text == TEXT("yes"))
        {
            Out = true;
            return true;
        }
        if (Text == TEXT("0") || Text == TEXT("false") || Text == TEXT("off") || Text == TEXT("no"))
        {
            Out = false;
            return true;
        }
        return false;
    }

    struct FChoiceSet
    {
        TArray<FString> Keys;
        TArray<FString> Labels;
    };

    FChoiceSet MakeChoices(std::initializer_list<const TCHAR*> Keys, std::initializer_list<const TCHAR*> Labels)
    {
        FChoiceSet Out;
        for (const TCHAR* Key : Keys) Out.Keys.Add(Key);
        for (const TCHAR* Label : Labels) Out.Labels.Add(Label);
        return Out;
    }

    const FChoiceSet& GetChoices(ESettingId Id)
    {
        static const FChoiceSet Language = MakeChoices(
            {TEXT("en"), TEXT("zh-CN")},
            {TEXT("English"), TEXT("\u7B80\u4F53\u4E2D\u6587")});
        static const FChoiceSet AbsModeEn = MakeChoices(
            {TEXT("off"), TEXT("competition"), TEXT("default"), TEXT("strong")},
            {TEXT("OFF"), TEXT("RACE"), TEXT("DEFAULT"), TEXT("WET")});
        static const FChoiceSet AbsModeZh = MakeChoices(
            {TEXT("off"), TEXT("competition"), TEXT("default"), TEXT("strong")},
            {TEXT("\u5173"), TEXT("\u7ADE\u8D5B"), TEXT("\u6807\u51C6"), TEXT("\u96E8\u5730")});
        static const FChoiceSet TcEn = MakeChoices(
            {TEXT("off"), TEXT("low"), TEXT("medium"), TEXT("high")},
            {TEXT("OFF"), TEXT("LOW"), TEXT("MEDIUM"), TEXT("HIGH")});
        static const FChoiceSet TcZh = MakeChoices(
            {TEXT("off"), TEXT("low"), TEXT("medium"), TEXT("high")},
            {TEXT("\u5173"), TEXT("\u4F4E"), TEXT("\u4E2D"), TEXT("\u9AD8")});
        static const FChoiceSet EspEn = MakeChoices(
            {TEXT("off"), TEXT("weak"), TEXT("strong")},
            {TEXT("OFF"), TEXT("WEAK"), TEXT("STRONG")});
        static const FChoiceSet EspZh = MakeChoices(
            {TEXT("off"), TEXT("weak"), TEXT("strong")},
            {TEXT("\u5173"), TEXT("\u5F31"), TEXT("\u5F3A")});
        static const FChoiceSet CountersteerEn = MakeChoices(
            {TEXT("off"), TEXT("weak"), TEXT("strong")},
            {TEXT("OFF"), TEXT("WEAK"), TEXT("STRONG")});
        static const FChoiceSet CountersteerZh = MakeChoices(
            {TEXT("off"), TEXT("weak"), TEXT("strong")},
            {TEXT("\u5173"), TEXT("\u5F31"), TEXT("\u5F3A")});
        static const FChoiceSet BrakingAidEn = MakeChoices(
            {TEXT("off"), TEXT("hud_cue"), TEXT("auto_brake")},
            {TEXT("OFF"), TEXT("HUD CUE"), TEXT("AUTO-BRAKE")});
        static const FChoiceSet BrakingAidZh = MakeChoices(
            {TEXT("off"), TEXT("hud_cue"), TEXT("auto_brake")},
            {TEXT("\u5173"), TEXT("HUD \u63D0\u793A"), TEXT("\u81EA\u52A8\u5239\u8F66")});
        static const FChoiceSet DamageModeEn = MakeChoices(
            {TEXT("off"), TEXT("light"), TEXT("realistic")},
            {TEXT("Off"), TEXT("Light (Auto-Repair)"), TEXT("Realistic")});
        static const FChoiceSet DamageModeZh = MakeChoices(
            {TEXT("off"), TEXT("light"), TEXT("realistic")},
            {TEXT("\u5173\u95ED"), TEXT("\u8F7B\u5EA6\uFF08\u81EA\u52A8\u6062\u590D\uFF09"), TEXT("\u62DF\u771F")});
        static const FChoiceSet CameraEn = MakeChoices(
            {TEXT("close"), TEXT("far"), TEXT("hood"), TEXT("roof"), TEXT("onboard"), TEXT("bumper")},
            {TEXT("Close Chase (Default)"), TEXT("Far Chase"), TEXT("Hood"), TEXT("Roof Pod (T-Cam)"), TEXT("Roll-Cage Onboard"), TEXT("Bumper")});
        static const FChoiceSet CameraZh = MakeChoices(
            {TEXT("close"), TEXT("far"), TEXT("hood"), TEXT("roof"), TEXT("onboard"), TEXT("bumper")},
            {TEXT("\u8FD1\u666F\u8FFD\u5C3E (\u9ED8\u8BA4)"), TEXT("\u8FDC\u666F\u8FFD\u5C3E"), TEXT("\u673A\u76D6\u89C6\u89D2"),
             TEXT("\u8F66\u9876\u89C6\u89D2 (T-Cam)"), TEXT("\u9632\u6EDA\u67B6\u8F66\u8F7D"), TEXT("\u524D\u4FDD\u9669\u6760")});
        static const FChoiceSet HudProfileEn = MakeChoices(
            {TEXT("full"), TEXT("minimal"), TEXT("off")},
            {TEXT("Full (Default)"), TEXT("Minimal"), TEXT("Off")});
        static const FChoiceSet HudProfileZh = MakeChoices(
            {TEXT("full"), TEXT("minimal"), TEXT("off")},
            {TEXT("\u5B8C\u6574 (\u9ED8\u8BA4)"), TEXT("\u6781\u7B80"), TEXT("\u5173\u95ED")});
        static const FChoiceSet StandingsGapEn = MakeChoices(
            {TEXT("gap"), TEXT("int")},
            {TEXT("GAP (Leader)"), TEXT("INT (Interval)")});
        static const FChoiceSet StandingsGapZh = MakeChoices(
            {TEXT("gap"), TEXT("int")},
            {TEXT("GAP\uFF08\u843D\u540E\u5934\u8F66\uFF09"), TEXT("INT\uFF08\u4E0E\u524D\u8F66\u8F66\u8DDD\uFF09")});
        static const FChoiceSet PerfOverlayEn = MakeChoices(
            {TEXT("off"), TEXT("compact"), TEXT("detailed")},
            {TEXT("Off"), TEXT("Compact (Default)"), TEXT("Detailed")});
        static const FChoiceSet PerfOverlayZh = MakeChoices(
            {TEXT("off"), TEXT("compact"), TEXT("detailed")},
            {TEXT("\u5173"), TEXT("\u7CBE\u7B80 (\u9ED8\u8BA4)"), TEXT("\u8BE6\u7EC6")});
        static const FChoiceSet WindowEn = MakeChoices(
            {TEXT("default"), TEXT("fullscreen"), TEXT("windowed")},
            {TEXT("Launch Default"), TEXT("Fullscreen"), TEXT("Windowed")});
        static const FChoiceSet WindowZh = MakeChoices(
            {TEXT("default"), TEXT("fullscreen"), TEXT("windowed")},
            {TEXT("\u542F\u52A8\u9ED8\u8BA4"), TEXT("\u5168\u5C4F"), TEXT("\u7A97\u53E3\u5316")});
        static const FChoiceSet ResolutionEn = MakeChoices(
            {TEXT("default"), TEXT("1280x720"), TEXT("1600x900"), TEXT("1920x1080"), TEXT("2560x1440"), TEXT("3840x2160")},
            {TEXT("Launch Default (Native)"), TEXT("1280 x 720"), TEXT("1600 x 900"), TEXT("1920 x 1080"),
             TEXT("2560 x 1440"), TEXT("3840 x 2160")});
        static const FChoiceSet ResolutionZh = MakeChoices(
            {TEXT("default"), TEXT("1280x720"), TEXT("1600x900"), TEXT("1920x1080"), TEXT("2560x1440"), TEXT("3840x2160")},
            {TEXT("\u542F\u52A8\u9ED8\u8BA4 (\u539F\u751F)"), TEXT("1280 x 720"), TEXT("1600 x 900"), TEXT("1920 x 1080"),
             TEXT("2560 x 1440"), TEXT("3840 x 2160")});
        static const FChoiceSet FpsEn = MakeChoices(
            {TEXT("30"), TEXT("60"), TEXT("120"), TEXT("144"), TEXT("240"), TEXT("0")},
            {TEXT("30"), TEXT("60"), TEXT("120 (Default)"), TEXT("144"), TEXT("240"), TEXT("Unlimited")});
        static const FChoiceSet FpsZh = MakeChoices(
            {TEXT("30"), TEXT("60"), TEXT("120"), TEXT("144"), TEXT("240"), TEXT("0")},
            {TEXT("30"), TEXT("60"), TEXT("120 (\u9ED8\u8BA4)"), TEXT("144"), TEXT("240"), TEXT("\u65E0\u9650\u5236")});
        static const FChoiceSet QualityEn = MakeChoices(
            {TEXT("default"), TEXT("low"), TEXT("medium"), TEXT("high"), TEXT("epic"), TEXT("cinematic")},
            {TEXT("Engine Default"), TEXT("Low"), TEXT("Medium"), TEXT("High"), TEXT("Epic"), TEXT("Ultra")});
        static const FChoiceSet QualityZh = MakeChoices(
            {TEXT("default"), TEXT("low"), TEXT("medium"), TEXT("high"), TEXT("epic"), TEXT("cinematic")},
            {TEXT("\u5F15\u64CE\u9ED8\u8BA4"), TEXT("\u4F4E"), TEXT("\u4E2D"), TEXT("\u9AD8"), TEXT("\u53F2\u8BD7"), TEXT("\u6781\u81F4")});
        static const FChoiceSet UpscalerEn = MakeChoices(
            {TEXT("native"), TEXT("tsr_quality"), TEXT("tsr_balanced"),
             TEXT("dlss_quality"), TEXT("dlss_balanced"), TEXT("dlss_performance")},
            {TEXT("TSR Native (Default)"), TEXT("TSR Quality"), TEXT("TSR Balanced"),
             TEXT("DLSS Quality"), TEXT("DLSS Balanced"), TEXT("DLSS Performance")});
        static const FChoiceSet UpscalerZh = MakeChoices(
            {TEXT("native"), TEXT("tsr_quality"), TEXT("tsr_balanced"),
             TEXT("dlss_quality"), TEXT("dlss_balanced"), TEXT("dlss_performance")},
            {TEXT("TSR \u539F\u751F (\u9ED8\u8BA4)"), TEXT("TSR \u8D28\u91CF"), TEXT("TSR \u5E73\u8861"),
             TEXT("DLSS \u8D28\u91CF"), TEXT("DLSS \u5E73\u8861"), TEXT("DLSS \u6027\u80FD")});
        static const FChoiceSet FrameGenEn = MakeChoices(
            {TEXT("0"), TEXT("2"), TEXT("3"), TEXT("4")},
            {TEXT("Off (Default)"), TEXT("2x"), TEXT("3x"), TEXT("4x")});
        static const FChoiceSet FrameGenZh = MakeChoices(
            {TEXT("0"), TEXT("2"), TEXT("3"), TEXT("4")},
            {TEXT("\u5173 (\u9ED8\u8BA4)"), TEXT("2x"), TEXT("3x"), TEXT("4x")});
        static const FChoiceSet AiDifficultyEn = MakeChoices(
            {TEXT("low"), TEXT("medium"), TEXT("high")},
            {TEXT("Low"), TEXT("Medium (Default)"), TEXT("High")});
        static const FChoiceSet AiDifficultyZh = MakeChoices(
            {TEXT("low"), TEXT("medium"), TEXT("high")},
            {TEXT("\u4F4E"), TEXT("\u4E2D (\u9ED8\u8BA4)"), TEXT("\u9AD8")});
        static const FChoiceSet AiCapEn = MakeChoices(
            {TEXT("0"), TEXT("100"), TEXT("110"), TEXT("120"), TEXT("130"), TEXT("140"), TEXT("150"), TEXT("160"),
             TEXT("170"), TEXT("173")},
            {TEXT("Script Default"), TEXT("100 km/h"), TEXT("110 km/h"), TEXT("120 km/h"), TEXT("130 km/h"),
             TEXT("140 km/h"), TEXT("150 km/h"), TEXT("160 km/h"), TEXT("170 km/h"), TEXT("173 km/h")});
        static const FChoiceSet AiCapZh = MakeChoices(
            {TEXT("0"), TEXT("100"), TEXT("110"), TEXT("120"), TEXT("130"), TEXT("140"), TEXT("150"), TEXT("160"),
             TEXT("170"), TEXT("173")},
            {TEXT("\u9ED8\u8BA4\u65E0\u9650\u5236"), TEXT("100 km/h"), TEXT("110 km/h"), TEXT("120 km/h"), TEXT("130 km/h"),
             TEXT("140 km/h"), TEXT("150 km/h"), TEXT("160 km/h"), TEXT("170 km/h"), TEXT("173 km/h")});
        static const FChoiceSet WheelRotationEn = MakeChoices(
            {TEXT("360"), TEXT("540"), TEXT("720"), TEXT("900")},
            {TEXT("360 DEG"), TEXT("540 DEG (GT3 Default)"), TEXT("720 DEG"), TEXT("900 DEG")});
        static const FChoiceSet WheelRotationZh = MakeChoices(
            {TEXT("360"), TEXT("540"), TEXT("720"), TEXT("900")},
            {TEXT("360 DEG"), TEXT("540 DEG (GT3 \u9ED8\u8BA4)"), TEXT("720 DEG"), TEXT("900 DEG")});
        static const FChoiceSet AudioOutputEn = MakeChoices(
            {TEXT("headphones"), TEXT("speakers")},
            {TEXT("Headphones (Binaural)"), TEXT("Stereo Speakers / TV")});
        static const FChoiceSet AudioOutputZh = MakeChoices(
            {TEXT("headphones"), TEXT("speakers")},
            {TEXT("\u8033\u673A (\u53CC\u8033\u7A7A\u95F4)"), TEXT("\u7ACB\u4F53\u58F0\u97F3\u7BB1 / \u7535\u89C6")});
        static const FChoiceSet AudioDynamicRangeEn = MakeChoices(
            {TEXT("full_sim"), TEXT("living_room"), TEXT("night")},
            {TEXT("Full Sim (Default)"), TEXT("Living Room"), TEXT("Night")});
        static const FChoiceSet AudioDynamicRangeZh = MakeChoices(
            {TEXT("full_sim"), TEXT("living_room"), TEXT("night")},
            {TEXT("\u62DF\u771F\u5168\u52A8\u6001 (\u9ED8\u8BA4)"), TEXT("\u5BA2\u5385\u6A21\u5F0F"), TEXT("\u591C\u95F4\u6A21\u5F0F")});
        const bool bZh = TourLoc::IsChinese();
        switch (Id)
        {
        case ESettingId::Language: return Language;
        case ESettingId::AbsMode: return bZh ? AbsModeZh : AbsModeEn;
        case ESettingId::TcLevel: return bZh ? TcZh : TcEn;
        case ESettingId::EscLevel: return bZh ? EspZh : EspEn;
        case ESettingId::CountersteerAssist: return bZh ? CountersteerZh : CountersteerEn;
        case ESettingId::BrakingAid: return bZh ? BrakingAidZh : BrakingAidEn;
        case ESettingId::DamageMode: return bZh ? DamageModeZh : DamageModeEn;
        case ESettingId::CameraView: return bZh ? CameraZh : CameraEn;
        case ESettingId::Hud: return bZh ? HudProfileZh : HudProfileEn;
        case ESettingId::StandingsGapMode: return bZh ? StandingsGapZh : StandingsGapEn;
        case ESettingId::PerfOverlay: return bZh ? PerfOverlayZh : PerfOverlayEn;
        case ESettingId::WindowMode: return bZh ? WindowZh : WindowEn;
        case ESettingId::Resolution: return bZh ? ResolutionZh : ResolutionEn;
        case ESettingId::FpsCap: return bZh ? FpsZh : FpsEn;
        case ESettingId::Quality: return bZh ? QualityZh : QualityEn;
        case ESettingId::Upscaler: return bZh ? UpscalerZh : UpscalerEn;
        case ESettingId::FrameGeneration: return bZh ? FrameGenZh : FrameGenEn;
        case ESettingId::AiDifficulty: return bZh ? AiDifficultyZh : AiDifficultyEn;
        case ESettingId::AiSpeedCap: return bZh ? AiCapZh : AiCapEn;
        case ESettingId::AudioOutputMode: return bZh ? AudioOutputZh : AudioOutputEn;
        case ESettingId::AudioDynamicRange: return bZh ? AudioDynamicRangeZh : AudioDynamicRangeEn;
        case ESettingId::WheelRotationDeg: return bZh ? WheelRotationZh : WheelRotationEn;
        default: break;
        }
        static const FChoiceSet Empty;
        return Empty;
    }

    bool IsValidResolution(const FString& Value)
    {
        const FString Lower = LowerTrim(Value);
        for (const FString& Key : GetChoices(ESettingId::Resolution).Keys)
            if (Lower == Key) return true;
        return false;
    }

    bool IsValidFps(int32 Value)
    {
        return Value == 0 || Value == 30 || Value == 60 || Value == 120 || Value == 144 || Value == 240;
    }

    bool IsValidWheelRotation(int32 Value)
    {
        return Value == 360 || Value == 540 || Value == 720 || Value == 900;
    }

    const TCHAR* PhysicsKey(EPhysicsMode Mode) { return Mode == EPhysicsMode::Compat ? TEXT("compat") : TEXT("overhaul"); }
    const TCHAR* TcLevelKey(ETcLevel Level)
    {
        switch (Level)
        {
        case ETcLevel::Off:    return TEXT("off");
        case ETcLevel::Low:    return TEXT("low");
        case ETcLevel::Medium: return TEXT("medium");
        case ETcLevel::High:   return TEXT("high");
        default:               return TEXT("low");
        }
    }
    const TCHAR* EspLevelKey(EEspLevel Level)
    {
        switch (Level)
        {
        case EEspLevel::Off:    return TEXT("off");
        case EEspLevel::Weak:   return TEXT("weak");
        case EEspLevel::Strong: return TEXT("strong");
        default:                return TEXT("weak");
        }
    }
    const TCHAR* BrakingAidKey(EBrakingAid Mode)
    {
        switch (Mode)
        {
        case EBrakingAid::Off:       return TEXT("off");
        case EBrakingAid::HudCue:    return TEXT("hud_cue");
        case EBrakingAid::AutoBrake: return TEXT("auto_brake");
        default:                     return TEXT("hud_cue");
        }
    }
    const TCHAR* DamageModeKey(ETourDamageMode Mode)
    {
        switch (Mode)
        {
        case ETourDamageMode::Off:       return TEXT("off");
        case ETourDamageMode::Light:     return TEXT("light");
        case ETourDamageMode::Realistic: return TEXT("realistic");
        default:                         return TEXT("light");
        }
    }
    bool TryParseTcTier(const FString& Raw, ETcLevel& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("off")) { Out = ETcLevel::Off; return true; }
        if (Lower == TEXT("low")) { Out = ETcLevel::Low; return true; }
        if (Lower == TEXT("medium") || Lower == TEXT("med")) { Out = ETcLevel::Medium; return true; }
        if (Lower == TEXT("high")) { Out = ETcLevel::High; return true; }
        return false;
    }
    bool TryParseEspTier(const FString& Raw, EEspLevel& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("off")) { Out = EEspLevel::Off; return true; }
        if (Lower == TEXT("weak") || Lower == TEXT("low")) { Out = EEspLevel::Weak; return true; }
        if (Lower == TEXT("strong") || Lower == TEXT("high")) { Out = EEspLevel::Strong; return true; }
        return false;
    }
    bool TryParseBrakingAid(const FString& Raw, EBrakingAid& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("off") || Lower == TEXT("0")) { Out = EBrakingAid::Off; return true; }
        if (Lower == TEXT("hud_cue") || Lower == TEXT("hudcue") || Lower == TEXT("cue") ||
            Lower == TEXT("hud") || Lower == TEXT("1")) { Out = EBrakingAid::HudCue; return true; }
        if (Lower == TEXT("auto_brake") || Lower == TEXT("autobrake") || Lower == TEXT("auto") ||
            Lower == TEXT("2")) { Out = EBrakingAid::AutoBrake; return true; }
        return false;
    }
    bool TryParseDamageMode(const FString& Raw, ETourDamageMode& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("off") || Lower == TEXT("none") || Lower == TEXT("0"))
        {
            Out = ETourDamageMode::Off;
            return true;
        }
        if (Lower == TEXT("light") || Lower == TEXT("auto") || Lower == TEXT("auto_repair") ||
            Lower == TEXT("autorepair") || Lower == TEXT("1"))
        {
            Out = ETourDamageMode::Light;
            return true;
        }
        if (Lower == TEXT("realistic") || Lower == TEXT("full") || Lower == TEXT("sim") || Lower == TEXT("2"))
        {
            Out = ETourDamageMode::Realistic;
            return true;
        }
        return false;
    }
    const TCHAR* CountersteerAssistKey(ECountersteerAssist Mode) { return TourSteering::CountersteerAssistName(Mode); }
    const TCHAR* AiDifficultyKey(EAIDifficulty Difficulty)
    {
        return Difficulty == EAIDifficulty::Low ? TEXT("low")
            : Difficulty == EAIDifficulty::High ? TEXT("high") : TEXT("medium");
    }
    const TCHAR* CameraKey(ECameraView View)
    {
        switch (View)
        {
        case ECameraView::Far:     return TEXT("far");
        case ECameraView::Hood:    return TEXT("hood");
        case ECameraView::Roof:    return TEXT("roof");
        case ECameraView::Onboard: return TEXT("onboard");
        case ECameraView::Bumper:  return TEXT("bumper");
        case ECameraView::Close:
        default:                   return TEXT("close");
        }
    }

    bool TryParseCameraView(const FString& Raw, ECameraView& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("close")) { Out = ECameraView::Close; return true; }
        if (Lower == TEXT("far")) { Out = ECameraView::Far; return true; }
        if (Lower == TEXT("hood")) { Out = ECameraView::Hood; return true; }
        if (Lower == TEXT("roof") || Lower == TEXT("tcam") || Lower == TEXT("t-cam") || Lower == TEXT("roofpod")) { Out = ECameraView::Roof; return true; }
        if (Lower == TEXT("onboard") || Lower == TEXT("rollcage") || Lower == TEXT("roll-cage") || Lower == TEXT("cockpit")) { Out = ECameraView::Onboard; return true; }
        if (Lower == TEXT("bumper") || Lower == TEXT("nose")) { Out = ECameraView::Bumper; return true; }
        return false;
    }
    const TCHAR* HudProfileKey(EHudProfile Profile)
    {
        return Profile == EHudProfile::Minimal ? TEXT("minimal")
            : Profile == EHudProfile::Off ? TEXT("off") : TEXT("full");
    }
    bool TryParseHudProfile(const FString& Raw, EHudProfile& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("full") || Lower == TEXT("on") || Lower == TEXT("1") ||
            Lower == TEXT("true") || Lower == TEXT("yes") || Lower == TEXT("default"))
        {
            Out = EHudProfile::Full;
            return true;
        }
        if (Lower == TEXT("minimal") || Lower == TEXT("min") || Lower == TEXT("compact") ||
            Lower == TEXT("hood") || Lower == TEXT("2"))
        {
            Out = EHudProfile::Minimal;
            return true;
        }
        if (Lower == TEXT("off") || Lower == TEXT("0") || Lower == TEXT("false") ||
            Lower == TEXT("no") || Lower == TEXT("none"))
        {
            Out = EHudProfile::Off;
            return true;
        }
        return false;
    }
    const TCHAR* MfdPinnedPageKey(uint8 Page)
    {
        switch (Page)
        {
        case 1:  return TEXT("electronics");
        case 2:  return TEXT("tyres");
        case 3:  return TEXT("relative");
        case 4:  return TEXT("stint");
        default: return TEXT("off");
        }
    }
    bool TryParseMfdPinnedPage(const FString& Raw, uint8& Out)
    {
        const FString Lower = LowerTrim(Raw);
        if (Lower == TEXT("off") || Lower == TEXT("none") || Lower == TEXT("0"))
        {
            Out = 0;
            return true;
        }
        if (Lower == TEXT("electronics") || Lower == TEXT("elec") || Lower == TEXT("elc") || Lower == TEXT("1"))
        {
            Out = 1;
            return true;
        }
        if (Lower == TEXT("tyres") || Lower == TEXT("tyres_brakes") || Lower == TEXT("tires") ||
            Lower == TEXT("tyr") || Lower == TEXT("2"))
        {
            Out = 2;
            return true;
        }
        if (Lower == TEXT("relative") || Lower == TEXT("rel") || Lower == TEXT("3"))
        {
            Out = 3;
            return true;
        }
        if (Lower == TEXT("stint") || Lower == TEXT("stn") || Lower == TEXT("4"))
        {
            Out = 4;
            return true;
        }
        return false;
    }
    const TCHAR* PerfOverlayKey(EPerfOverlayMode Mode)
    {
        return Mode == EPerfOverlayMode::Off ? TEXT("off")
            : Mode == EPerfOverlayMode::Detailed ? TEXT("detailed") : TEXT("compact");
    }
    const TCHAR* WindowKey(ETourWindowMode Mode)
    {
        return Mode == ETourWindowMode::Fullscreen ? TEXT("fullscreen") : Mode == ETourWindowMode::Windowed ? TEXT("windowed") : TEXT("default");
    }
    const TCHAR* QualityKey(EQualityPreset Quality)
    {
        switch (Quality)
        {
        case EQualityPreset::Low: return TEXT("low");
        case EQualityPreset::Medium: return TEXT("medium");
        case EQualityPreset::High: return TEXT("high");
        case EQualityPreset::Epic: return TEXT("epic");
        case EQualityPreset::Cinematic: return TEXT("cinematic");
        default: return TEXT("default");
        }
    }
    const TCHAR* UpscalerKey(EUpscaler Mode)
    {
        switch (Mode)
        {
        case EUpscaler::TsrQuality: return TEXT("tsr_quality");
        case EUpscaler::TsrBalanced: return TEXT("tsr_balanced");
        case EUpscaler::DlssQuality: return TEXT("dlss_quality");
        case EUpscaler::DlssBalanced: return TEXT("dlss_balanced");
        case EUpscaler::DlssPerformance: return TEXT("dlss_performance");
        default: return TEXT("native");
        }
    }

    bool SetBoolField(FTourSettings& S, ESettingId Id, bool bValue)
    {
        switch (Id)
        {
        case ESettingId::ManualShiftMode: S.bManualShiftMode = bValue; return true;
        case ESettingId::ProximityRadar: S.bShowProximityRadar = bValue; return true;
        case ESettingId::SpectateBroadcastHud: S.bSpectateBroadcastHud = bValue; return true;
        case ESettingId::ManualCooldownLap: S.bManualCooldownLap = bValue; return true;
        case ESettingId::VSync: S.bVSync = bValue; return true;
        case ESettingId::Reflections: S.bReflections = bValue; return true;
        case ESettingId::Clouds: S.bClouds = bValue; return true;
        case ESettingId::Reflex:
            S.bReflex = bValue;
            if (!bValue) S.FrameGeneration = 0;
            return true;
        case ESettingId::RayReconstruction: S.bRayReconstruction = bValue; return true;
        case ESettingId::GamepadHaptics: S.bGamepadHaptics = bValue; return true;
        case ESettingId::FfbInvert: S.bFfbInvert = bValue; return true;
        default: return false;
        }
    }

    bool GetBoolField(const FTourSettings& S, ESettingId Id, bool& bOut)
    {
        switch (Id)
        {
        case ESettingId::ManualShiftMode: bOut = S.bManualShiftMode; return true;
        case ESettingId::ProximityRadar: bOut = S.bShowProximityRadar; return true;
        case ESettingId::SpectateBroadcastHud: bOut = S.bSpectateBroadcastHud; return true;
        case ESettingId::ManualCooldownLap: bOut = S.bManualCooldownLap; return true;
        case ESettingId::VSync: bOut = S.bVSync; return true;
        case ESettingId::Reflections: bOut = S.bReflections; return true;
        case ESettingId::Clouds: bOut = S.bClouds; return true;
        case ESettingId::Reflex: bOut = S.bReflex; return true;
        case ESettingId::RayReconstruction: bOut = S.bRayReconstruction; return true;
        case ESettingId::GamepadHaptics: bOut = S.bGamepadHaptics; return true;
        case ESettingId::FfbInvert: bOut = S.bFfbInvert; return true;
        default: return false;
        }
    }

    bool GetDoubleField(const FTourSettings& S, ESettingId Id, double& Out)
    {
        switch (Id)
        {
        case ESettingId::FovOffset: Out = S.FovOffsetDeg; return true;
        case ESettingId::HeightOffset: Out = S.HeightOffsetCm; return true;
        case ESettingId::HudSafeZoneMarginPct: Out = S.HudSafeZoneMarginPct; return true;
        case ESettingId::AudioMaster: Out = S.MasterVolume; return true;
        case ESettingId::AudioEngine: Out = S.EngineVolume; return true;
        case ESettingId::AudioRivals: Out = S.RivalVolume; return true;
        case ESettingId::AudioTires: Out = S.TireVolume; return true;
        case ESettingId::AudioWind: Out = S.WindVolume; return true;
        case ESettingId::AudioMenuMusic: Out = S.MenuMusicVolume; return true;
        case ESettingId::SteeringSensitivity: Out = S.SteeringSensitivity; return true;
        case ESettingId::SteeringCurve: Out = S.SteeringCurve; return true;
        case ESettingId::SteeringDeadzone: Out = S.SteeringDeadzone; return true;
        case ESettingId::BrakeGamma: Out = S.BrakeGamma; return true;
        case ESettingId::FfbGain: Out = S.FfbGain; return true;
        case ESettingId::FfbDamping: Out = S.FfbDamping; return true;
        case ESettingId::FfbRoadDetail: Out = S.FfbRoadDetail; return true;
        default: return false;
        }
    }

    bool SetDoubleField(FTourSettings& S, ESettingId Id, double Value)
    {
        switch (Id)
        {
        case ESettingId::FovOffset: S.FovOffsetDeg = Value; return true;
        case ESettingId::HeightOffset: S.HeightOffsetCm = Value; return true;
        case ESettingId::HudSafeZoneMarginPct: S.HudSafeZoneMarginPct = Value; return true;
        case ESettingId::AudioMaster: S.MasterVolume = Value; return true;
        case ESettingId::AudioEngine: S.EngineVolume = Value; return true;
        case ESettingId::AudioRivals: S.RivalVolume = Value; return true;
        case ESettingId::AudioTires: S.TireVolume = Value; return true;
        case ESettingId::AudioWind: S.WindVolume = Value; return true;
        case ESettingId::AudioMenuMusic: S.MenuMusicVolume = Value; return true;
        case ESettingId::SteeringSensitivity: S.SteeringSensitivity = Value; return true;
        case ESettingId::SteeringCurve: S.SteeringCurve = Value; return true;
        case ESettingId::SteeringDeadzone: S.SteeringDeadzone = Value; return true;
        case ESettingId::BrakeGamma: S.BrakeGamma = Value; return true;
        case ESettingId::FfbGain: S.FfbGain = Value; return true;
        case ESettingId::FfbDamping: S.FfbDamping = Value; return true;
        case ESettingId::FfbRoadDetail: S.FfbRoadDetail = Value; return true;
        default: return false;
        }
    }

    FString GetStringValue(const FTourSettings& S, ESettingId Id)
    {
        bool bBool = false;
        if (GetBoolField(S, Id, bBool)) return bBool ? TEXT("1") : TEXT("0");
        double Value = 0.0;
        if (GetDoubleField(S, Id, Value)) return FString::Printf(TEXT("%.4f"), Value);
        switch (Id)
        {
        case ESettingId::Language: return TourLoc::LanguageKey(S.Language);
        case ESettingId::AbsMode: return S.AbsMode;
        case ESettingId::TcLevel: return TcLevelKey(QuantizeTcLevel(S.TcLevel));
        case ESettingId::EscLevel:
            if (!S.bEscOverridden && Nearly(S.EscLevel, 0.35)) return TEXT("default");
            return EspLevelKey(QuantizeEspLevel(S.EscLevel));
        case ESettingId::CountersteerAssist: return CountersteerAssistKey(S.CountersteerAssist);
        case ESettingId::BrakingAid: return BrakingAidKey(S.GetBrakingAid());
        case ESettingId::DamageMode: return DamageModeKey(S.DamageMode);
        case ESettingId::AiDifficulty: return AiDifficultyKey(S.AiDifficulty);
        case ESettingId::AiSpeedCap: return FString::FromInt(S.AiSpeedCapKph);
        case ESettingId::CameraView: return CameraKey(S.CameraView);
        case ESettingId::Hud: return HudProfileKey(S.HudProfile);
        case ESettingId::StandingsGapMode: return (S.StandingsGapMode == 1) ? TEXT("int") : TEXT("gap");
        case ESettingId::PerfOverlay: return PerfOverlayKey(S.PerfOverlay);
        case ESettingId::WindowMode: return WindowKey(S.WindowMode);
        case ESettingId::Resolution: return S.Resolution;
        case ESettingId::FpsCap: return FString::FromInt(S.FpsCap);
        case ESettingId::Quality: return QualityKey(S.Quality);
        case ESettingId::Upscaler: return UpscalerKey(S.Upscaler);
        case ESettingId::FrameGeneration: return FString::FromInt(S.FrameGeneration);
        case ESettingId::AudioOutputMode:
            return (S.AudioOutputMode == EAudioOutputMode::Speakers) ? TEXT("speakers") : TEXT("headphones");
        case ESettingId::AudioDynamicRange:
            return (S.AudioDynamicRange == EAudioDynamicRange::LivingRoom) ? TEXT("living_room")
                : ((S.AudioDynamicRange == EAudioDynamicRange::Night) ? TEXT("night") : TEXT("full_sim"));
        case ESettingId::WheelRotationDeg: return FString::FromInt(S.WheelRotationDeg);
        default: return FString();
        }
    }

    bool SetStringValue(FTourSettings& S, ESettingId Id, const FString& Raw)
    {
        bool bBool = false;
        if (GetBoolField(S, Id, bBool))
        {
            if (!ParseBoolText(Raw, bBool)) return false;
            return SetBoolField(S, Id, bBool);
        }
        double Value = 0.0;
        if (GetDoubleField(S, Id, Value))
        {
            if (!IsNumericText(Raw)) return false;
            const double Parsed = FCString::Atod(*Raw);
            if (!FMath::IsFinite(Parsed)) return false;
            return SetDoubleField(S, Id, Parsed);
        }
        const FString Lower = LowerTrim(Raw);
        switch (Id)
        {
        case ESettingId::Language:
        {
            ETourLanguage Parsed = ETourLanguage::English;
            if (!TourLoc::TryParseLanguage(Raw, Parsed)) return false;
            S.Language = Parsed;
            return true;
        }
        case ESettingId::AbsMode:
        {
            if (Lower == TEXT("off") || Lower == TEXT("0"))
            {
                S.AbsMode = TEXT("off");
                S.bAbs = false;
                return true;
            }
            if (Lower == TEXT("competition") || Lower == TEXT("comp") || Lower == TEXT("race") || Lower == TEXT("1") ||
                Lower == TEXT("weak") || Lower == TEXT("low") || Lower == TEXT("sport") || Lower == TEXT("2"))
            {
                // Legacy "weak" / "sport" ABS map migrates cleanly to Race ("competition").
                S.AbsMode = TEXT("competition");
                S.bAbs = true;
                return true;
            }
            if (Lower == TEXT("default") || Lower == TEXT("balanced") || Lower == TEXT("3"))
            {
                S.AbsMode = TEXT("default");
                S.bAbs = true;
                return true;
            }
            if (Lower == TEXT("strong") || Lower == TEXT("high") || Lower == TEXT("wet") || Lower == TEXT("4"))
            {
                S.AbsMode = TEXT("strong");
                S.bAbs = true;
                return true;
            }
            return false;
        }
        case ESettingId::TcLevel:
        {
            ETcLevel Tier = ETcLevel::Low;
            if (TryParseTcTier(Lower, Tier))
            {
                S.TcLevel = TcLevelToScalar(Tier);
                S.Tc2Level = Tc2LevelForVehicle(Tier, ETourVehicleId::HuracanGt3);
                S.bTc2Overridden = false;
                return true;
            }
            if (IsNumericText(Raw))
            {
                const double Parsed = FCString::Atod(*Raw);
                if (!FMath::IsFinite(Parsed)) return false;
                Tier = QuantizeTcLevel(FMath::Clamp(Parsed, 0.0, 1.0));
                S.TcLevel = TcLevelToScalar(Tier);
                S.Tc2Level = Tc2LevelForVehicle(Tier, ETourVehicleId::HuracanGt3);
                S.bTc2Overridden = false;
                return true;
            }
            return false;
        }
        case ESettingId::EscLevel:
        {
            if (Lower == TEXT("default") || Lower == TEXT("auto"))
            {
                S.EscLevel = EspLevelToScalar(EEspLevel::Weak);
                S.bEscOverridden = false;
                return true;
            }
            EEspLevel Tier = EEspLevel::Weak;
            if (TryParseEspTier(Lower, Tier))
            {
                S.EscLevel = EspLevelToScalar(Tier);
                S.bEscOverridden = true;
                return true;
            }
            if (IsNumericText(Raw))
            {
                const double Parsed = FCString::Atod(*Raw);
                if (!FMath::IsFinite(Parsed)) return false;
                const double Clamped = FMath::Clamp(Parsed, 0.0, 1.0);
                if (Nearly(Clamped, 0.35))
                {
                    // Legacy untouched default 0.35 preserves authentic GT3 Off / SU7 Weak default.
                    S.EscLevel = EspLevelToScalar(EEspLevel::Weak);
                    S.bEscOverridden = false;
                }
                else
                {
                    S.EscLevel = EspLevelToScalar(QuantizeEspLevel(Clamped));
                    S.bEscOverridden = true;
                }
                return true;
            }
            return false;
        }
        case ESettingId::CountersteerAssist:
            if (Lower == TEXT("off") || Lower == TEXT("0")) { S.CountersteerAssist = ECountersteerAssist::Off; return true; }
            if (Lower == TEXT("weak") || Lower == TEXT("low") || Lower == TEXT("1")) { S.CountersteerAssist = ECountersteerAssist::Weak; return true; }
            if (Lower == TEXT("strong") || Lower == TEXT("high") || Lower == TEXT("2")) { S.CountersteerAssist = ECountersteerAssist::Strong; return true; }
            return false;
        case ESettingId::BrakingAid:
        {
            EBrakingAid Mode = EBrakingAid::HudCue;
            if (!TryParseBrakingAid(Lower, Mode)) return false;
            S.SetBrakingAid(Mode);
            return true;
        }
        case ESettingId::DamageMode:
        {
            ETourDamageMode Mode = ETourDamageMode::Light;
            if (!TryParseDamageMode(Lower, Mode)) return false;
            S.DamageMode = Mode;
            return true;
        }
        case ESettingId::AiDifficulty:
            if (Lower == TEXT("low") || Lower == TEXT("easy") || Lower == TEXT("0")) { S.AiDifficulty = EAIDifficulty::Low; return true; }
            if (Lower == TEXT("medium") || Lower == TEXT("med") || Lower == TEXT("normal") || Lower == TEXT("1")) { S.AiDifficulty = EAIDifficulty::Medium; return true; }
            if (Lower == TEXT("high") || Lower == TEXT("hard") || Lower == TEXT("pro") || Lower == TEXT("2")) { S.AiDifficulty = EAIDifficulty::High; return true; }
            return false;
        case ESettingId::AiSpeedCap:
        {
            if (!IsNumericText(Raw)) return false;
            const int32 Parsed = FCString::Atoi(*Raw);
            if (Parsed < 0) return false;
            S.AiSpeedCapKph = Parsed;
            return true;
        }
        case ESettingId::CameraView:
        {
            ECameraView ParsedView = ECameraView::Close;
            if (!TryParseCameraView(Lower, ParsedView)) return false;
            S.CameraView = ParsedView;
            return true;
        }
        case ESettingId::Hud:
        {
            EHudProfile Parsed = EHudProfile::Full;
            if (!TryParseHudProfile(Raw, Parsed)) return false;
            S.SetHudProfile(Parsed);
            return true;
        }
        case ESettingId::StandingsGapMode:
            if (Lower == TEXT("gap") || Lower == TEXT("0") || Lower == TEXT("leader"))
            {
                S.StandingsGapMode = 0;
                return true;
            }
            if (Lower == TEXT("int") || Lower == TEXT("interval") || Lower == TEXT("1"))
            {
                S.StandingsGapMode = 1;
                return true;
            }
            return false;
        case ESettingId::AudioOutputMode:
            if (Lower == TEXT("headphones") || Lower == TEXT("binaural") || Lower == TEXT("0"))
            {
                S.AudioOutputMode = EAudioOutputMode::Headphones;
                return true;
            }
            if (Lower == TEXT("speakers") || Lower == TEXT("stereo") || Lower == TEXT("tv") || Lower == TEXT("1"))
            {
                S.AudioOutputMode = EAudioOutputMode::Speakers;
                return true;
            }
            return false;
        case ESettingId::AudioDynamicRange:
            if (Lower == TEXT("full_sim") || Lower == TEXT("full") || Lower == TEXT("sim") || Lower == TEXT("0"))
            {
                S.AudioDynamicRange = EAudioDynamicRange::FullSim;
                return true;
            }
            if (Lower == TEXT("living_room") || Lower == TEXT("livingroom") || Lower == TEXT("tv") || Lower == TEXT("1"))
            {
                S.AudioDynamicRange = EAudioDynamicRange::LivingRoom;
                return true;
            }
            if (Lower == TEXT("night") || Lower == TEXT("late_night") || Lower == TEXT("2"))
            {
                S.AudioDynamicRange = EAudioDynamicRange::Night;
                return true;
            }
            return false;
        case ESettingId::PerfOverlay:
            if (Lower == TEXT("off") || Lower == TEXT("0") || Lower == TEXT("false")) { S.PerfOverlay = EPerfOverlayMode::Off; return true; }
            if (Lower == TEXT("compact") || Lower == TEXT("1") || Lower == TEXT("on") || Lower == TEXT("default")) { S.PerfOverlay = EPerfOverlayMode::Compact; return true; }
            if (Lower == TEXT("detailed") || Lower == TEXT("full") || Lower == TEXT("2")) { S.PerfOverlay = EPerfOverlayMode::Detailed; return true; }
            return false;
        case ESettingId::WindowMode:
            if (Lower == TEXT("default")) { S.WindowMode = ETourWindowMode::Default; return true; }
            if (Lower == TEXT("fullscreen")) { S.WindowMode = ETourWindowMode::Fullscreen; return true; }
            if (Lower == TEXT("windowed")) { S.WindowMode = ETourWindowMode::Windowed; return true; }
            return false;
        case ESettingId::Resolution:
            if (!IsValidResolution(Lower)) return false;
            S.Resolution = Lower;
            return true;
        case ESettingId::FpsCap:
        {
            if (!IsNumericText(Raw)) return false;
            const int32 Parsed = FCString::Atoi(*Raw);
            if (!IsValidFps(Parsed)) return false;
            S.FpsCap = Parsed;
            return true;
        }
        case ESettingId::Quality:
            if (Lower == TEXT("default")) { S.Quality = EQualityPreset::EngineDefault; return true; }
            if (Lower == TEXT("low")) { S.Quality = EQualityPreset::Low; return true; }
            if (Lower == TEXT("medium")) { S.Quality = EQualityPreset::Medium; return true; }
            if (Lower == TEXT("high")) { S.Quality = EQualityPreset::High; return true; }
            if (Lower == TEXT("epic")) { S.Quality = EQualityPreset::Epic; return true; }
            if (Lower == TEXT("cinematic") || Lower == TEXT("ultra")) { S.Quality = EQualityPreset::Cinematic; return true; }
            return false;
        case ESettingId::Upscaler:
        {
            EUpscaler Parsed = EUpscaler::Native;
            if (!TryParseUpscaler(Raw, Parsed)) return false;
            S.Upscaler = Parsed;
            return true;
        }
        case ESettingId::FrameGeneration:
        {
            int32 Parsed = 0;
            if (!TryParseFrameGen(Raw, Parsed)) return false;
            S.FrameGeneration = Parsed;
            if (Parsed > 0) S.bReflex = true;
            return true;
        }
        case ESettingId::WheelRotationDeg:
        {
            if (!IsNumericText(Raw)) return false;
            const int32 Parsed = FCString::Atoi(*Raw);
            if (!IsValidWheelRotation(Parsed)) return false;
            S.WheelRotationDeg = Parsed;
            return true;
        }
        default:
            return false;
        }
    }

    const TCHAR* const* SectionOrder(int32& OutCount)
    {
        static const TCHAR* const Sections[] = {
            TEXT("Interface"), TEXT("Physics"), TEXT("Brakes"), TEXT("Assists"), TEXT("Driving"), TEXT("AI"),
            TEXT("Camera"), TEXT("Display"), TEXT("Upscaling"), TEXT("Audio"), TEXT("Controls")
        };
        OutCount = UE_ARRAY_COUNT(Sections);
        return Sections;
    }

    int32 ChoiceIndex(ESettingId Id, const FString& Key)
    {
        const FChoiceSet& Set = GetChoices(Id);
        for (int32 I = 0; I < Set.Keys.Num(); ++I)
            if (Set.Keys[I] == Key) return I;
        return INDEX_NONE;
    }

    FString CurrentChoiceKey(const FTourSettings& S, ESettingId Id)
    {
        bool bBool = false;
        if (GetBoolField(S, Id, bBool)) return bBool ? TEXT("1") : TEXT("0");
        double Value = 0.0;
        if (GetDoubleField(S, Id, Value)) return FString::SanitizeFloat(Value);
        switch (Id)
        {
        case ESettingId::AbsMode:
            return (S.AbsMode == TEXT("weak")) ? FString(TEXT("competition")) : S.AbsMode;
        case ESettingId::TcLevel:
            return TcLevelKey(QuantizeTcLevel(S.TcLevel));
        case ESettingId::EscLevel:
            return EspLevelKey(QuantizeEspLevel(S.EscLevel));
        case ESettingId::BrakingAid:
            return BrakingAidKey(S.GetBrakingAid());
        case ESettingId::AiSpeedCap: return FString::FromInt(S.AiSpeedCapKph);
        default: return GetStringValue(S, Id);
        }
    }
}

const TArray<FOptionDef>& Options()
{
    static const TArray<FOptionDef> Table = {
        {ESettingId::Language, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Language / \u8BED\u8A00"), TEXT("Interface"), TEXT("Language"),
            TEXT("Switch interface display language (English / \u7B80\u4F53\u4E2D\u6587). Applies live immediately with zero restart.")},
        {ESettingId::ManualShiftMode, ECategory::PhysicsBrakes, EOptionKind::Toggle, TEXT("Gearbox"), TEXT("Driving"), TEXT("ManualShift"),
            TEXT("Sequential gearbox shifting: Auto (ECU auto-shift with paddle override) or Manual (driver paddles only). Hidden on single-speed EV.")},
        {ESettingId::AbsMode, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("ABS"), TEXT("Brakes"), TEXT("AbsMode"),
            TEXT("Anti-lock braking map scaled per vehicle: Off, Race (late intervention), Default (balanced), or Wet (high stability).")},
        {ESettingId::TcLevel, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Traction Control (TC)"), TEXT("Assists"), TEXT("TC"),
            TEXT("Traction control intervention (Off / Low / Medium / High). Auto-maps to GT3 dual-stage TC1+TC2 ignition cut or SU7 Ultra 15 ms EV eTCS.")},
        {ESettingId::EscLevel, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Stability Control (ESP)"), TEXT("Assists"), TEXT("ESC"),
            TEXT("Physical brake-based yaw stability control (Off / Weak / Strong). Defaults Off on FIA GT3 and Weak on SU7 Ultra.")},
        {ESettingId::CountersteerAssist, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Countersteer Assist"), TEXT("Assists"), TEXT("CountersteerAssist"),
            TEXT("Gamepad & keyboard oversteer catch aid (Off / Weak / Strong). Pure front-wheel steering correction; hidden when a steering wheel is connected.")},
        {ESettingId::BrakingAid, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Braking Aid"), TEXT("Brakes"), TEXT("BrakingAid"),
            TEXT("Corner braking guidance & intervention: Off, HUD Cue (braking prompt & suggested gear; B toggles), or Auto-Brake (HUD cue + proportional corner-entry braking).")},
        {ESettingId::DamageMode, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Damage Mode"), TEXT("Physics"), TEXT("DamageMode"),
            TEXT("Mechanical & aerodynamic collision damage: Off, Light (Auto-Repair, recovers on track), or Realistic (persists until restart).")},
        {ESettingId::CameraView, ECategory::Driving, EOptionKind::Choice, TEXT("Driving Camera"), TEXT("Camera"), TEXT("View"),
            TEXT("In-race driving camera view: Close Chase, Far Chase, Hood, Roof Pod, Roll-Cage Onboard, or Bumper (press V or gamepad View while driving to cycle).")},
        {ESettingId::FovOffset, ECategory::Driving, EOptionKind::Slider, TEXT("Field of View Offset"), TEXT("Camera"), TEXT("FovOffsetDeg"),
            TEXT("Added to the dynamic chase/hood driving FOV in degrees."),
            -12.0, 18.0, 1.0, false, TEXT("DEG")},
        {ESettingId::HeightOffset, ECategory::Driving, EOptionKind::Slider, TEXT("Camera Height Offset"), TEXT("Camera"), TEXT("HeightOffsetCm"),
            TEXT("Raises or lowers the chase/hood driving camera mount by centimetres."),
            -30.0, 50.0, 5.0, false, TEXT("CM")},
        {ESettingId::Hud, ECategory::Driving, EOptionKind::Choice, TEXT("HUD Profile"), TEXT("Display"), TEXT("Hud"),
            TEXT("In-race driving HUD preset: Full (all telemetry panels), Minimal (Driving Strip, Priority Alerts, Radar & Start Lights only), or Off.")},
        {ESettingId::ProximityRadar, ECategory::Driving, EOptionKind::Toggle, TEXT("Proximity Radar"), TEXT("Display"), TEXT("ProximityRadar"),
            TEXT("Auto-show bottom-integrated perimeter LED alert rails and proximity micro-radar when rival cars approach.")},
        {ESettingId::HudSafeZoneMarginPct, ECategory::Driving, EOptionKind::Slider, TEXT("Ultrawide HUD Inset"), TEXT("Display"), TEXT("HudSafeZoneMarginPct"),
            TEXT("Pulls left/right in-race HUD rails inward on ultrawide screens (21:9 / 32:9, 0% = edge-aligned, up to 20%). Standard 16:9 and 16:10 stay locked at 0% to preserve panel clearances."),
            0.0, 0.20, 0.02, true, TEXT("")},
        {ESettingId::StandingsGapMode, ECategory::Driving, EOptionKind::Choice, TEXT("Standings Timing"), TEXT("Display"), TEXT("StandingsGapMode"),
            TEXT("Timing column shown on the multi-car standings tower: GAP (time behind race leader) or INT (interval to car ahead). Press G in-race to toggle.")},
        {ESettingId::SpectateBroadcastHud, ECategory::Driving, EOptionKind::Toggle, TEXT("Spectate Broadcast HUD"), TEXT("Display"), TEXT("SpectateBroadcastHud"),
            TEXT("Use the GTWC TV broadcast lower-third and battle bar in Spectate mode instead of the full driving telemetry strip. Press K or Y in Spectate to toggle.")},
        {ESettingId::ManualCooldownLap, ECategory::Driving, EOptionKind::Toggle, TEXT("Manual Cooldown Lap"), TEXT("Driving"), TEXT("ManualCooldownLap"),
            TEXT("Keep full manual driving control after crossing the checkered flag instead of automatic cooldown cruise. Press Enter / A whenever ready to open Race Results.")},
        {ESettingId::AiDifficulty, ECategory::Driving, EOptionKind::Choice, TEXT("AI Driver Difficulty"), TEXT("AI"), TEXT("Difficulty"),
            TEXT("Racing AI skill tier: Low (conservative), Medium (clean out-in-out), High (full trail-braking & apex kerb). -TourAIDifficulty overrides.")},
        {ESettingId::AiSpeedCap, ECategory::Driving, EOptionKind::Choice, TEXT("AI Speed Cap"), TEXT("AI"), TEXT("SpeedCapKph"),
            TEXT("Speed cap for interactive -TourAI runs; Script Default is uncapped (benchmark 173). -TourCap overrides.")},
        {ESettingId::WindowMode, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("Window Mode"), TEXT("Display"), TEXT("WindowMode"),
            TEXT("Launch Default keeps launcher/engine windowing; Fullscreen/Windowed are applied with r.SetRes.")},
        {ESettingId::Resolution, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("Resolution"), TEXT("Display"), TEXT("Resolution"),
            TEXT("Render resolution applied with r.SetRes. Launch Default keeps the native/launcher size.")},
        {ESettingId::VSync, ECategory::CameraDisplay, EOptionKind::Toggle, TEXT("VSync"), TEXT("Display"), TEXT("VSync"),
            TEXT("Engine r.VSync (0 off / 1 on).")},
        {ESettingId::FpsCap, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("FPS Limit"), TEXT("Display"), TEXT("FpsCap"),
            TEXT("Engine t.MaxFPS cap (120 default matches Config/DefaultEngine.ini).")},
        {ESettingId::PerfOverlay, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("Performance Overlay"), TEXT("Display"), TEXT("PerfOverlay"),
            TEXT("Real-time top-left performance telemetry (FPS, 1% low, frame times, GPU load & VRAM). Press F3 in-game to cycle.")},
        {ESettingId::Quality, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("Graphics Quality"), TEXT("Display"), TEXT("Quality"),
            TEXT("Scalability preset (Low / Medium / High / Epic / Ultra). Engine Default uses Epic (sg=3).")},
        {ESettingId::Reflections, ECategory::CameraDisplay, EOptionKind::Toggle, TEXT("Lumen Reflections"), TEXT("Display"), TEXT("Reflections"),
            TEXT("r.Lumen.Reflections.Allow for Lumen HWRT/SSR reflections (applied after the quality preset).")},
        {ESettingId::Clouds, ECategory::CameraDisplay, EOptionKind::Toggle, TEXT("Volumetric Clouds"), TEXT("Display"), TEXT("Clouds"),
            TEXT("Show or hide the volumetric cloud layer for a clear-sky performance option.")},
        {ESettingId::Upscaler, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("Upscaler"), TEXT("Upscaling"), TEXT("Mode"),
            TEXT("TSR or NVIDIA DLSS 4.5 Super Resolution (Quality 67%, Balanced 58%, Performance 50%). Falls back to TSR if DLSS is unavailable.")},
        {ESettingId::Reflex, ECategory::CameraDisplay, EOptionKind::Toggle, TEXT("NVIDIA Reflex"), TEXT("Upscaling"), TEXT("Reflex"),
            TEXT("NVIDIA Streamline Reflex low-latency pacing (required for DLSS Frame Generation; applies live).")},
        {ESettingId::RayReconstruction, ECategory::CameraDisplay, EOptionKind::Toggle, TEXT("DLSS Ray Reconstruction"), TEXT("Upscaling"), TEXT("RayReconstruction"),
            TEXT("NVIDIA DLSS-RR denoiser for Lumen ray-traced reflections (requires active DLSS mode and hardware ray tracing).")},
        {ESettingId::FrameGeneration, ECategory::CameraDisplay, EOptionKind::Choice, TEXT("DLSS Frame Generation"), TEXT("Upscaling"), TEXT("FrameGeneration"),
            TEXT("NVIDIA DLSS Multi Frame Generation (Off, 2x, 3x, 4x). Automatically enables NVIDIA Reflex in real-time windowed/fullscreen play.")},
        {ESettingId::AudioMaster, ECategory::Audio, EOptionKind::Slider, TEXT("Master Volume"), TEXT("Audio"), TEXT("Master"),
            TEXT("Master gain for the synthesized driving mix (0% = mute)."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::AudioEngine, ECategory::Audio, EOptionKind::Slider, TEXT("Engine Volume"), TEXT("Audio"), TEXT("Engine"),
            TEXT("Player engine, exhaust, induction and drivetrain layer gain."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::AudioRivals, ECategory::Audio, EOptionKind::Slider, TEXT("Opponent Volume"), TEXT("Audio"), TEXT("Rivals"),
            TEXT("Nearby rival car engine, exhaust and spatial pack gain (100% calibrated racing balance)."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::AudioTires, ECategory::Audio, EOptionKind::Slider, TEXT("Tyres & Surface Volume"), TEXT("Audio"), TEXT("Tires"),
            TEXT("Tyres, road, kerbs, gravel, surface and brake texture layer gain."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::AudioWind, ECategory::Audio, EOptionKind::Slider, TEXT("Wind Volume"), TEXT("Audio"), TEXT("Wind"),
            TEXT("Aerodynamic wind rush gain."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::AudioMenuMusic, ECategory::Audio, EOptionKind::Slider, TEXT("Menu Music Volume"), TEXT("Audio"), TEXT("MenuMusic"),
            TEXT("Main menu showroom background music volume (0% = mute). Automatically silent on track."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::AudioOutputMode, ECategory::Audio, EOptionKind::Choice, TEXT("Output Mode"), TEXT("Audio"), TEXT("OutputMode"),
            TEXT("Playback device profile: Headphones enables binaural micro-ITD and pinna cues; Stereo Speakers / TV bypasses headphone-only cues to prevent room comb filtering.")},
        {ESettingId::AudioDynamicRange, ECategory::Audio, EOptionKind::Choice, TEXT("Dynamic Range"), TEXT("Audio"), TEXT("DynamicRange"),
            TEXT("Master mix dynamic range: Full Sim (uncompressed default), Living Room (moderate TV headroom), or Night (-6 dBFS ceiling with quiet-cue clarity).")},
        {ESettingId::SteeringSensitivity, ECategory::Controls, EOptionKind::Slider, TEXT("Steering Sensitivity"), TEXT("Controls"), TEXT("SteeringSensitivity"),
            TEXT("Manual steering lock scale for gamepad stick and keyboard targets (100% default)."),
            0.50, 1.50, 0.05, true, TEXT("")},
        {ESettingId::SteeringCurve, ECategory::Controls, EOptionKind::Slider, TEXT("Steering Curve"), TEXT("Controls"), TEXT("SteeringCurve"),
            TEXT("Gamepad stick curve exponent (1.00 default keeps linear+quadratic feel; lower = quicker response)."),
            0.60, 2.00, 0.05, false, TEXT("")},
        {ESettingId::SteeringDeadzone, ECategory::Controls, EOptionKind::Slider, TEXT("Steering Deadzone"), TEXT("Controls"), TEXT("SteeringDeadzone"),
            TEXT("Manual steering stick dead zone (11% default)."),
            0.0, 0.30, 0.01, true, TEXT("")},
        {ESettingId::BrakeGamma, ECategory::Controls, EOptionKind::Slider, TEXT("Brake Pedal Curve"), TEXT("Controls"), TEXT("BrakeGamma"),
            TEXT("Analog brake pedal trail-braking gamma for gamepad trigger and pedals (1.00 = linear default; 1.35-1.80 widens light-braking control)."),
            0.80, 2.20, 0.05, false, TEXT("")},
        {ESettingId::GamepadHaptics, ECategory::Controls, EOptionKind::Toggle, TEXT("Gamepad Haptics"), TEXT("Controls"), TEXT("GamepadHaptics"),
            TEXT("Dual-motor gamepad tactile feedback for kerbs, tire slip saturation, ABS pulses, TC and impacts.")},
        {ESettingId::FfbGain, ECategory::Controls, EOptionKind::Slider, TEXT("FFB Gain"), TEXT("Controls"), TEXT("FfbGain"),
            TEXT("Master force-feedback gain for gamepad haptics and DirectInput8 steering wheels (100% default)."),
            0.0, 1.50, 0.05, true, TEXT("")},
        {ESettingId::FfbDamping, ECategory::Controls, EOptionKind::Slider, TEXT("FFB Damping"), TEXT("Controls"), TEXT("FfbDamping"),
            TEXT("Local 400 Hz steering-wheel velocity damping to prevent direct-drive oscillation (15% default)."),
            0.0, 1.00, 0.05, true, TEXT("")},
        {ESettingId::FfbRoadDetail, ECategory::Controls, EOptionKind::Slider, TEXT("FFB Road Detail"), TEXT("Controls"), TEXT("FfbRoadDetail"),
            TEXT("Road surface roughness, kerb impact and tire modal vibration detail gain in force feedback (100% default)."),
            0.0, 1.50, 0.05, true, TEXT("")},
        {ESettingId::FfbInvert, ECategory::Controls, EOptionKind::Toggle, TEXT("Invert FFB"), TEXT("Controls"), TEXT("FfbInvert"),
            TEXT("Invert DirectInput8 steering-wheel constant-force polarity for reversed wheel drivers.")},
        {ESettingId::WheelRotationDeg, ECategory::Controls, EOptionKind::Choice, TEXT("Wheel Rotation"), TEXT("Controls"), TEXT("WheelRotationDeg"),
            TEXT("Hardware steering-wheel lock-to-lock rotation angle (540 DEG FIA GT3 default).")},
    };
    return Table;
}

const FOptionDef* FindOption(ESettingId Id)
{
    for (const FOptionDef& Def : Options())
        if (Def.Id == Id) return &Def;
    return nullptr;
}

const TCHAR* OptionLabel(ESettingId Id)
{
    if (!TourLoc::IsChinese())
    {
        const FOptionDef* Def = FindOption(Id);
        return Def ? Def->Label : TEXT("");
    }
    switch (Id)
    {
    case ESettingId::Language: return TEXT("\u8BED\u8A00 / Language");
    case ESettingId::ManualShiftMode: return TEXT("\u53D8\u901F\u7BB1");
    case ESettingId::AbsMode: return TEXT("ABS");
    case ESettingId::TcLevel: return TEXT("\u7275\u5F15\u529B\u63A7\u5236 (TC)");
    case ESettingId::EscLevel: return TEXT("\u8F66\u8EAB\u7A33\u5B9A\u63A7\u5236 (ESP)");
    case ESettingId::CountersteerAssist: return TEXT("\u53CD\u6253\u8F85\u52A9");
    case ESettingId::BrakingAid: return TEXT("\u5239\u8F66\u8F85\u52A9");
    case ESettingId::DamageMode: return TEXT("\u8F66\u635F\u6A21\u5F0F");
    case ESettingId::CameraView: return TEXT("\u9A7E\u9A76\u89C6\u89D2");
    case ESettingId::FovOffset: return TEXT("FOV \u89C6\u91CE\u504F\u79FB");
    case ESettingId::HeightOffset: return TEXT("\u89C6\u89D2\u9AD8\u5EA6\u504F\u79FB");
    case ESettingId::Hud: return TEXT("\u9A7E\u9A76 HUD \u6A21\u5F0F");
    case ESettingId::ProximityRadar: return TEXT("\u8FD1\u8F66\u96F7\u8FBE");
    case ESettingId::HudSafeZoneMarginPct: return TEXT("\u8D85\u5BBD\u5C4F HUD \u5185\u7F29");
    case ESettingId::StandingsGapMode: return TEXT("\u6392\u540D\u65F6\u5DEE\u663E\u793A");
    case ESettingId::SpectateBroadcastHud: return TEXT("\u89C2\u6218\u8F6C\u64AD HUD");
    case ESettingId::ManualCooldownLap: return TEXT("\u624B\u52A8\u51B7\u5374\u5708");
    case ESettingId::AiDifficulty: return TEXT("AI \u8F66\u624B\u96BE\u5EA6");
    case ESettingId::AiSpeedCap: return TEXT("AI \u901F\u5EA6\u4E0A\u9650");
    case ESettingId::WindowMode: return TEXT("\u7A97\u53E3\u6A21\u5F0F");
    case ESettingId::Resolution: return TEXT("\u5206\u8FA8\u7387");
    case ESettingId::VSync: return TEXT("\u5782\u76F4\u540C\u6B65 (VSync)");
    case ESettingId::FpsCap: return TEXT("\u5E27\u7387\u4E0A\u9650 (FPS)");
    case ESettingId::PerfOverlay: return TEXT("\u6027\u80FD\u76D1\u63A7\u9762\u677F");
    case ESettingId::Quality: return TEXT("\u753B\u8D28\u9884\u8BBE");
    case ESettingId::Reflections: return TEXT("Lumen \u5149\u8FFD\u53CD\u5C04");
    case ESettingId::Clouds: return TEXT("\u4F53\u79EF\u4E91");
    case ESettingId::Upscaler: return TEXT("\u8D85\u5206\u6A21\u5F0F");
    case ESettingId::Reflex: return TEXT("NVIDIA Reflex \u4F4E\u5EF6\u8FDF");
    case ESettingId::RayReconstruction: return TEXT("DLSS \u5149\u7EBF\u91CD\u5EFA (RR)");
    case ESettingId::FrameGeneration: return TEXT("DLSS \u5E27\u751F\u6210 (FG)");
    case ESettingId::AudioMaster: return TEXT("\u4E3B\u97F3\u91CF");
    case ESettingId::AudioEngine: return TEXT("\u5F15\u64CE\u58F0\u6D6A\u97F3\u91CF");
    case ESettingId::AudioRivals: return TEXT("\u5BF9\u624B\u8F66\u8F86\u97F3\u91CF");
    case ESettingId::AudioTires: return TEXT("\u8F6E\u80CE\u4E0E\u8DEF\u9762\u97F3\u91CF");
    case ESettingId::AudioWind: return TEXT("\u98CE\u566A\u97F3\u91CF");
    case ESettingId::AudioMenuMusic: return TEXT("\u83DC\u5355\u80CC\u666F\u97F3\u4E50\u97F3\u91CF");
    case ESettingId::AudioOutputMode: return TEXT("\u8F93\u51FA\u8BBE\u5907\u6A21\u5F0F");
    case ESettingId::AudioDynamicRange: return TEXT("\u52A8\u6001\u8303\u56F4");
    case ESettingId::SteeringSensitivity: return TEXT("\u8F6C\u5411\u7075\u654F\u5EA6");
    case ESettingId::SteeringCurve: return TEXT("\u8F6C\u5411\u7EBF\u6027\u66F2\u7EBF");
    case ESettingId::SteeringDeadzone: return TEXT("\u8F6C\u5411\u6B7B\u533A");
    case ESettingId::BrakeGamma: return TEXT("\u5239\u8F66\u8E0F\u677F\u66F2\u7EBF");
    case ESettingId::GamepadHaptics: return TEXT("\u624B\u67C4\u9707\u52A8\u53CD\u9988");
    case ESettingId::FfbGain: return TEXT("FFB \u529B\u56DE\u9988\u5F3A\u5EA6");
    case ESettingId::FfbDamping: return TEXT("FFB \u963B\u5C3C");
    case ESettingId::FfbRoadDetail: return TEXT("FFB \u8DEF\u611F\u7EC6\u8282");
    case ESettingId::FfbInvert: return TEXT("\u53CD\u8F6C FFB \u65B9\u5411");
    case ESettingId::WheelRotationDeg: return TEXT("\u65B9\u5411\u76D8\u8F6C\u89D2");
    default:
    {
        const FOptionDef* Def = FindOption(Id);
        return Def ? Def->Label : TEXT("");
    }
    }
}

const TCHAR* OptionDescription(ESettingId Id)
{
    if (!TourLoc::IsChinese())
    {
        const FOptionDef* Def = FindOption(Id);
        return Def ? Def->Description : TEXT("");
    }
    switch (Id)
    {
    case ESettingId::Language: return TEXT("\u5207\u6362\u754C\u9762\u663E\u793A\u8BED\u8A00\uFF08English / \u7B80\u4F53\u4E2D\u6587\uFF09\uFF0C\u5207\u6362\u540E\u5373\u65F6\u751F\u6548\uFF0C\u65E0\u9700\u91CD\u542F\u3002");
    case ESettingId::ManualShiftMode: return TEXT("\u5E8F\u5217\u5F0F\u53D8\u901F\u7BB1\u6362\u6321\u6A21\u5F0F\uFF1A\u81EA\u52A8\uFF08ECU \u81EA\u52A8\u6362\u6321\uFF0C\u652F\u6301\u62E8\u7247\u4E34\u65F6\u5E72\u9884\uFF09\u6216\u624B\u52A8\uFF08\u7EAF\u62E8\u7247\u63A7\u5236\uFF09\u3002");
    case ESettingId::AbsMode: return TEXT("\u5206\u6863\u8D5B\u8F66 ABS \u6807\u5B9A\uFF08\u6309\u8F66\u578B\u81EA\u9002\u5E94\uFF09\uFF1A\u5173\u3001\u7ADE\u8D5B\uFF08\u665A\u4ECB\u5165\uFF09\u3001\u6807\u51C6\uFF08\u5747\u8861\uFF09\u6216\u96E8\u5730\uFF08\u9AD8\u7A33\u5B9A\uFF09\u3002");
    case ESettingId::TcLevel: return TEXT("\u7275\u5F15\u529B\u63A7\u5236\u4ECB\u5165\u7B49\u7EA7\uFF08\u5173 / \u4F4E / \u4E2D / \u9AD8\uFF09\u3002GT3 \u81EA\u52A8\u8054\u52A8\u53CC\u7EA7 TC1+TC2 \u65AD\u706B\u6807\u5B9A\uFF0CSU7 Ultra \u81EA\u52A8\u5339\u914D 15 ms \u7EAF\u7535 eTCS\u3002");
    case ESettingId::EscLevel: return TEXT("\u57FA\u4E8E\u7269\u7406\u5DEE\u52A8\u5236\u52A8\u7684\u8F66\u8EAB\u6A2A\u6446\u7A33\u5B9A\u63A7\u5236\uFF08\u5173 / \u5F31 / \u5F3A\uFF09\u3002FIA GT3 \u9ED8\u8BA4\u5173\u95ED\uFF0CSU7 Ultra \u9ED8\u8BA4\u5F31\u6863\u3002");
    case ESettingId::CountersteerAssist: return TEXT("\u624B\u67C4\u4E0E\u952E\u76D8\u7529\u5C3E\u53CD\u6253\u4FEE\u6B63\u8F85\u52A9\uFF08\u5173 / \u5F31 / \u5F3A\uFF09\u3002\u7EAF\u524D\u8F6E\u8F6C\u89D2\u4FEE\u6B63\uFF0C\u8FDE\u63A5\u65B9\u5411\u76D8\u65F6\u81EA\u52A8\u9690\u85CF\u3002");
    case ESettingId::BrakingAid: return TEXT("\u5165\u5F2F\u5239\u8F66\u6307\u5F15\u4E0E\u4ECB\u5165\uFF1A\u5173\u3001HUD \u63D0\u793A\uFF08\u5165\u5F2F\u5239\u8F66\u70B9\u4E0E\u5EFA\u8BAE\u6321\u4F4D\uFF0CB \u952E\u53EF\u4E34\u65F6\u5F00\u5173\uFF09\u6216\u81EA\u52A8\u5239\u8F66\uFF08HUD \u63D0\u793A\u5E76\u53E0\u52A0\u6BD4\u4F8B\u5F0F\u5165\u5F2F\u8F85\u52A9\u5236\u52A8\uFF09\u3002");
    case ESettingId::DamageMode: return TEXT("\u673A\u68B0\u4E0E\u6C14\u52A8\u78B0\u649E\u8F66\u635F\u6A21\u5F0F\uFF1A\u5173\u95ED\u3001\u8F7B\u5EA6\uFF08\u81EA\u52A8\u6062\u590D\uFF0C\u884C\u9A76\u4E2D\u9010\u6E10\u4FEE\u590D\uFF09\u6216\u62DF\u771F\uFF08\u6301\u7EED\u751F\u6548\u76F4\u81F3\u91CD\u542F\uFF09\u3002");
    case ESettingId::CameraView: return TEXT("\u8D5B\u4E8B\u9A7E\u9A76\u89C6\u89D2\uFF1A\u8FD1\u666F\u8FFD\u5C3E\u3001\u8FDC\u666F\u8FFD\u5C3E\u3001\u673A\u76D6\u3001\u8F66\u9876 (T-Cam)\u3001\u9632\u6EDA\u67B6\u8F66\u8F7D\u6216\u524D\u4FDD\u9669\u6760\uFF08\u9A7E\u9A76\u4E2D\u6309 V \u6216\u624B\u67C4 View \u952E\u5207\u6362\uFF09\u3002");
    case ESettingId::FovOffset: return TEXT("\u5728\u52A8\u6001\u9A7E\u9A76\u89C6\u91CE\u57FA\u7840\u4E0A\u53E0\u52A0 FOV \u89D2\u5EA6\u504F\u79FB\u3002");
    case ESettingId::HeightOffset: return TEXT("\u6309\u5398\u7C73\u8C03\u6574\u8FFD\u5C3E/\u673A\u76D6\u9A7E\u9A76\u76F8\u673A\u5B89\u88C5\u9AD8\u5EA6\u3002");
    case ESettingId::Hud: return TEXT("\u8D5B\u4E2D\u9A7E\u9A76 HUD \u9884\u8BBE\uFF1A\u5B8C\u6574\uFF08\u5168\u90E8\u9065\u6D4B\u9762\u677F\uFF09\u3001\u6781\u7B80\uFF08\u4EC5\u4FDD\u7559\u5E95\u90E8\u4EEA\u8868\u6761\u3001\u4F18\u5148\u8B66\u793A\u3001\u8FD1\u8F66\u96F7\u8FBE\u4E0E\u8D77\u8DD1\u706F\uFF09\u6216\u5173\u95ED\uFF08\u6309 F1 \u968F\u65F6\u53EF\u6253\u5F00\u8BBE\u7F6E\uFF09\u3002");
    case ESettingId::ProximityRadar: return TEXT("\u5F53\u540E\u65B9\u6216\u4FA7\u65B9\u6709\u5BF9\u624B\u8F66\u8F86\u63A5\u8FD1\u65F6\uFF0C\u81EA\u52A8\u663E\u793A\u5E95\u90E8\u4E09\u5411 LED \u8B66\u793A\u6761\u4E0E\u8FD1\u8F66\u5FAE\u578B\u96F7\u8FBE\u3002");
    case ESettingId::HudSafeZoneMarginPct: return TEXT("\u8D85\u5BBD\u5C4F\uFF0821:9 / 32:9\uFF09\u4E0B\u5C06\u8D5B\u4E2D HUD \u5DE6\u53F3\u4FA7\u8FB9\u680F\u5411\u4E2D\u5FC3\u6C34\u5E73\u5185\u7F29\uFF080% \u4E3A\u9ED8\u8BA4\u8D34\u8FB9\uFF0C\u6700\u9AD8 20%\uFF09\u3002\u6807\u51C6 16:9 \u4E0E 16:10 \u5C4F\u5E55\u56FA\u5B9A\u4FDD\u6301 0% \u4EE5\u907F\u514D\u9762\u677F\u91CD\u53E0\u3002");
    case ESettingId::StandingsGapMode: return TEXT("\u591A\u8F66\u6392\u540D\u5854\u53F3\u4FA7\u663E\u793A\u7684\u65F6\u5DEE\u6A21\u5F0F\uFF1AGAP\uFF08\u843D\u540E\u5934\u8F66\u65F6\u5DEE\uFF09\u6216 INT\uFF08\u4E0E\u524D\u8F66\u8F66\u8DDD\uFF09\u3002\u8D5B\u4E2D\u53EF\u6309 G \u952E\u5373\u65F6\u5207\u6362\u3002");
    case ESettingId::SpectateBroadcastHud: return TEXT("\u89C2\u6218\u6A21\u5F0F\u4E0B\u542F\u7528 GTWC \u8D5B\u4E8B\u8F6C\u64AD\u5E95\u90E8\u4FE1\u606F\u6761\u4E0E\u7F20\u6597\u6761\uFF0C\u66FF\u4EE3\u5E38\u89C4\u9A7E\u9A76\u4EEA\u8868\u6761\u3002\u89C2\u6218\u4E2D\u53EF\u6309 K \u6216\u624B\u67C4 Y \u952E\u5373\u65F6\u5207\u6362\u3002");
    case ESettingId::ManualCooldownLap: return TEXT("\u51B2\u8FC7\u7EC8\u70B9\u683C\u5B50\u65D7\u540E\u4FDD\u6301\u5B8C\u5168\u624B\u52A8\u9A7E\u9A76\u8FDB\u5165\u51B7\u5374\u5708\uFF0C\u800C\u975E\u81EA\u52A8\u5DE1\u822A\u6F14\u51FA\uFF1B\u968F\u65F6\u6309 Enter / A \u952E\u5373\u53EF\u6253\u5F00\u8D5B\u540E\u7ED3\u7B97\u699C\u5355\u3002");
    case ESettingId::AiDifficulty: return TEXT("AI \u8F66\u624B\u7ADE\u6280\u6C34\u5E73\uFF1A\u4F4E\uFF08\u7A33\u5065\uFF09\u3001\u4E2D\uFF08\u6807\u51C6\u8D70\u7EBF\uFF09\u3001\u9AD8\uFF08\u6781\u9650\u5FAA\u8FF9\u5239\u8F66\u4E0E\u538B\u8DEF\u80A9\uFF09\u3002");
    case ESettingId::AiSpeedCap: return TEXT("\u4EA4\u4E92\u5F0F AI \u7684\u6700\u9AD8\u9650\u901F\uFF1B\u9ED8\u8BA4\u65E0\u9650\u5236\u3002");
    case ESettingId::WindowMode: return TEXT("\u9009\u62E9\u542F\u52A8\u9ED8\u8BA4\u3001\u5168\u5C4F\u6216\u7A97\u53E3\u5316\u663E\u793A\u6A21\u5F0F\uFF08\u901A\u8FC7 r.SetRes \u5373\u65F6\u751F\u6548\uFF09\u3002");
    case ESettingId::Resolution: return TEXT("\u8BBE\u7F6E\u6E32\u67D3\u5206\u8FA8\u7387\uFF1B\u542F\u52A8\u9ED8\u8BA4\u4FDD\u6301\u539F\u751F\u663E\u793A\u5668\u5C3A\u5BF8\u3002");
    case ESettingId::VSync: return TEXT("\u5F00\u542F\u6216\u5173\u95ED\u5782\u76F4\u540C\u6B65\uFF08r.VSync\uFF09\u3002");
    case ESettingId::FpsCap: return TEXT("\u8BBE\u7F6E\u5F15\u64CE\u5E27\u7387\u4E0A\u9650 t.MaxFPS\uFF08\u9ED8\u8BA4 120 FPS\uFF09\u3002");
    case ESettingId::PerfOverlay: return TEXT("\u5DE6\u4E0A\u89D2\u5B9E\u65F6\u6027\u80FD\u76D1\u63A7\uFF08FPS\u30011% Low\u3001\u5E27\u65F6\u95F4\u3001GPU \u8D1F\u8F7D\u4E0E\u663E\u5B58\uFF09\uFF0C\u9A7E\u9A76\u4E2D\u6309 F3 \u5207\u6362\u3002");
    case ESettingId::Quality: return TEXT("\u5F15\u64CE\u53EF\u6269\u5C55\u753B\u8D28\u9884\u8BBE\uFF08\u4F4E / \u4E2D / \u9AD8 / \u53F2\u8BD7 / \u6781\u81F4\uFF09\uFF1B\u5F15\u64CE\u9ED8\u8BA4\u4F7F\u7528\u53F2\u8BD7\u9884\u8BBE\u3002");
    case ESettingId::Reflections: return TEXT("\u5F00\u542F\u6216\u5173\u95ED Lumen \u786C\u4EF6\u5149\u8FFD/SSR \u53CD\u5C04\uFF08r.Lumen.Reflections.Allow\uFF09\u3002");
    case ESettingId::Clouds: return TEXT("\u663E\u793A\u6216\u9690\u85CF\u4F53\u79EF\u4E91\u5C42\uFF0C\u5173\u95ED\u53EF\u6362\u53D6\u66F4\u9AD8\u5E27\u7387\u3002");
    case ESettingId::Upscaler: return TEXT("\u9009\u62E9 TSR \u6216 NVIDIA DLSS 4.5 \u8D85\u5206\u6A21\u5F0F\uFF08\u8D28\u91CF 67%\u3001\u5E73\u8861 58%\u3001\u6027\u80FD 50%\uFF09\uFF1B\u4E0D\u652F\u6301 DLSS \u65F6\u81EA\u52A8\u56DE\u9000 TSR\u3002");
    case ESettingId::Reflex: return TEXT("NVIDIA Streamline Reflex \u4F4E\u5EF6\u8FDF\u540C\u6B65\uFF08\u5F00\u542F DLSS \u5E27\u751F\u6210\u7684\u524D\u63D0\uFF0C\u5373\u65F6\u751F\u6548\uFF09\u3002");
    case ESettingId::RayReconstruction: return TEXT("NVIDIA DLSS-RR \u5149\u7EBF\u91CD\u5EFA\u964D\u566A\uFF0C\u63D0\u5347 Lumen \u5149\u8FFD\u53CD\u5C04\u6E05\u6670\u5EA6\uFF08\u9700\u5F00\u542F DLSS \u4E0E\u786C\u4EF6\u5149\u8FFD\uFF09\u3002");
    case ESettingId::FrameGeneration: return TEXT("NVIDIA DLSS \u591A\u5E27\u751F\u6210\uFF08\u5173\u30012x\u30013x\u30014x\uFF09\uFF0C\u5F00\u542F\u540E\u81EA\u52A8\u542F\u7528 NVIDIA Reflex\u3002");
    case ESettingId::AudioMaster: return TEXT("\u6240\u6709\u9A7E\u9A76\u97F3\u9891\u7684\u4E3B\u8F93\u51FA\u97F3\u91CF\uFF080% \u4E3A\u9759\u97F3\uFF09\u3002");
    case ESettingId::AudioEngine: return TEXT("\u73A9\u5BB6\u8F66\u8F86\u5F15\u64CE\u3001\u6392\u6C14\u3001\u8FDB\u6C14\u4E0E\u4F20\u52A8\u7CFB\u7EDF\u58F0\u6D6A\u97F3\u91CF\u3002");
    case ESettingId::AudioRivals: return TEXT("\u5468\u56F4\u5BF9\u624B\u8F66\u8F86\u5F15\u64CE\u3001\u6392\u6C14\u4E0E\u7A7A\u95F4\u5B9A\u4F4D\u6DF7\u97F3\u97F3\u91CF\u3002");
    case ESettingId::AudioTires: return TEXT("\u8F6E\u80CE\u6ED1\u79FB\u3001\u8DEF\u9762\u8D28\u611F\u3001\u8DEF\u80A9\u3001\u7802\u77F3\u533A\u4E0E\u5239\u8F66\u58F0\u6548\u97F3\u91CF\u3002");
    case ESettingId::AudioWind: return TEXT("\u9AD8\u901F\u6C14\u52A8\u98CE\u566A\u97F3\u6548\u97F3\u91CF\u3002");
    case ESettingId::AudioMenuMusic: return TEXT("\u4E3B\u83DC\u5355\u5C55\u5385\u80CC\u666F\u97F3\u4E50\u97F3\u91CF\uFF080% \u4E3A\u9759\u97F3\uFF09\uFF1B\u8FDB\u5165\u8D5B\u9053\u9A7E\u9A76\u65F6\u81EA\u52A8\u5B8C\u5168\u9759\u97F3\u3002");
    case ESettingId::AudioOutputMode: return TEXT("\u9009\u62E9\u64AD\u653E\u8BBE\u5907\uFF1A\u8033\u673A\u6A21\u5F0F\u542F\u7528\u53CC\u8033\u5FAE\u65F6\u5DEE\u4E0E\u8033\u5ED3\u5B9A\u4F4D\uFF1B\u7ACB\u4F53\u58F0\u97F3\u7BB1/\u7535\u89C6\u6A21\u5F0F\u65C1\u8DEF\u8033\u673A\u4E13\u7528\u6EE4\u6CE2\u4EE5\u6D88\u9664\u623F\u95F4\u68B3\u72B6\u4E32\u6270\u3002");
    case ESettingId::AudioDynamicRange: return TEXT("\u4E3B\u6DF7\u97F3\u52A8\u6001\u8303\u56F4\u9884\u8BBE\uFF1A\u62DF\u771F\u5168\u52A8\u6001\uFF08\u9ED8\u8BA4\u65E0\u538B\u7F29\uFF09\u3001\u5BA2\u5385\u6A21\u5F0F\uFF08\u9002\u4E2D\u7535\u89C6\u52A8\u6001\uFF09\u6216\u591C\u95F4\u6A21\u5F0F\uFF08-6 dBFS \u5CF0\u503C\u4E0A\u9650\u5E76\u63D0\u5347\u8F7B\u58F0\u7EC6\u8282\uFF09\u3002");
    case ESettingId::SteeringSensitivity: return TEXT("\u624B\u67C4\u6447\u6746\u4E0E\u952E\u76D8\u624B\u52A8\u8F6C\u5411\u5E45\u5EA6\u500D\u7387\uFF08\u9ED8\u8BA4 100%\uFF09\u3002");
    case ESettingId::SteeringCurve: return TEXT("\u624B\u67C4\u8F6C\u5411\u6447\u6746\u975E\u7EBF\u6027\u66F2\u7EBF\u6307\u6570\uFF08\u9ED8\u8BA4 1.00\uFF0C\u8D8A\u4F4E\u54CD\u5E94\u8D8A\u7075\u654F\uFF09\u3002");
    case ESettingId::SteeringDeadzone: return TEXT("\u624B\u67C4\u8F6C\u5411\u6447\u6746\u4E2D\u5FC3\u6B7B\u533A\u6BD4\u4F8B\uFF08\u9ED8\u8BA4 11%\uFF09\u3002");
    case ESettingId::BrakeGamma: return TEXT("\u624B\u67C4\u6273\u673A\u4E0E\u6A21\u62DF\u5239\u8F66\u8E0F\u677F\u7684\u5FAA\u8FF9\u5236\u52A8\u66F2\u7EBF\u6307\u6570\uFF081.00 \u4E3A\u7EBF\u6027\u9ED8\u8BA4\uFF0C1.35\u20131.80 \u53EF\u62D3\u5BBD\u8F7B\u8E29\u5FAA\u8FF9\u5239\u8F66\u7CBE\u5EA6\uFF09\u3002");
    case ESettingId::GamepadHaptics: return TEXT("\u8DEF\u80A9\u3001\u8F6E\u80CE\u6ED1\u79FB\u6781\u9650\u3001ABS \u8109\u52A8\u3001TC \u4E0E\u78B0\u649E\u7684\u53CC\u9A6C\u8FBE\u624B\u67C4\u9707\u52A8\u53CD\u9988\u3002");
    case ESettingId::FfbGain: return TEXT("\u624B\u67C4\u9707\u52A8\u4E0E DirectInput8 \u65B9\u5411\u76D8\u7684\u4E3B\u529B\u56DE\u9988\u5F3A\u5EA6\uFF08\u9ED8\u8BA4 100%\uFF09\u3002");
    case ESettingId::FfbDamping: return TEXT("400 Hz \u672C\u5730\u65B9\u5411\u76D8\u89D2\u901F\u5EA6\u963B\u5C3C\uFF0C\u6291\u5236\u76F4\u9A71\u65B9\u5411\u76D8\u9AD8\u901F\u632F\u8361\uFF08\u9ED8\u8BA4 15%\uFF09\u3002");
    case ESettingId::FfbRoadDetail: return TEXT("\u529B\u53CD\u9988\u4E2D\u7684\u8DEF\u9762\u7EB9\u7406\u3001\u8DEF\u80A9\u51B2\u51FB\u4E0E\u8F6E\u80CE\u6A21\u6001\u632F\u52A8\u7EC6\u8282\u589E\u76CA\uFF08\u9ED8\u8BA4 100%\uFF09\u3002");
    case ESettingId::FfbInvert: return TEXT("\u53CD\u8F6C DirectInput8 \u65B9\u5411\u76D8\u6052\u529B\u8F93\u51FA\u65B9\u5411\uFF0C\u9002\u914D\u53CD\u5411\u9A71\u52A8\u65B9\u5411\u76D8\u3002");
    case ESettingId::WheelRotationDeg: return TEXT("\u65B9\u5411\u76D8\u786C\u4EF6\u6700\u5927\u8F6C\u89D2\uFF08FIA GT3 \u9ED8\u8BA4 540\u00B0\uFF09\u3002");
    default:
    {
        const FOptionDef* Def = FindOption(Id);
        return Def ? Def->Description : TEXT("");
    }
    }
}

const TCHAR* CategoryName(ECategory Category)
{
    switch (Category)
    {
    case ECategory::PhysicsBrakes: return TourLoc::Pick(TEXT("ASSISTS & PHYSICS"), TEXT("\u8F85\u52A9\u4E0E\u7269\u7406"));
    case ECategory::Driving: return TourLoc::Pick(TEXT("DRIVING & CAMERA"), TEXT("\u9A7E\u9A76\u4E0E\u89C6\u89D2"));
    case ECategory::CameraDisplay: return TourLoc::Pick(TEXT("DISPLAY & DLSS"), TEXT("\u753B\u9762\u4E0E DLSS"));
    case ECategory::Audio: return TourLoc::Pick(TEXT("AUDIO"), TEXT("\u97F3\u9891"));
    case ECategory::Controls: return TourLoc::Pick(TEXT("CONTROLS"), TEXT("\u64CD\u63A7"));
    case ECategory::Bindings: return TourLoc::Pick(TEXT("BINDINGS"), TEXT("\u952E\u4F4D"));
    case ECategory::Credits: return TourLoc::Pick(TEXT("CREDITS"), TEXT("\u5173\u4E8E"));
    default: return TEXT("");
    }
}

bool IsSettingVisible(ESettingId Id, const FSettingsContext& Context)
{
    if (Id == ESettingId::ManualShiftMode) return Context.bHasSequentialGearbox;
    if (Id == ESettingId::CountersteerAssist) return !Context.bHardwareWheelConnected;
    return true;
}

TArray<ESettingId> CategoryOptions(ECategory Category)
{
    TArray<ESettingId> Out;
    for (const FOptionDef& Def : Options())
        if (Def.Category == Category) Out.Add(Def.Id);
    return Out;
}

TArray<ESettingId> CategoryOptions(ECategory Category, const FSettingsContext& Context)
{
    TArray<ESettingId> Out;
    for (const FOptionDef& Def : Options())
        if (Def.Category == Category && IsSettingVisible(Def.Id, Context)) Out.Add(Def.Id);
    return Out;
}

TArray<FString> ChoiceKeys(ESettingId Id)
{
    return GetChoices(Id).Keys;
}

TArray<FString> ChoiceLabels(ESettingId Id)
{
    return GetChoices(Id).Labels;
}

FString ValueText(const FTourSettings& Settings, ESettingId Id)
{
    const FOptionDef* Def = FindOption(Id);
    if (!Def) return FString();
    if (Def->Kind == EOptionKind::Action) return FString();
    if (Id == ESettingId::Language)
        return TourLoc::LanguageNativeLabel(Settings.Language);
    if (Id == ESettingId::ManualShiftMode)
        return Settings.bManualShiftMode
            ? TourLoc::Pick(TEXT("MANUAL"), TEXT("\u624B\u52A8"))
            : TourLoc::Pick(TEXT("AUTO"), TEXT("\u81EA\u52A8"));
    bool bBool = false;
    if (GetBoolField(Settings, Id, bBool))
        return bBool
            ? TourLoc::Pick(TEXT("ON"), TEXT("\u5F00"))
            : TourLoc::Pick(TEXT("OFF"), TEXT("\u5173"));
    double Value = 0.0;
    if (GetDoubleField(Settings, Id, Value))
    {
        if (Def->bPercent) return FString::Printf(TEXT("%.0f%%"), Value * 100.0);
        if (FCString::Stricmp(Def->Unit, TEXT("DEG")) == 0)
            return FString::Printf(TEXT("%+d DEG"), int32(FMath::RoundToInt(Value)));
        if (FCString::Stricmp(Def->Unit, TEXT("CM")) == 0)
            return FString::Printf(TEXT("%+d CM"), int32(FMath::RoundToInt(Value)));
        return FString::Printf(TEXT("%.2f"), Value);
    }
    switch (Id)
    {
    case ESettingId::AbsMode:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CurrentChoiceKey(Settings, Id));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("DEFAULT"), TEXT("\u6807\u51C6")));
    }
    case ESettingId::TcLevel:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CurrentChoiceKey(Settings, Id));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("LOW"), TEXT("\u4F4E")));
    }
    case ESettingId::EscLevel:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CurrentChoiceKey(Settings, Id));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("WEAK"), TEXT("\u5F31")));
    }
    case ESettingId::CountersteerAssist:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CountersteerAssistKey(Settings.CountersteerAssist));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourSteering::CountersteerAssistLabel(Settings.CountersteerAssist));
    }
    case ESettingId::BrakingAid:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CurrentChoiceKey(Settings, Id));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("HUD CUE"), TEXT("HUD \u63D0\u793A")));
    }
    case ESettingId::DamageMode:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, DamageModeKey(Settings.DamageMode));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Light (Auto-Repair)"), TEXT("\u8F7B\u5EA6\uFF08\u81EA\u52A8\u6062\u590D\uFF09")));
    }
    case ESettingId::CameraView:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CameraKey(Settings.CameraView));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Close Chase (Default)"), TEXT("\u8FD1\u666F\u8FFD\u5C3E (\u9ED8\u8BA4)")));
    }
    case ESettingId::Hud:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, HudProfileKey(Settings.HudProfile));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Full (Default)"), TEXT("\u5B8C\u6574 (\u9ED8\u8BA4)")));
    }
    case ESettingId::StandingsGapMode:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, (Settings.StandingsGapMode == 1) ? TEXT("int") : TEXT("gap"));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("GAP (Leader)"), TEXT("GAP\uFF08\u843D\u540E\u5934\u8F66\uFF09")));
    }
    case ESettingId::AudioOutputMode:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id,
            (Settings.AudioOutputMode == EAudioOutputMode::Speakers) ? TEXT("speakers") : TEXT("headphones"));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Headphones (Binaural)"), TEXT("\u8033\u673A (\u53CC\u8033\u7A7A\u95F4)")));
    }
    case ESettingId::AudioDynamicRange:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const TCHAR* Key = (Settings.AudioDynamicRange == EAudioDynamicRange::LivingRoom) ? TEXT("living_room")
            : ((Settings.AudioDynamicRange == EAudioDynamicRange::Night) ? TEXT("night") : TEXT("full_sim"));
        const int32 Index = ChoiceIndex(Id, Key);
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Full Sim (Default)"), TEXT("\u62DF\u771F\u5168\u52A8\u6001 (\u9ED8\u8BA4)")));
    }
    case ESettingId::PerfOverlay:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, PerfOverlayKey(Settings.PerfOverlay));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Compact (Default)"), TEXT("\u7CBE\u7B80 (\u9ED8\u8BA4)")));
    }
    case ESettingId::WindowMode:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, WindowKey(Settings.WindowMode));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Launch Default"), TEXT("\u542F\u52A8\u9ED8\u8BA4")));
    }
    case ESettingId::Resolution:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, Settings.Resolution);
        return Index != INDEX_NONE ? Set.Labels[Index] : Settings.Resolution;
    }
    case ESettingId::FpsCap:
        return Settings.FpsCap == 0
            ? FString(TourLoc::Pick(TEXT("Unlimited"), TEXT("\u65E0\u9650\u5236")))
            : FString::Printf(TEXT("%d FPS"), Settings.FpsCap);
    case ESettingId::Quality:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, QualityKey(Settings.Quality));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Engine Default"), TEXT("\u5F15\u64CE\u9ED8\u8BA4")));
    }
    case ESettingId::Upscaler:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, UpscalerKey(Settings.Upscaler));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("TSR Native (Default)"), TEXT("TSR \u539F\u751F (\u9ED8\u8BA4)")));
    }
    case ESettingId::FrameGeneration:
        return Settings.FrameGeneration >= 2 && Settings.FrameGeneration <= 4
            ? FString::Printf(TEXT("%dx"), Settings.FrameGeneration)
            : FString(TourLoc::Pick(TEXT("Off (Default)"), TEXT("\u5173 (\u9ED8\u8BA4)")));
    case ESettingId::AiDifficulty:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, AiDifficultyKey(Settings.AiDifficulty));
        return Index != INDEX_NONE ? Set.Labels[Index]
            : FString(TourLoc::Pick(TEXT("Medium (Default)"), TEXT("\u4E2D (\u9ED8\u8BA4)")));
    }
    case ESettingId::AiSpeedCap:
        return Settings.AiSpeedCapKph <= 0
            ? FString(TourLoc::Pick(TEXT("Script Default"), TEXT("\u9ED8\u8BA4\u65E0\u9650\u5236")))
            : FString::Printf(TEXT("%d km/h"), Settings.AiSpeedCapKph);
    case ESettingId::WheelRotationDeg:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, FString::FromInt(Settings.WheelRotationDeg));
        return Index != INDEX_NONE ? Set.Labels[Index] : FString::Printf(TEXT("%d DEG"), Settings.WheelRotationDeg);
    }
    default:
        return FString();
    }
}

bool IsAdjustable(ESettingId Id)
{
    const FOptionDef* Def = FindOption(Id);
    return Def && Def->Kind != EOptionKind::Action;
}

double NumericValue(const FTourSettings& Settings, ESettingId Id)
{
    double Value = 0.0;
    return GetDoubleField(Settings, Id, Value) ? Value : 0.0;
}

bool AdjustValue(FTourSettings& Settings, ESettingId Id, int32 Direction)
{
    const FOptionDef* Def = FindOption(Id);
    if (!Def || Def->Kind == EOptionKind::Action) return false;
    const FTourSettings Before = Settings;
    if (Def->Kind == EOptionKind::Toggle)
    {
        SetBoolField(Settings, Id, Direction >= 0);
    }
    else if (Def->Kind == EOptionKind::Slider)
    {
        double Value = 0.0;
        if (!GetDoubleField(Settings, Id, Value)) return false;
        const double Step = FMath::Max(1.0e-9, Def->Step);
        double Target = Value + Direction * Step;
        // Snap to the descriptor grid so repeated adjustments never drift.
        Target = Def->Min + FMath::RoundToDouble((Target - Def->Min) / Step) * Step;
        Target = FMath::Clamp(Target, Def->Min, Def->Max);
        SetDoubleField(Settings, Id, Target);
    }
    else if (Def->Kind == EOptionKind::Choice)
    {
        const FChoiceSet& Set = GetChoices(Id);
        if (Set.Keys.Num() <= 0) return false;
        int32 Index = ChoiceIndex(Id, CurrentChoiceKey(Settings, Id));
        if (Index == INDEX_NONE) Index = 0;
        Index = (Index + (Direction >= 0 ? 1 : -1) + Set.Keys.Num()) % Set.Keys.Num();
        if (!SetStringValue(Settings, Id, Set.Keys[Index])) return false;
    }
    Validate(Settings);
    return !Settings.Equals(Before);
}

bool ActivateValue(FTourSettings& Settings, ESettingId Id)
{
    const FOptionDef* Def = FindOption(Id);
    if (!Def || Def->Kind == EOptionKind::Action) return false;
    if (Def->Kind == EOptionKind::Toggle)
    {
        bool bValue = false;
        if (!GetBoolField(Settings, Id, bValue)) return false;
        const bool bChanged = bValue != !bValue;
        SetBoolField(Settings, Id, !bValue);
        return bChanged;
    }
    return AdjustValue(Settings, Id, 1);
}

void ResetToDefaults(FTourSettings& Settings)
{
    Settings = FTourSettings();
}

FString NormalizeBrakeMode(const FString& Mode, bool /*bFromCommandLine*/)
{
    // GT3 track setup ("race") is the sole car setup; "wet" overlays wet-track
    // weather conditions on the GT3 package. Retired road/sport/endurance/custom
    // modes resolve to "race".
    const FString Lower = LowerTrim(Mode);
    return Lower == TEXT("wet") ? FString(TEXT("wet")) : FString(TEXT("race"));
}

void Validate(FTourSettings& S)
{
    if (static_cast<uint8>(S.Language) > static_cast<uint8>(ETourLanguage::SimplifiedChinese)) S.Language = ETourLanguage::English;
    if (static_cast<uint8>(S.PhysicsMode) > static_cast<uint8>(EPhysicsMode::Compat)) S.PhysicsMode = EPhysicsMode::Overhaul;
    if (static_cast<uint8>(S.AiDifficulty) > static_cast<uint8>(EAIDifficulty::High)) S.AiDifficulty = EAIDifficulty::Medium;
    S.BrakeMode = NormalizeBrakeMode(S.BrakeMode, false);
    if (static_cast<uint8>(S.CameraView) > static_cast<uint8>(ECameraView::Bumper)) S.CameraView = ECameraView::Close;
    if (static_cast<uint8>(S.PerfOverlay) > static_cast<uint8>(EPerfOverlayMode::Detailed)) S.PerfOverlay = EPerfOverlayMode::Compact;
    if (static_cast<uint8>(S.WindowMode) > static_cast<uint8>(ETourWindowMode::Windowed)) S.WindowMode = ETourWindowMode::Default;
    if (static_cast<uint8>(S.Quality) > static_cast<uint8>(EQualityPreset::Cinematic)) S.Quality = EQualityPreset::EngineDefault;
    if (static_cast<uint8>(S.Upscaler) > static_cast<uint8>(EUpscaler::DlssPerformance)) S.Upscaler = EUpscaler::Native;
    if (S.FrameGeneration < 2 || S.FrameGeneration > 4) S.FrameGeneration = 0;
    if (S.FrameGeneration > 0) S.bReflex = true;
    ClampDynamicResFields(S.DynamicResTargetFps, S.DynamicResMinScreenPercentage, S.DynamicResMaxScreenPercentage);
    S.Resolution = LowerTrim(S.Resolution);
    if (!IsValidResolution(S.Resolution)) S.Resolution = TEXT("default");
    if (!IsValidFps(S.FpsCap)) S.FpsCap = 120;
    if (S.AiSpeedCapKph <= 0) S.AiSpeedCapKph = 0;
    else S.AiSpeedCapKph = FMath::Clamp(S.AiSpeedCapKph, 100, 173);
    S.GripScale = ClampFinite(S.GripScale, 0.60, 1.00, 1.00);
    S.TcLevel = ClampFinite(S.TcLevel, 0.0, 1.0, 0.25);
    S.Tc2Level = ClampFinite(S.Tc2Level, 0.0, 1.0, 0.50);
    S.EscLevel = ClampFinite(S.EscLevel, 0.0, 1.0, 0.35);
    if (static_cast<uint8>(S.CountersteerAssist) > static_cast<uint8>(ECountersteerAssist::Strong))
        S.CountersteerAssist = ECountersteerAssist::Off;
    if (static_cast<uint8>(S.DamageMode) > static_cast<uint8>(ETourDamageMode::Realistic))
        S.DamageMode = ETourDamageMode::Light;
    S.VectorLevel = ClampFinite(S.VectorLevel, 0.0, 1.0, 0.30);
    // Keep bAbs and AbsMode strictly synchronized.
    const FString LowerAbs = LowerTrim(S.AbsMode);
    if (LowerAbs == TEXT("off") || LowerAbs == TEXT("competition") || LowerAbs == TEXT("weak") ||
        LowerAbs == TEXT("default") || LowerAbs == TEXT("strong"))
        S.AbsMode = LowerAbs;
    else
        S.AbsMode = S.bAbs ? TEXT("default") : TEXT("off");
    if (!S.bAbs)
        S.AbsMode = TEXT("off");
    else if (S.AbsMode == TEXT("off"))
        S.AbsMode = TEXT("default");
    S.FovOffsetDeg = ClampFinite(S.FovOffsetDeg, -12.0, 18.0, 0.0);
    S.HeightOffsetCm = ClampFinite(S.HeightOffsetCm, -30.0, 50.0, 0.0);
    if (static_cast<uint8>(S.HudProfile) > static_cast<uint8>(EHudProfile::Off)) S.HudProfile = EHudProfile::Full;
    if (!S.bHud && S.HudProfile != EHudProfile::Off) S.HudProfile = EHudProfile::Off;
    S.bHud = (S.HudProfile != EHudProfile::Off);
    S.HudSafeZoneMarginPct = ClampFinite(S.HudSafeZoneMarginPct, 0.0, 0.20, 0.0);
    S.StandingsGapMode = (S.StandingsGapMode == 1) ? 1 : 0;
    if (S.MfdPinnedPage > 4) S.MfdPinnedPage = 0;
    S.MasterVolume = ClampFinite(S.MasterVolume, 0.0, 1.0, 1.0);
    S.EngineVolume = ClampFinite(S.EngineVolume, 0.0, 1.0, 1.0);
    S.RivalVolume = ClampFinite(S.RivalVolume, 0.0, 1.0, 1.0);
    S.TireVolume = ClampFinite(S.TireVolume, 0.0, 1.0, 1.0);
    S.WindVolume = ClampFinite(S.WindVolume, 0.0, 1.0, 1.0);
    S.MenuMusicVolume = ClampFinite(S.MenuMusicVolume, 0.0, 1.0, 1.0);
    if (static_cast<uint8>(S.AudioOutputMode) > static_cast<uint8>(EAudioOutputMode::Speakers))
        S.AudioOutputMode = EAudioOutputMode::Headphones;
    if (static_cast<uint8>(S.AudioDynamicRange) > static_cast<uint8>(EAudioDynamicRange::Night))
        S.AudioDynamicRange = EAudioDynamicRange::FullSim;
    S.SteeringSensitivity = ClampFinite(S.SteeringSensitivity, 0.50, 1.50, 1.00);
    S.SteeringCurve = ClampFinite(S.SteeringCurve, 0.60, 2.00, 1.00);
    S.SteeringDeadzone = ClampFinite(S.SteeringDeadzone, 0.0, 0.30, 0.11);
    S.BrakeGamma = ClampFinite(S.BrakeGamma, 0.80, 2.20, 1.00);
    S.FfbGain = ClampFinite(S.FfbGain, 0.0, 1.50, 1.00);
    S.FfbDamping = ClampFinite(S.FfbDamping, 0.0, 1.00, 0.15);
    S.FfbRoadDetail = ClampFinite(S.FfbRoadDetail, 0.0, 1.50, 1.00);
    if (!IsValidWheelRotation(S.WheelRotationDeg)) S.WheelRotationDeg = 540;
    if (const TourTrackRegistry::FTourTrackDescriptor* TrackDesc = TourTrackRegistry::Find(S.SelectedTrack))
        S.SelectedTrack = TrackDesc->TrackId.ToString();
    else
        S.SelectedTrack = TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::SilverstoneGP).TrackId.ToString();
    if (S.SessionLapCount < 0) S.SessionLapCount = 3;
    else if (S.SessionLapCount > 99) S.SessionLapCount = 99;
    for (int32 SlotIdx = 0; SlotIdx < FTourSettings::AiPersonalitySlotCount; ++SlotIdx)
    {
        FAiSlotPersonalityOverride& Slot = S.AiSlotPersonalities[SlotIdx];
        if (static_cast<uint8>(Slot.Mode) > static_cast<uint8>(EAiPersonalityOverrideMode::Custom))
        {
            Slot.Mode = EAiPersonalityOverrideMode::Default;
        }
        if (Slot.Mode == EAiPersonalityOverrideMode::Default)
        {
            const TourAI::EDriverArchetype DefArch = TourAI::FDriverDNA::DefaultGridArchetype(SlotIdx);
            Slot.Archetype = DefArch;
            Slot.CustomDNA = TourAI::FDriverDNA::ForArchetype(DefArch);
        }
        else if (Slot.Mode == EAiPersonalityOverrideMode::Preset)
        {
            Slot.Archetype = SanitizeArchetype(Slot.Archetype);
            Slot.CustomDNA = TourAI::FDriverDNA::ForArchetype(Slot.Archetype);
        }
        else
        {
            Slot.Archetype = SanitizeArchetype(Slot.Archetype);
            Slot.CustomDNA.Archetype = Slot.Archetype;
            Slot.CustomDNA = ClampDriverDNA(Slot.CustomDNA);
        }
    }
}

bool FAiSlotPersonalityOverride::Equals(const FAiSlotPersonalityOverride& Other) const
{
    if (Mode != Other.Mode) return false;
    if (Mode == EAiPersonalityOverrideMode::Default) return true;
    if (Archetype != Other.Archetype) return false;
    if (Mode == EAiPersonalityOverrideMode::Preset) return true;
    return Nearly(CustomDNA.LineStyleVU, Other.CustomDNA.LineStyleVU) &&
        Nearly(CustomDNA.BrakeAggression, Other.CustomDNA.BrakeAggression) &&
        Nearly(CustomDNA.RacecraftBoldness, Other.CustomDNA.RacecraftBoldness) &&
        Nearly(CustomDNA.DefenseCommitment, Other.CustomDNA.DefenseCommitment) &&
        Nearly(CustomDNA.PressureComposure, Other.CustomDNA.PressureComposure) &&
        Nearly(CustomDNA.TireManagement, Other.CustomDNA.TireManagement);
}

TourAI::FDriverDNA ClampDriverDNA(const TourAI::FDriverDNA& InDNA)
{
    const TourAI::EDriverArchetype SafeArch = SanitizeArchetype(InDNA.Archetype);
    const TourAI::FDriverDNA Def = TourAI::FDriverDNA::ForArchetype(SafeArch);
    TourAI::FDriverDNA Out;
    Out.Archetype = SafeArch;
    Out.LineStyleVU = ClampFinite(InDNA.LineStyleVU, -1.0, 1.0, Def.LineStyleVU);
    Out.BrakeAggression = ClampFinite(InDNA.BrakeAggression, 0.0, 1.0, Def.BrakeAggression);
    Out.RacecraftBoldness = ClampFinite(InDNA.RacecraftBoldness, 0.0, 1.0, Def.RacecraftBoldness);
    Out.DefenseCommitment = ClampFinite(InDNA.DefenseCommitment, 0.0, 1.0, Def.DefenseCommitment);
    Out.PressureComposure = ClampFinite(InDNA.PressureComposure, 0.0, 1.0, Def.PressureComposure);
    Out.TireManagement = ClampFinite(InDNA.TireManagement, 0.0, 1.0, Def.TireManagement);
    return Out;
}

TourAI::EDriverArchetype FTourSettings::GetEffectiveAiArchetype(int32 SlotIndex) const
{
    const TourAI::EDriverArchetype DefArch = TourAI::FDriverDNA::DefaultGridArchetype(SlotIndex);
    if (SlotIndex < 0 || SlotIndex >= AiPersonalitySlotCount) return DefArch;
    const FAiSlotPersonalityOverride& Slot = AiSlotPersonalities[SlotIndex];
    if (Slot.Mode == EAiPersonalityOverrideMode::Default) return DefArch;
    return SanitizeArchetype(Slot.Archetype);
}

TourAI::FDriverDNA FTourSettings::GetEffectiveAiDriverDNA(int32 SlotIndex) const
{
    const TourAI::EDriverArchetype DefArch = TourAI::FDriverDNA::DefaultGridArchetype(SlotIndex);
    if (SlotIndex < 0 || SlotIndex >= AiPersonalitySlotCount)
        return TourAI::FDriverDNA::ForArchetype(DefArch);
    const FAiSlotPersonalityOverride& Slot = AiSlotPersonalities[SlotIndex];
    if (Slot.Mode == EAiPersonalityOverrideMode::Default)
        return TourAI::FDriverDNA::ForArchetype(DefArch);
    if (Slot.Mode == EAiPersonalityOverrideMode::Preset)
        return TourAI::FDriverDNA::ForArchetype(SanitizeArchetype(Slot.Archetype));
    TourAI::FDriverDNA Out = ClampDriverDNA(Slot.CustomDNA);
    Out.Archetype = SanitizeArchetype(Slot.Archetype);
    return Out;
}

bool FTourSettings::IsAiSlotCustomPersonality(int32 SlotIndex) const
{
    return SlotIndex >= 0 && SlotIndex < AiPersonalitySlotCount &&
        AiSlotPersonalities[SlotIndex].Mode == EAiPersonalityOverrideMode::Custom;
}

bool FTourSettings::IsAiSlotDefaultPersonality(int32 SlotIndex) const
{
    return SlotIndex < 0 || SlotIndex >= AiPersonalitySlotCount ||
        AiSlotPersonalities[SlotIndex].Mode == EAiPersonalityOverrideMode::Default;
}

void FTourSettings::SetAiSlotArchetype(int32 SlotIndex, TourAI::EDriverArchetype Archetype)
{
    if (SlotIndex < 0 || SlotIndex >= AiPersonalitySlotCount) return;
    const TourAI::EDriverArchetype SafeArch = SanitizeArchetype(Archetype);
    const TourAI::EDriverArchetype DefArch = TourAI::FDriverDNA::DefaultGridArchetype(SlotIndex);
    FAiSlotPersonalityOverride& Slot = AiSlotPersonalities[SlotIndex];
    Slot.Archetype = SafeArch;
    Slot.CustomDNA = TourAI::FDriverDNA::ForArchetype(SafeArch);
    Slot.Mode = (SafeArch == DefArch) ? EAiPersonalityOverrideMode::Default : EAiPersonalityOverrideMode::Preset;
}

void FTourSettings::SetAiSlotCustomDNA(int32 SlotIndex, const TourAI::FDriverDNA& DNA)
{
    if (SlotIndex < 0 || SlotIndex >= AiPersonalitySlotCount) return;
    FAiSlotPersonalityOverride& Slot = AiSlotPersonalities[SlotIndex];
    TourAI::FDriverDNA Clamped = ClampDriverDNA(DNA);
    Slot.Mode = EAiPersonalityOverrideMode::Custom;
    Slot.Archetype = Clamped.Archetype;
    Slot.CustomDNA = Clamped;
}

void FTourSettings::ResetAiSlotPersonality(int32 SlotIndex)
{
    if (SlotIndex < 0 || SlotIndex >= AiPersonalitySlotCount) return;
    const TourAI::EDriverArchetype DefArch = TourAI::FDriverDNA::DefaultGridArchetype(SlotIndex);
    FAiSlotPersonalityOverride& Slot = AiSlotPersonalities[SlotIndex];
    Slot.Mode = EAiPersonalityOverrideMode::Default;
    Slot.Archetype = DefArch;
    Slot.CustomDNA = TourAI::FDriverDNA::ForArchetype(DefArch);
}

void FTourSettings::ResetAllAiPersonalities()
{
    for (int32 I = 0; I < AiPersonalitySlotCount; ++I)
    {
        ResetAiSlotPersonality(I);
    }
}

bool FTourSettings::HasCustomAiPersonalities() const
{
    for (int32 I = 0; I < AiPersonalitySlotCount; ++I)
    {
        if (AiSlotPersonalities[I].Mode != EAiPersonalityOverrideMode::Default) return true;
    }
    return false;
}

bool FTourSettings::Equals(const FTourSettings& O) const
{
    return Language == O.Language && PhysicsMode == O.PhysicsMode && BrakeMode == O.BrakeMode && bBrakeAssist == O.bBrakeAssist &&
        Nearly(GripScale, O.GripScale) && bAbs == O.bAbs && AbsMode == O.AbsMode && bEbd == O.bEbd && DamageMode == O.DamageMode &&
        Nearly(TcLevel, O.TcLevel) && Nearly(Tc2Level, O.Tc2Level) &&
        Nearly(EscLevel, O.EscLevel) && CountersteerAssist == O.CountersteerAssist && Nearly(VectorLevel, O.VectorLevel) &&
        bLaunchControl == O.bLaunchControl && bManualShiftMode == O.bManualShiftMode &&
        bCornerAdvice == O.bCornerAdvice && bManualCooldownLap == O.bManualCooldownLap &&
        AiDifficulty == O.AiDifficulty && AiSpeedCapKph == O.AiSpeedCapKph &&
        CameraView == O.CameraView && Nearly(FovOffsetDeg, O.FovOffsetDeg) && Nearly(HeightOffsetCm, O.HeightOffsetCm) &&
        HudProfile == O.HudProfile && bHud == O.bHud && bShowProximityRadar == O.bShowProximityRadar && Nearly(HudSafeZoneMarginPct, O.HudSafeZoneMarginPct) && bSpectateBroadcastHud == O.bSpectateBroadcastHud && StandingsGapMode == O.StandingsGapMode && MfdPinnedPage == O.MfdPinnedPage && PerfOverlay == O.PerfOverlay && WindowMode == O.WindowMode && Resolution == O.Resolution && bVSync == O.bVSync &&
        FpsCap == O.FpsCap && Quality == O.Quality && bReflections == O.bReflections && bClouds == O.bClouds &&
        bStormLightning == O.bStormLightning &&
        UpscalingEquals(O) &&
        Nearly(MasterVolume, O.MasterVolume) && Nearly(EngineVolume, O.EngineVolume) &&
        Nearly(RivalVolume, O.RivalVolume) &&
        Nearly(TireVolume, O.TireVolume) && Nearly(WindVolume, O.WindVolume) &&
        Nearly(MenuMusicVolume, O.MenuMusicVolume) &&
        AudioOutputMode == O.AudioOutputMode && AudioDynamicRange == O.AudioDynamicRange &&
        Nearly(SteeringSensitivity, O.SteeringSensitivity) && Nearly(SteeringCurve, O.SteeringCurve) &&
        Nearly(SteeringDeadzone, O.SteeringDeadzone) && Nearly(BrakeGamma, O.BrakeGamma) &&
        bGamepadHaptics == O.bGamepadHaptics && Nearly(FfbGain, O.FfbGain) &&
        Nearly(FfbDamping, O.FfbDamping) && Nearly(FfbRoadDetail, O.FfbRoadDetail) && bFfbInvert == O.bFfbInvert &&
        WheelRotationDeg == O.WheelRotationDeg &&
        SelectedTrack.Equals(O.SelectedTrack, ESearchCase::IgnoreCase) &&
        SessionLapCount == O.SessionLapCount &&
        [&]()
        {
            for (int32 I = 0; I < AiPersonalitySlotCount; ++I)
            {
                if (!AiSlotPersonalities[I].Equals(O.AiSlotPersonalities[I])) return false;
            }
            return true;
        }();
}

bool FTourSettings::PhysicsEquals(const FTourSettings& O) const
{
    return PhysicsMode == O.PhysicsMode && BrakeMode == O.BrakeMode && bBrakeAssist == O.bBrakeAssist &&
        Nearly(GripScale, O.GripScale) && bAbs == O.bAbs && AbsMode == O.AbsMode && bEbd == O.bEbd && bEbdOverridden == O.bEbdOverridden &&
        DamageMode == O.DamageMode &&
        Nearly(TcLevel, O.TcLevel) && Nearly(Tc2Level, O.Tc2Level) && bTc2Overridden == O.bTc2Overridden &&
        Nearly(EscLevel, O.EscLevel) && bEscOverridden == O.bEscOverridden &&
        CountersteerAssist == O.CountersteerAssist &&
        Nearly(VectorLevel, O.VectorLevel) &&
        bLaunchControl == O.bLaunchControl && bManualShiftMode == O.bManualShiftMode;
}

bool FTourSettings::UpscalingEquals(const FTourSettings& O) const
{
    return Upscaler == O.Upscaler && bReflex == O.bReflex &&
        bRayReconstruction == O.bRayReconstruction && FrameGeneration == O.FrameGeneration &&
        bDynamicResolution == O.bDynamicResolution &&
        DynamicResTargetFps == O.DynamicResTargetFps &&
        FMath::IsNearlyEqual(DynamicResMinScreenPercentage, O.DynamicResMinScreenPercentage, 1.e-3f) &&
        FMath::IsNearlyEqual(DynamicResMaxScreenPercentage, O.DynamicResMaxScreenPercentage, 1.e-3f);
}

FString DefaultConfigPath()
{
    FString Path = FPaths::ProjectSavedDir() / TEXT("UserSettings.ini");
    Path.ReplaceInline(TEXT("\\"), TEXT("/"));
    return Path;
}

FString ResolveConfigPath(const TCHAR* CommandLine)
{
    FString Path;
    if (CommandLine && FParse::Value(CommandLine, TEXT("TourSettingsFile="), Path, false) && !Path.IsEmpty())
    {
        if (FPaths::IsRelative(Path)) Path = FPaths::ProjectDir() / Path;
        FString Full = FPaths::ConvertRelativePathToFull(Path);
        Full.ReplaceInline(TEXT("\\"), TEXT("/"));
        return Full;
    }
    FString Full = FPaths::ConvertRelativePathToFull(DefaultConfigPath());
    Full.ReplaceInline(TEXT("\\"), TEXT("/"));
    return Full;
}

FString FriendlyPath(const FString& AbsolutePath)
{
    FString Path = AbsolutePath;
    Path.ReplaceInline(TEXT("\\"), TEXT("/"));
    FString Project = FPaths::ConvertRelativePathToFull(FPaths::ProjectDir());
    Project.ReplaceInline(TEXT("\\"), TEXT("/"));
    if (Path.StartsWith(Project, ESearchCase::IgnoreCase))
        return Path.Mid(Project.Len());
    return Path;
}

bool LoadFromFile(FTourSettings& InOut, const FString& Path, FString* OutError)
{
    FString Content;
    if (!IFileManager::Get().FileExists(*Path) || !FFileHelper::LoadFileToString(Content, *Path))
    {
        if (OutError) *OutError = FString::Printf(TEXT("Cannot read settings file %s"), *Path);
        return false;
    }
    if (Content.StartsWith(TEXT("\xFEFF"))) Content.RightInline(Content.Len() - 1);
    TArray<FString> Lines;
    Content.ParseIntoArrayLines(Lines, false);
    FString Section;
    TArray<FString> Warnings;
    bool bSawAbsMode = false;
    bool bSawBrakingAid = false;
    for (int32 LineIndex = 0; LineIndex < Lines.Num(); ++LineIndex)
    {
        FString Line = Lines[LineIndex].TrimStartAndEnd();
        if (Line.IsEmpty() || Line.StartsWith(TEXT(";")) || Line.StartsWith(TEXT("#"))) continue;
        if (Line.StartsWith(TEXT("[")) && Line.EndsWith(TEXT("]")))
        {
            Section = Line.Mid(1, Line.Len() - 2).TrimStartAndEnd();
            continue;
        }
        int32 Eq = INDEX_NONE;
        if (!Line.FindChar(TEXT('='), Eq) || Eq <= 0)
        {
            Warnings.Add(FString::Printf(TEXT("line %d: malformed"), LineIndex + 1));
            continue;
        }
        const FString Key = Line.Left(Eq).TrimStartAndEnd();
        const FString Value = Line.Mid(Eq + 1).TrimStartAndEnd();
        if (FCString::Stricmp(*Section, TEXT("Display")) == 0 && FCString::Stricmp(*Key, TEXT("StormLightning")) == 0)
        {
            bool bLightVal = true;
            if (ParseBoolText(Value, bLightVal))
            {
                InOut.bStormLightning = bLightVal;
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Display")) == 0 && FCString::Stricmp(*Key, TEXT("HudProfile")) == 0)
        {
            if (!SetStringValue(InOut, ESettingId::Hud, Value))
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Display")) == 0 && FCString::Stricmp(*Key, TEXT("MfdPinnedPage")) == 0)
        {
            uint8 MfdVal = 0;
            if (TryParseMfdPinnedPage(Value, MfdVal))
            {
                InOut.MfdPinnedPage = MfdVal;
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Upscaling")) == 0)
        {
            if (FCString::Stricmp(*Key, TEXT("DynamicRes")) == 0)
            {
                bool bDynVal = false;
                if (ParseBoolText(Value, bDynVal)) InOut.bDynamicResolution = bDynVal;
                else Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
                continue;
            }
            if (FCString::Stricmp(*Key, TEXT("DynamicResTargetFps")) == 0)
            {
                if (IsNumericText(Value)) InOut.DynamicResTargetFps = FCString::Atoi(*Value);
                else Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
                continue;
            }
            if (FCString::Stricmp(*Key, TEXT("DynamicResMinPct")) == 0)
            {
                if (IsNumericText(Value)) InOut.DynamicResMinScreenPercentage = FCString::Atof(*Value);
                else Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
                continue;
            }
            if (FCString::Stricmp(*Key, TEXT("DynamicResMaxPct")) == 0)
            {
                if (IsNumericText(Value)) InOut.DynamicResMaxScreenPercentage = FCString::Atof(*Value);
                else Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
                continue;
            }
        }
        if (FCString::Stricmp(*Section, TEXT("Session")) == 0 && FCString::Stricmp(*Key, TEXT("Track")) == 0)
        {
            if (const TourTrackRegistry::FTourTrackDescriptor* TrackDesc = TourTrackRegistry::Find(Value))
            {
                InOut.SelectedTrack = TrackDesc->TrackId.ToString();
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: unknown track [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Session")) == 0 && FCString::Stricmp(*Key, TEXT("LapCount")) == 0)
        {
            if (Value.IsNumeric())
            {
                InOut.SessionLapCount = FMath::Clamp(FCString::Atoi(*Value), 0, 99);
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid lap count [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("AiLineup")) == 0)
        {
            int32 SlotIdx = INDEX_NONE;
            bool bIsDna = false;
            if (ParseAiSlotKey(Key, SlotIdx, bIsDna))
            {
                if (!bIsDna)
                {
                    TourAI::EDriverArchetype ParsedArch = TourAI::FDriverDNA::DefaultGridArchetype(SlotIdx);
                    if (TourAI::FDriverDNA::ParseArchetype(Value, ParsedArch))
                    {
                        if (InOut.IsAiSlotCustomPersonality(SlotIdx))
                        {
                            InOut.AiSlotPersonalities[SlotIdx].Archetype = ParsedArch;
                            InOut.AiSlotPersonalities[SlotIdx].CustomDNA.Archetype = ParsedArch;
                        }
                        else
                        {
                            InOut.SetAiSlotArchetype(SlotIdx, ParsedArch);
                        }
                    }
                    else
                    {
                        Warnings.Add(FString::Printf(TEXT("line %d: invalid AI archetype [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
                    }
                }
                else
                {
                    const TourAI::EDriverArchetype BaseArch = InOut.GetEffectiveAiArchetype(SlotIdx);
                    TourAI::FDriverDNA ParsedDna;
                    if (ParseDriverDnaCsv(Value, BaseArch, ParsedDna))
                    {
                        InOut.SetAiSlotCustomDNA(SlotIdx, ParsedDna);
                    }
                    else
                    {
                        Warnings.Add(FString::Printf(TEXT("line %d: invalid AI DNA [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
                    }
                }
                continue;
            }
        }
        // Legacy INI key migration & clean retirement of removed engineering/duplicate UI knobs:
        if (FCString::Stricmp(*Section, TEXT("Brakes")) == 0 && FCString::Stricmp(*Key, TEXT("ABS")) == 0)
        {
            bool bAbsVal = true;
            if (ParseBoolText(Value, bAbsVal))
            {
                InOut.bAbs = bAbsVal;
                if (!bAbsVal) InOut.AbsMode = TEXT("off");
                else if (!bSawAbsMode && LowerTrim(InOut.AbsMode) == TEXT("off")) InOut.AbsMode = TEXT("default");
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Brakes")) == 0 && FCString::Stricmp(*Key, TEXT("Assist")) == 0)
        {
            bool bAssistVal = false;
            if (ParseBoolText(Value, bAssistVal))
            {
                if (!bSawBrakingAid) InOut.bBrakeAssist = bAssistVal;
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Driving")) == 0 && FCString::Stricmp(*Key, TEXT("CornerAdvice")) == 0)
        {
            bool bAdviceVal = true;
            if (ParseBoolText(Value, bAdviceVal))
            {
                if (!bSawBrakingAid) InOut.bCornerAdvice = bAdviceVal;
            }
            else
            {
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            }
            continue;
        }
        if (FCString::Stricmp(*Section, TEXT("Assists")) == 0 && FCString::Stricmp(*Key, TEXT("ESP")) == 0)
        {
            if (!SetStringValue(InOut, ESettingId::EscLevel, Value))
                Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            continue;
        }
        // Retired UI-only debug/vehicle-native keys stay at calibrated vehicle defaults (CLI still overrides).
        const bool bRetiredLegacyKey =
            (FCString::Stricmp(*Section, TEXT("Physics")) == 0 && (FCString::Stricmp(*Key, TEXT("GripScale")) == 0 || FCString::Stricmp(*Key, TEXT("Mode")) == 0)) ||
            (FCString::Stricmp(*Section, TEXT("Brakes")) == 0 && (FCString::Stricmp(*Key, TEXT("EBD")) == 0 || FCString::Stricmp(*Key, TEXT("Mode")) == 0)) ||
            (FCString::Stricmp(*Section, TEXT("Assists")) == 0 && (FCString::Stricmp(*Key, TEXT("TC2")) == 0 || FCString::Stricmp(*Key, TEXT("Vector")) == 0 || FCString::Stricmp(*Key, TEXT("Launch")) == 0));
        if (bRetiredLegacyKey)
        {
            continue;
        }
        const FOptionDef* Match = nullptr;
        for (const FOptionDef& Def : Options())
        {
            if (Def.Key[0] == 0 || !Def.Section || FCString::Stricmp(*Section, Def.Section) != 0 ||
                FCString::Stricmp(*Key, Def.Key) != 0)
                continue;
            Match = &Def;
            break;
        }
        if (!Match)
        {
            Warnings.Add(FString::Printf(TEXT("line %d: unknown key [%s] %s"), LineIndex + 1, *Section, *Key));
            continue;
        }
        if (!SetStringValue(InOut, Match->Id, Value))
        {
            Warnings.Add(FString::Printf(TEXT("line %d: invalid value [%s] %s=%s"), LineIndex + 1, *Section, *Key, *Value));
            continue;
        }
        if (Match->Id == ESettingId::AbsMode) bSawAbsMode = true;
        if (Match->Id == ESettingId::BrakingAid) bSawBrakingAid = true;
    }
    Validate(InOut);
    if (OutError) *OutError = FString::Join(Warnings, TEXT("; "));
    return true;
}

bool SaveToFile(const FTourSettings& InSettings, const FString& Path, FString* OutError)
{
    FTourSettings Settings = InSettings;
    Validate(Settings);
    const FString Dir = FPaths::GetPath(Path);
    if (!Dir.IsEmpty()) IFileManager::Get().MakeDirectory(*Dir, true);
    FString Content;
    Content += TEXT("; UnrealTour user settings (in-game Settings screen, F1 / gamepad Start).\n");
    Content += TEXT("; Delete this file, or use Reset Defaults (R) + Apply & Save (F) in Settings, to restore defaults.\n");
    Content += TEXT("; Command-line flags override these values for that launch.\n\n");
    int32 SectionCount = 0;
    const TCHAR* const* Sections = SectionOrder(SectionCount);
    for (int32 S = 0; S < SectionCount; ++S)
    {
        bool bWroteSection = false;
        for (const FOptionDef& Def : Options())
        {
            if (Def.Key[0] == 0 || FCString::Stricmp(Def.Section, Sections[S]) != 0) continue;
            if (!bWroteSection)
            {
                Content += FString::Printf(TEXT("[%s]\n"), Sections[S]);
                bWroteSection = true;
            }
            Content += FString::Printf(TEXT("%s=%s\n"), Def.Key, *GetStringValue(Settings, Def.Id));
            if (Def.Id == ESettingId::SpectateBroadcastHud)
            {
                Content += FString::Printf(TEXT("MfdPinnedPage=%s\n"), MfdPinnedPageKey(Settings.MfdPinnedPage));
            }
            if (Def.Id == ESettingId::Clouds)
            {
                Content += FString::Printf(TEXT("StormLightning=%s\n"), Settings.bStormLightning ? TEXT("true") : TEXT("false"));
            }
            if (Def.Id == ESettingId::FrameGeneration)
            {
                Content += FString::Printf(TEXT("DynamicRes=%s\n"), Settings.bDynamicResolution ? TEXT("true") : TEXT("false"));
                Content += FString::Printf(TEXT("DynamicResTargetFps=%d\n"), Settings.DynamicResTargetFps);
                Content += FString::Printf(TEXT("DynamicResMinPct=%.1f\n"), Settings.DynamicResMinScreenPercentage);
                Content += FString::Printf(TEXT("DynamicResMaxPct=%.1f\n"), Settings.DynamicResMaxScreenPercentage);
            }
        }
        if (bWroteSection) Content += TEXT("\n");
    }
    Content += TEXT("[Session]\n");
    Content += FString::Printf(TEXT("Track=%s\n"), *Settings.SelectedTrack);
    Content += FString::Printf(TEXT("LapCount=%d\n\n"), Settings.SessionLapCount);
    if (Settings.HasCustomAiPersonalities())
    {
        Content += TEXT("[AiLineup]\n");
        for (int32 I = 0; I < FTourSettings::AiPersonalitySlotCount; ++I)
        {
            const FAiSlotPersonalityOverride& Slot = Settings.AiSlotPersonalities[I];
            if (Slot.Mode == EAiPersonalityOverrideMode::Default) continue;
            Content += FString::Printf(TEXT("Slot%dArchetype=%s\n"), I, ArchetypeIniKey(Slot.Archetype));
            if (Slot.Mode == EAiPersonalityOverrideMode::Custom)
            {
                const TourAI::FDriverDNA D = ClampDriverDNA(Slot.CustomDNA);
                Content += FString::Printf(TEXT("Slot%dDNA=%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n"),
                    I, D.LineStyleVU, D.BrakeAggression, D.RacecraftBoldness,
                    D.DefenseCommitment, D.PressureComposure, D.TireManagement);
            }
        }
        Content += TEXT("\n");
    }
    const bool bOk = FFileHelper::SaveStringToFile(Content, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    if (!bOk && OutError) *OutError = FString::Printf(TEXT("Cannot write settings file %s"), *Path);
    if (bOk && OutError) OutError->Reset();
    return bOk;
}

FCliOverrides ParseCommandLine(const TCHAR* Args)
{
    FCliOverrides Cli;
    const TCHAR* Stream = Args ? Args : TEXT("");
    auto Add = [&Cli](const FString& Name) { Cli.ActiveOverrides.Add(Name); };

    const bool bPhysicsCompat = FParse::Param(Stream, TEXT("TourPhysicsCompat"));
    FString PhysicsText;
    if (FParse::Value(Stream, TEXT("TourPhysicsMode="), PhysicsText))
    {
        const FString Lower = LowerTrim(PhysicsText);
        if (Lower == TEXT("active") || Lower == TEXT("overhaul") || Lower == TEXT("full"))
        {
            Cli.PhysicsMode = EPhysicsMode::Overhaul;
            Add(FString::Printf(TEXT("TourPhysicsMode=%s"), *Lower));
        }
        else if (Lower == TEXT("compat") || Lower == TEXT("rollback"))
        {
            Cli.PhysicsMode = EPhysicsMode::Compat;
            Add(FString::Printf(TEXT("TourPhysicsMode=%s"), *Lower));
        }
    }
    if (bPhysicsCompat)
    {
        Cli.PhysicsMode = EPhysicsMode::Compat;
        Add(TEXT("TourPhysicsCompat"));
    }

    FString BrakeText;
    if (FParse::Value(Stream, TEXT("TourBrakeMode="), BrakeText))
    {
        Cli.BrakeMode = NormalizeBrakeMode(BrakeText, true);
        Add(FString::Printf(TEXT("TourBrakeMode=%s"), *Cli.BrakeMode.GetValue()));
    }

    FString BrakingAidText;
    if (FParse::Value(Stream, TEXT("TourBrakingAid="), BrakingAidText))
    {
        EBrakingAid ParsedAid = EBrakingAid::HudCue;
        if (TryParseBrakingAid(BrakingAidText, ParsedAid))
        {
            Cli.CornerAdvice = (ParsedAid != EBrakingAid::Off);
            Cli.BrakeAssist = (ParsedAid == EBrakingAid::AutoBrake);
            Add(FString::Printf(TEXT("TourBrakingAid=%s"), BrakingAidKey(ParsedAid)));
        }
    }
    const bool bBrakeAssistFlag = FParse::Param(Stream, TEXT("TourBrakeAssist"));
    FString AssistText;
    const bool bBrakeAssistValue = FParse::Value(Stream, TEXT("TourBrakeAssist="), AssistText);
    if (bBrakeAssistFlag || bBrakeAssistValue)
    {
        bool bValue = true;
        if (bBrakeAssistValue) ParseBoolText(AssistText, bValue);
        Cli.BrakeAssist = bValue;
        Add(FString::Printf(TEXT("TourBrakeAssist=%d"), bValue ? 1 : 0));
    }
    if (FParse::Param(Stream, TEXT("TourNoBrakeAssist")))
    {
        Cli.BrakeAssist = false;
        Add(TEXT("TourNoBrakeAssist"));
    }

    double GripValue = 0.0;
    if (FParse::Value(Stream, TEXT("TourGripScale="), GripValue) && FMath::IsFinite(GripValue))
    {
        Cli.GripScale = FMath::Clamp(GripValue, 0.60, 1.00);
        Add(FString::Printf(TEXT("TourGripScale=%.3f"), *Cli.GripScale));
    }

    double BrakeGammaVal = 0.0;
    if (FParse::Value(Stream, TEXT("TourBrakeGamma="), BrakeGammaVal) && FMath::IsFinite(BrakeGammaVal))
    {
        Cli.BrakeGamma = FMath::Clamp(BrakeGammaVal, 0.80, 2.20);
        Add(FString::Printf(TEXT("TourBrakeGamma=%.2f"), *Cli.BrakeGamma));
    }

    FString HudProfileText;
    if (FParse::Value(Stream, TEXT("TourHudProfile="), HudProfileText) ||
        FParse::Value(Stream, TEXT("TourHud="), HudProfileText))
    {
        EHudProfile ParsedProfile = EHudProfile::Full;
        if (TryParseHudProfile(HudProfileText, ParsedProfile))
        {
            Cli.HudProfile = ParsedProfile;
            Add(FString::Printf(TEXT("TourHudProfile=%s"), HudProfileKey(ParsedProfile)));
        }
    }

    double SafeZoneVal = 0.0;
    if (FParse::Value(Stream, TEXT("TourHudSafeZone="), SafeZoneVal) && FMath::IsFinite(SafeZoneVal))
    {
        const double NormVal = (SafeZoneVal > 1.0) ? (SafeZoneVal * 0.01) : SafeZoneVal;
        Cli.HudSafeZoneMarginPct = FMath::Clamp(NormVal, 0.0, 0.20);
        Add(FString::Printf(TEXT("TourHudSafeZone=%.0f%%"), (*Cli.HudSafeZoneMarginPct) * 100.0));
    }

    FString DamageText;
    if (FParse::Value(Stream, TEXT("TourDamageMode="), DamageText) ||
        FParse::Value(Stream, TEXT("TourDamage="), DamageText))
    {
        ETourDamageMode ParsedDamage = ETourDamageMode::Light;
        if (TryParseDamageMode(DamageText, ParsedDamage))
        {
            Cli.DamageMode = ParsedDamage;
            Add(FString::Printf(TEXT("TourDamageMode=%s"), DamageModeKey(ParsedDamage)));
        }
    }

    FString PresetText;
    if (FParse::Value(Stream, TEXT("TourDriveMode="), PresetText) ||
        FParse::Value(Stream, TEXT("TourAssistPreset="), PresetText))
    {
        Cli.AssistPreset = LowerTrim(PresetText);
        Add(FString::Printf(TEXT("TourDriveMode=%s"), *Cli.AssistPreset.GetValue()));
    }

    auto ReadCliBool = [&](const TCHAR* Key, bool& bOut) -> bool
    {
        FString S;
        if (!FParse::Value(Stream, Key, S)) return false;
        return ParseBoolText(S, bOut);
    };
    auto IsAbsModeName = [](const FString& Lower) -> bool
    {
        return Lower == TEXT("off") || Lower == TEXT("weak") || Lower == TEXT("default") ||
            Lower == TEXT("strong") || Lower == TEXT("competition") || Lower == TEXT("race");
    };

    bool bToggle = false;
    if (ReadCliBool(TEXT("TourABS="), bToggle) || ReadCliBool(TEXT("ABS="), bToggle))
    {
        Cli.Abs = bToggle;
        Add(FString::Printf(TEXT("TourABS=%d"), bToggle ? 1 : 0));
    }
    FString AbsModeText;
    if (FParse::Value(Stream, TEXT("TourAbsMode="), AbsModeText) ||
        FParse::Value(Stream, TEXT("TourABS="), AbsModeText) ||
        FParse::Value(Stream, TEXT("ABS="), AbsModeText))
    {
        const FString Lower = LowerTrim(AbsModeText);
        if (IsAbsModeName(Lower))
        {
            Cli.AbsMode = Lower;
            Cli.Abs = (Lower != TEXT("off"));
            Add(FString::Printf(TEXT("TourAbsMode=%s"), *Lower));
        }
    }
    if (ReadCliBool(TEXT("TourEBD="), bToggle) || ReadCliBool(TEXT("EBD="), bToggle))
    {
        Cli.Ebd = bToggle;
        Add(FString::Printf(TEXT("TourEBD=%d"), bToggle ? 1 : 0));
    }
    if (ReadCliBool(TEXT("TourEbdPerWheel="), bToggle))
    {
        Cli.EbdPerWheel = bToggle;
        Add(FString::Printf(TEXT("TourEbdPerWheel=%d"), bToggle ? 1 : 0));
    }
    double AssistNum = 0.0;
    FString TcText;
    if (FParse::Value(Stream, TEXT("TourTC="), TcText) || FParse::Value(Stream, TEXT("TC="), TcText))
    {
        ETcLevel ParsedTc = ETcLevel::Low;
        if (TryParseTcTier(TcText, ParsedTc))
        {
            Cli.TcLevel = TcLevelToScalar(ParsedTc);
            Add(FString::Printf(TEXT("TourTC=%s"), TcLevelKey(ParsedTc)));
        }
        else if (IsNumericText(TcText))
        {
            const double ParsedNum = FCString::Atod(*TcText);
            if (FMath::IsFinite(ParsedNum))
            {
                Cli.TcLevel = FMath::Clamp(ParsedNum, 0.0, 1.0);
                Add(FString::Printf(TEXT("TourTC=%.2f"), *Cli.TcLevel));
            }
        }
    }
    if ((FParse::Value(Stream, TEXT("TourTC2="), AssistNum) || FParse::Value(Stream, TEXT("TC2="), AssistNum)) &&
        FMath::IsFinite(AssistNum))
    {
        Cli.Tc2Level = FMath::Clamp(AssistNum, 0.0, 1.0);
        Add(FString::Printf(TEXT("TourTC2=%.2f"), *Cli.Tc2Level));
    }
    FString EscText;
    if (FParse::Value(Stream, TEXT("TourESC="), EscText) || FParse::Value(Stream, TEXT("ESC="), EscText) ||
        FParse::Value(Stream, TEXT("TourESP="), EscText) || FParse::Value(Stream, TEXT("ESP="), EscText))
    {
        EEspLevel ParsedEsp = EEspLevel::Weak;
        if (TryParseEspTier(EscText, ParsedEsp))
        {
            Cli.EscLevel = EspLevelToScalar(ParsedEsp);
            Add(FString::Printf(TEXT("TourESP=%s"), EspLevelKey(ParsedEsp)));
        }
        else if (IsNumericText(EscText))
        {
            const double ParsedNum = FCString::Atod(*EscText);
            if (FMath::IsFinite(ParsedNum))
            {
                Cli.EscLevel = FMath::Clamp(ParsedNum, 0.0, 1.0);
                Add(FString::Printf(TEXT("TourESC=%.2f"), *Cli.EscLevel));
            }
        }
    }
    FString CountersteerText;
    if (FParse::Value(Stream, TEXT("TourCountersteerAssist="), CountersteerText) ||
        FParse::Value(Stream, TEXT("TourCountersteer="), CountersteerText))
    {
        const FString Lower = LowerTrim(CountersteerText);
        if (Lower == TEXT("off") || Lower == TEXT("0") || Lower == TEXT("weak") || Lower == TEXT("low") ||
            Lower == TEXT("1") || Lower == TEXT("strong") || Lower == TEXT("high") || Lower == TEXT("2"))
        {
            const ECountersteerAssist Parsed = TourSteering::ParseCountersteerAssist(Lower);
            Cli.CountersteerAssist = Parsed;
            Add(FString::Printf(TEXT("TourCountersteerAssist=%s"), CountersteerAssistKey(Parsed)));
        }
    }
    if ((FParse::Value(Stream, TEXT("TourVector="), AssistNum) || FParse::Value(Stream, TEXT("Vector="), AssistNum)) &&
        FMath::IsFinite(AssistNum))
    {
        Cli.VectorLevel = FMath::Clamp(AssistNum, 0.0, 1.0);
        Add(FString::Printf(TEXT("TourVector=%.2f"), *Cli.VectorLevel));
    }
    if (ReadCliBool(TEXT("TourLaunch="), bToggle) || ReadCliBool(TEXT("Launch="), bToggle))
    {
        Cli.LaunchControl = bToggle;
        Add(FString::Printf(TEXT("TourLaunch=%d"), bToggle ? 1 : 0));
    }
    if (ReadCliBool(TEXT("TourManualShift="), bToggle))
    {
        Cli.ManualShiftMode = bToggle;
        Add(FString::Printf(TEXT("TourManualShift=%d"), bToggle ? 1 : 0));
    }
    else if (FParse::Param(Stream, TEXT("TourManualShift")))
    {
        Cli.ManualShiftMode = true;
        Add(TEXT("TourManualShift=1"));
    }
    FString LaunchModeText;
    if (FParse::Value(Stream, TEXT("TourLaunchMode="), LaunchModeText))
    {
        const FString Lower = LowerTrim(LaunchModeText);
        const int32 Mode = (Lower == TEXT("staged") || Lower == TEXT("1")) ? 1 :
            ((Lower == TEXT("pro") || Lower == TEXT("race") || Lower == TEXT("2")) ? 2 : 0);
        Cli.LaunchMode = Mode;
        Add(FString::Printf(TEXT("TourLaunchMode=%d"), Mode));
    }
    if (FParse::Value(Stream, TEXT("TourWetness="), AssistNum) && FMath::IsFinite(AssistNum))
    {
        Cli.Wetness = FMath::Clamp(AssistNum, 0.0, 1.0);
        Add(FString::Printf(TEXT("TourWetness=%.2f"), *Cli.Wetness));
    }
    if (ReadCliBool(TEXT("TourWheelDynamics="), bToggle))
    {
        Cli.WheelDynamics = bToggle;
        Add(FString::Printf(TEXT("TourWheelDynamics=%d"), bToggle ? 1 : 0));
    }
    if (ReadCliBool(TEXT("TourWheelSensor="), bToggle))
    {
        Cli.WheelSensor = bToggle;
        Add(FString::Printf(TEXT("TourWheelSensor=%d"), bToggle ? 1 : 0));
    }

    FString AiDiffText;
    if (FParse::Value(Stream, TEXT("TourAIDifficulty="), AiDiffText))
    {
        const FString Lower = LowerTrim(AiDiffText);
        if (Lower == TEXT("low") || Lower == TEXT("easy") || Lower == TEXT("0"))
        {
            Cli.AiDifficulty = EAIDifficulty::Low;
            Add(TEXT("TourAIDifficulty=low"));
        }
        else if (Lower == TEXT("medium") || Lower == TEXT("med") || Lower == TEXT("normal") || Lower == TEXT("1"))
        {
            Cli.AiDifficulty = EAIDifficulty::Medium;
            Add(TEXT("TourAIDifficulty=medium"));
        }
        else if (Lower == TEXT("high") || Lower == TEXT("hard") || Lower == TEXT("pro") || Lower == TEXT("2"))
        {
            Cli.AiDifficulty = EAIDifficulty::High;
            Add(TEXT("TourAIDifficulty=high"));
        }
    }

    int32 CapValue = 0;
    if (FParse::Value(Stream, TEXT("TourCap="), CapValue))
    {
        Cli.AiSpeedCap = FMath::Clamp(CapValue, 100, 173);
        Add(FString::Printf(TEXT("TourCap=%d"), *Cli.AiSpeedCap));
    }

    if (FParse::Param(Stream, TEXT("TourNoCue")))
    {
        Cli.CornerAdvice = false;
        Add(TEXT("TourNoCue"));
    }
    else if (FParse::Param(Stream, TEXT("TourCue")))
    {
        Cli.CornerAdvice = true;
        Add(TEXT("TourCue"));
    }

    if (ReadCliBool(TEXT("TourManualCooldown="), bToggle))
    {
        Cli.ManualCooldownLap = bToggle;
        Add(FString::Printf(TEXT("TourManualCooldown=%d"), bToggle ? 1 : 0));
    }
    else if (FParse::Param(Stream, TEXT("TourManualCooldown")))
    {
        Cli.ManualCooldownLap = true;
        Add(TEXT("TourManualCooldown=1"));
    }

    FString CameraViewText;
    if (FParse::Value(Stream, TEXT("TourCameraView="), CameraViewText))
    {
        ECameraView ParsedCam = ECameraView::Close;
        if (TryParseCameraView(CameraViewText, ParsedCam))
        {
            Cli.CameraView = ParsedCam;
            Add(FString::Printf(TEXT("TourCameraView=%s"), CameraKey(ParsedCam)));
        }
    }

    FString PerfOverlayText;
    if (FParse::Value(Stream, TEXT("TourPerfOverlay="), PerfOverlayText))
    {
        const FString Lower = LowerTrim(PerfOverlayText);
        if (Lower == TEXT("off") || Lower == TEXT("0") || Lower == TEXT("false"))
        {
            Cli.PerfOverlay = EPerfOverlayMode::Off;
            Add(TEXT("TourPerfOverlay=off"));
        }
        else if (Lower == TEXT("compact") || Lower == TEXT("1") || Lower == TEXT("on") || Lower == TEXT("default"))
        {
            Cli.PerfOverlay = EPerfOverlayMode::Compact;
            Add(TEXT("TourPerfOverlay=compact"));
        }
        else if (Lower == TEXT("detailed") || Lower == TEXT("full") || Lower == TEXT("2"))
        {
            Cli.PerfOverlay = EPerfOverlayMode::Detailed;
            Add(TEXT("TourPerfOverlay=detailed"));
        }
    }
    if (FParse::Param(Stream, TEXT("TourNoPerfOverlay")))
    {
        Cli.PerfOverlay = EPerfOverlayMode::Off;
        Add(TEXT("TourNoPerfOverlay"));
    }

    FString UpscalerText;
    if (FParse::Value(Stream, TEXT("TourUpscaler="), UpscalerText))
    {
        if (IsTsrDynamicAlias(UpscalerText))
        {
            Cli.Upscaler = EUpscaler::Native;
            Cli.DynamicResolution = true;
            Add(TEXT("TourUpscaler=tsr_dynamic"));
        }
        else
        {
            const EUpscaler Mode = ParseUpscaler(UpscalerText);
            Cli.Upscaler = Mode;
            Add(FString::Printf(TEXT("TourUpscaler=%s"), UpscalerKey(Mode)));
        }
    }
    if (ReadCliBool(TEXT("TourDynamicRes="), bToggle) || ReadCliBool(TEXT("TourDynRes="), bToggle))
    {
        Cli.DynamicResolution = bToggle;
        Add(FString::Printf(TEXT("TourDynamicRes=%d"), bToggle ? 1 : 0));
    }
    int32 DynTargetFps = 0;
    if (FParse::Value(Stream, TEXT("TourDynamicResTargetFps="), DynTargetFps))
    {
        Cli.DynamicResTargetFps = FMath::Clamp(DynTargetFps, 30, 240);
        Add(FString::Printf(TEXT("TourDynamicResTargetFps=%d"), *Cli.DynamicResTargetFps));
    }
    float DynPct = 0.f;
    if (FParse::Value(Stream, TEXT("TourDynamicResMinPct="), DynPct) && FMath::IsFinite(DynPct))
    {
        Cli.DynamicResMinPct = FMath::Clamp(DynPct, 50.f, 95.f);
        Add(FString::Printf(TEXT("TourDynamicResMinPct=%.0f"), *Cli.DynamicResMinPct));
    }
    if (FParse::Value(Stream, TEXT("TourDynamicResMaxPct="), DynPct) && FMath::IsFinite(DynPct))
    {
        Cli.DynamicResMaxPct = FMath::Clamp(DynPct, 50.f, 100.f);
        Add(FString::Printf(TEXT("TourDynamicResMaxPct=%.0f"), *Cli.DynamicResMaxPct));
    }
    if (ReadCliBool(TEXT("TourRR="), bToggle))
    {
        Cli.RayReconstruction = bToggle;
        Add(FString::Printf(TEXT("TourRR=%d"), bToggle ? 1 : 0));
    }
    if (ReadCliBool(TEXT("TourReflex="), bToggle))
    {
        Cli.Reflex = bToggle;
        Add(FString::Printf(TEXT("TourReflex=%d"), bToggle ? 1 : 0));
    }
    if (ReadCliBool(TEXT("TourStormLightning="), bToggle))
    {
        Cli.StormLightning = bToggle;
        Add(FString::Printf(TEXT("TourStormLightning=%d"), bToggle ? 1 : 0));
    }
    FString FgText;
    if (FParse::Value(Stream, TEXT("TourFG="), FgText))
    {
        int32 ParsedFg = 0;
        const int32 Fg = TryParseFrameGen(FgText, ParsedFg) ? ParsedFg : 0;
        Cli.FrameGeneration = Fg;
        Add(FString::Printf(TEXT("TourFG=%d"), Fg));
    }

    FString TrackText;
    if ((!FParse::Value(Stream, TEXT("TourTrack="), TrackText) || TrackText.IsEmpty()))
        FParse::Value(Stream, TEXT("Track="), TrackText);
    if (!TrackText.IsEmpty())
    {
        if (const TourTrackRegistry::FTourTrackDescriptor* Found = TourTrackRegistry::Find(TrackText))
        {
            Cli.Track = Found->TrackId.ToString();
            Add(FString::Printf(TEXT("Track=%s"), *Cli.Track.GetValue()));
        }
    }

    int32 ParsedLapCount = -1;
    if (FParse::Value(Stream, TEXT("TourLaps="), ParsedLapCount) && ParsedLapCount >= 0)
    {
        Cli.LapCount = FMath::Clamp(ParsedLapCount, 0, 99);
        Add(FString::Printf(TEXT("TourLaps=%d"), Cli.LapCount.GetValue()));
    }

    FString LangText;
    if ((!FParse::Value(Stream, TEXT("TourLang="), LangText) || LangText.IsEmpty()))
        FParse::Value(Stream, TEXT("TourLanguage="), LangText);
    if (!LangText.IsEmpty())
    {
        ETourLanguage ParsedLang = ETourLanguage::English;
        if (TourLoc::TryParseLanguage(LangText, ParsedLang))
        {
            Cli.Language = ParsedLang;
            Add(FString::Printf(TEXT("TourLang=%s"), TourLoc::LanguageKey(ParsedLang)));
        }
    }

    int32 Dummy = 0;
    // Play.cmd/DriveAI.cmd always pass -fullscreen as the launcher default, so
    // only -windowed/-ResX/-ResY count as explicit display overrides. Saved
    // Window Mode/Resolution still apply via r.SetRes under the launchers.
    if (FParse::Param(Stream, TEXT("windowed")) ||
        FParse::Value(Stream, TEXT("ResX="), Dummy) || FParse::Value(Stream, TEXT("ResY="), Dummy))
    {
        Cli.bDisplayCliOverride = true;
        Add(TEXT("DisplayWindowFlags"));
    }

    FString Exec;
    if (FParse::Value(Stream, TEXT("ExecCmds="), Exec, false) && !Exec.IsEmpty())
    {
        const FString Lower = Exec.ToLower();
        if (Lower.Contains(TEXT("scalability")) || Lower.Contains(TEXT("sg.")))
        {
            Cli.bQualityCliOverride = true;
            Add(TEXT("ExecCmds:Scalability"));
        }
        if (Lower.Contains(TEXT("t.maxfps")))
        {
            Cli.bFpsCliOverride = true;
            Add(TEXT("ExecCmds:MaxFPS"));
        }
        if (Lower.Contains(TEXT("r.vsync")))
        {
            Cli.bVsyncCliOverride = true;
            Add(TEXT("ExecCmds:VSync"));
        }
        if (Lower.Contains(TEXT("tour.audio.")))
        {
            Cli.bAudioCliOverride = true;
            Add(TEXT("ExecCmds:Audio"));
        }
    }

    FString SettingsFile;
    const bool bHasSettingsFile = FParse::Value(Stream, TEXT("TourSettingsFile="), SettingsFile, false) && !SettingsFile.IsEmpty();
    Cli.bUseUserSettings = FParse::Param(Stream, TEXT("TourUseUserSettings"));
    Cli.bResetSettings = FParse::Param(Stream, TEXT("TourResetSettings"));
    const bool bForceIgnore = FParse::Param(Stream, TEXT("TourIgnoreUserSettings"));

    bool bAutomated = false;
    for (const TCHAR* Flag : {TEXT("TourSmoke"), TEXT("TourProbe"), TEXT("TourLapTest"), TEXT("TourStraight"),
        TEXT("TourStraightTest"), TEXT("TourPhoto"), TEXT("TourGroundCheck"), TEXT("TourManualReplay"), TEXT("TourC4"),
        TEXT("TourSequence"), TEXT("TourMeasure"), TEXT("TourDisplayInfo"), TEXT("TourAudioPreview"), TEXT("TourLookShots"),
        TEXT("TourReference"), TEXT("TourSilverstone"), TEXT("TourDetails"), TEXT("TourSide"), TEXT("TourSettingsShot"),
        TEXT("benchmark"), TEXT("UseFixedTimeStep")})
    {
        if (FParse::Param(Stream, Flag)) { bAutomated = true; break; }
    }
    if (!bAutomated && FParse::Value(Stream, TEXT("TourAILaps="), Dummy)) bAutomated = true;
    FString Unused;
    if (!bAutomated && FParse::Value(Stream, TEXT("TourC4Replay="), Unused, false)) bAutomated = true;
    if (!bAutomated && FParse::Value(Stream, TEXT("ExecCmds="), Exec, false) &&
        (Exec.Contains(TEXT("Automation"), ESearchCase::IgnoreCase) || Exec.Contains(TEXT("RunTests"), ESearchCase::IgnoreCase)))
        bAutomated = true;
    Cli.bIgnoreUserSettings = bForceIgnore || (bAutomated && !Cli.bUseUserSettings && !bHasSettingsFile);
    return Cli;
}

FTourSettings Resolve(const FTourSettings& Defaults, const FTourSettings& Saved, const FCliOverrides& Cli)
{
    FTourSettings Out = Defaults;
    if (!Cli.bIgnoreUserSettings)
    {
        Out = Saved;
        if (Cli.bDisplayCliOverride)
        {
            Out.WindowMode = Defaults.WindowMode;
            Out.Resolution = Defaults.Resolution;
        }
        if (Cli.bQualityCliOverride)
        {
            Out.Quality = Defaults.Quality;
            Out.bReflections = Defaults.bReflections;
            Out.bClouds = Defaults.bClouds;
        }
        if (Cli.bFpsCliOverride) Out.FpsCap = Defaults.FpsCap;
        if (Cli.bVsyncCliOverride) Out.bVSync = Defaults.bVSync;
        if (Cli.bAudioCliOverride)
        {
            Out.MasterVolume = Defaults.MasterVolume;
            Out.EngineVolume = Defaults.EngineVolume;
            Out.RivalVolume = Defaults.RivalVolume;
            Out.TireVolume = Defaults.TireVolume;
            Out.WindVolume = Defaults.WindVolume;
            Out.MenuMusicVolume = Defaults.MenuMusicVolume;
            Out.AudioOutputMode = Defaults.AudioOutputMode;
            Out.AudioDynamicRange = Defaults.AudioDynamicRange;
        }
    }
    if (Cli.PhysicsMode.IsSet()) Out.PhysicsMode = Cli.PhysicsMode.GetValue();
    if (Cli.BrakeMode.IsSet()) Out.BrakeMode = Cli.BrakeMode.GetValue();
    if (Cli.BrakeAssist.IsSet()) Out.bBrakeAssist = Cli.BrakeAssist.GetValue();
    if (Cli.GripScale.IsSet()) Out.GripScale = Cli.GripScale.GetValue();
    if (Cli.BrakeGamma.IsSet()) Out.BrakeGamma = Cli.BrakeGamma.GetValue();
    if (Cli.HudProfile.IsSet()) Out.SetHudProfile(Cli.HudProfile.GetValue());
    if (Cli.HudSafeZoneMarginPct.IsSet()) Out.HudSafeZoneMarginPct = Cli.HudSafeZoneMarginPct.GetValue();
    if (Cli.DamageMode.IsSet()) Out.DamageMode = Cli.DamageMode.GetValue();
    if (Out.PhysicsMode != EPhysicsMode::Compat)
    {
        if (Cli.AssistPreset.IsSet())
        {
            const TourAssists::EPreset Preset = TourAssists::ParsePreset(Cli.AssistPreset.GetValue());
            const TourAssists::FConfig Cfg = TourAssists::FConfig::ForPreset(Preset);
            Out.TcLevel = Cfg.TcLevel;
            Out.EscLevel = Cfg.EscLevel;
            Out.VectorLevel = Cfg.VectorLevel;
            Out.bLaunchControl = Cfg.LaunchLevel > 0.5;
        }
        if (Cli.Abs.IsSet())
        {
            Out.bAbs = Cli.Abs.GetValue();
            if (!Out.bAbs) Out.AbsMode = TEXT("off");
            else if (Out.AbsMode == TEXT("off")) Out.AbsMode = TEXT("default");
        }
        if (Cli.AbsMode.IsSet())
        {
            const TourBrakeController::EAbsMode Parsed = TourBrakeController::ParseAbsMode(Cli.AbsMode.GetValue());
            Out.AbsMode = TourBrakeController::AbsModeName(Parsed);
            Out.bAbs = (Parsed != TourBrakeController::EAbsMode::Off);
        }
        if (Cli.Ebd.IsSet())
        {
            Out.bEbd = Cli.Ebd.GetValue();
            Out.bEbdOverridden = true;
        }
        if (Cli.TcLevel.IsSet())
        {
            Out.TcLevel = Cli.TcLevel.GetValue();
            if (!Cli.Tc2Level.IsSet())
            {
                Out.Tc2Level = Tc2LevelForVehicle(QuantizeTcLevel(Out.TcLevel), ETourVehicleId::HuracanGt3);
                Out.bTc2Overridden = false;
            }
        }
        if (Cli.Tc2Level.IsSet())
        {
            Out.Tc2Level = Cli.Tc2Level.GetValue();
            Out.bTc2Overridden = true;
        }
        if (Cli.EscLevel.IsSet())
        {
            Out.EscLevel = Cli.EscLevel.GetValue();
            Out.bEscOverridden = true;
        }
        if (Cli.CountersteerAssist.IsSet()) Out.CountersteerAssist = Cli.CountersteerAssist.GetValue();
        if (Cli.VectorLevel.IsSet()) Out.VectorLevel = Cli.VectorLevel.GetValue();
        if (Cli.LaunchControl.IsSet()) Out.bLaunchControl = Cli.LaunchControl.GetValue();
        if (Cli.ManualShiftMode.IsSet()) Out.bManualShiftMode = Cli.ManualShiftMode.GetValue();
    }
    if (Cli.AiDifficulty.IsSet()) Out.AiDifficulty = Cli.AiDifficulty.GetValue();
    if (Cli.AiSpeedCap.IsSet()) Out.AiSpeedCapKph = Cli.AiSpeedCap.GetValue();
    if (Cli.CornerAdvice.IsSet()) Out.bCornerAdvice = Cli.CornerAdvice.GetValue();
    if (Cli.ManualCooldownLap.IsSet()) Out.bManualCooldownLap = Cli.ManualCooldownLap.GetValue();
    if (Cli.CameraView.IsSet()) Out.CameraView = Cli.CameraView.GetValue();
    if (Cli.PerfOverlay.IsSet()) Out.PerfOverlay = Cli.PerfOverlay.GetValue();
    if (Cli.Upscaler.IsSet()) Out.Upscaler = Cli.Upscaler.GetValue();
    if (Cli.RayReconstruction.IsSet()) Out.bRayReconstruction = Cli.RayReconstruction.GetValue();
    if (Cli.Reflex.IsSet())
    {
        Out.bReflex = Cli.Reflex.GetValue();
        if (!Out.bReflex && !Cli.FrameGeneration.IsSet()) Out.FrameGeneration = 0;
    }
    if (Cli.FrameGeneration.IsSet()) Out.FrameGeneration = Cli.FrameGeneration.GetValue();
    if (Cli.DynamicResolution.IsSet()) Out.bDynamicResolution = Cli.DynamicResolution.GetValue();
    if (Cli.DynamicResTargetFps.IsSet()) Out.DynamicResTargetFps = Cli.DynamicResTargetFps.GetValue();
    if (Cli.DynamicResMinPct.IsSet()) Out.DynamicResMinScreenPercentage = Cli.DynamicResMinPct.GetValue();
    if (Cli.DynamicResMaxPct.IsSet()) Out.DynamicResMaxScreenPercentage = Cli.DynamicResMaxPct.GetValue();
    if (Cli.Track.IsSet()) Out.SelectedTrack = Cli.Track.GetValue();
    if (Cli.LapCount.IsSet()) Out.SessionLapCount = Cli.LapCount.GetValue();
    if (Cli.Language.IsSet()) Out.Language = Cli.Language.GetValue();
    if (Cli.StormLightning.IsSet()) Out.bStormLightning = Cli.StormLightning.GetValue();
    Validate(Out);
    return Out;
}

namespace
{
void ApplyGt3TireCompoundInternal(ETourTireCompound Compound, TourUltra::FVehicleState& State, bool bResetDynamicState)
{
    if (!State.Profile.bGT3()) return;
    if (Compound == ETourTireCompound::Wet)
    {
        TourBrakeGrip::FCompoundSpec Whb = TourBrakeGrip::FCompoundSpec::PirelliWhbGT3();
        Whb.LoadRefN = State.Compound.LoadRefN;
        State.Compound = Whb;
        TourBrakeGrip::ApplyCompound(State.Compound, State.Params);
        State.Params.RelaxLatM = State.Compound.RelaxLatM;
        State.Params.RelaxLongM = State.Compound.RelaxLongM;
        State.Params.OptimalTempC = TourTireMF62::Constants::WhbPeakTempC;
        State.Params.WindowLowC = TourTireMF62::Constants::WhbOptimalLowC;
        State.Params.WindowHighC = TourTireMF62::Constants::WhbOptimalHighC;
        State.Params.ColdTempC = TourTireMF62::Constants::WhbColdTempC;
        State.Params.HotTempC = TourTireMF62::Constants::WhbHotTempC;
        State.Params.ColdGrip = TourTireMF62::Constants::WhbColdGrip;
        State.Params.HotGrip = TourTireMF62::Constants::WhbHotGrip;
        State.Params.ColdPressureKPa = TourTireMF62::Constants::WhbColdPressureKPa;
        State.Params.PressureOptimalKPa = TourTireMF62::Constants::WhbNominalPressureKPa;
        State.TireMF62Front = TourTireMF62::FMF62Params::ForGt3AxleWet(State.Profile.VehicleId, true);
        State.TireMF62Rear  = TourTireMF62::FMF62Params::ForGt3AxleWet(State.Profile.VehicleId, false);
        State.FrontLoadRefN = State.TireMF62Front.NominalLoadN;
        State.RearLoadRefN  = State.TireMF62Rear.NominalLoadN;
        State.Thermal3ZoneParams = TourTireMF62::FThermal3ZoneParams::PirelliWhbGT3();
        if (bResetDynamicState)
        {
            for (int32 I = 0; I < 4; ++I)
            {
                TourTire::InitState(State.Tire[I], State.Params, TourTireMF62::Constants::WhbWarmGridTempC);
                State.Thermal3Zone[I].Init(TourTireMF62::Constants::WhbWarmGridTempC,
                    TourTireMF62::Constants::WhbWarmGridGasRimTempC, State.Thermal3ZoneParams);
                State.Tire[I].TreadC = State.Thermal3Zone[I].MeanTreadC();
                State.Tire[I].CarcassC = State.Thermal3Zone[I].CarcassC;
                State.Tire[I].GasRimC = State.Thermal3Zone[I].GasRimC;
                State.Tire[I].PressureKPa = State.Thermal3Zone[I].PressureKPa;
                State.Tire[I].LastThermalScale = State.Thermal3Zone[I].EffectiveGripScale;
                State.LastSyncedTreadC[I] = State.Tire[I].TreadC;
            }
        }
    }
    else
    {
        TourBrakeGrip::FCompoundSpec Dhe = TourBrakeGrip::FCompoundSpec::PirelliDheGT3();
        Dhe.LoadRefN = State.Compound.LoadRefN;
        State.Compound = Dhe;
        TourBrakeGrip::ApplyCompound(State.Compound, State.Params);
        State.Params.RelaxLatM = State.Compound.RelaxLatM;
        State.Params.RelaxLongM = State.Compound.RelaxLongM;
        State.Params.OptimalTempC = TourTireMF62::Constants::Gt3PeakTempC;
        State.Params.WindowLowC = TourTireMF62::Constants::Gt3OptimalLowC;
        State.Params.WindowHighC = TourTireMF62::Constants::Gt3OptimalHighC;
        State.Params.ColdTempC = TourTireMF62::Constants::ColdTempC;
        State.Params.HotTempC = TourTireMF62::Constants::HotTempC;
        State.Params.ColdGrip = TourTireMF62::Constants::ColdGrip;
        State.Params.HotGrip = TourTireMF62::Constants::HotGrip;
        State.Params.ColdPressureKPa = TourTireMF62::Constants::Gt3ColdPressureKPa;
        State.Params.PressureOptimalKPa = TourTireMF62::Constants::Gt3NominalPressureKPa;
        State.TireMF62Front = TourTireMF62::FMF62Params::ForGt3Axle(State.Profile.VehicleId, true);
        State.TireMF62Rear  = TourTireMF62::FMF62Params::ForGt3Axle(State.Profile.VehicleId, false);
        State.FrontLoadRefN = State.TireMF62Front.NominalLoadN;
        State.RearLoadRefN  = State.TireMF62Rear.NominalLoadN;
        State.Thermal3ZoneParams = TourTireMF62::FThermal3ZoneParams{};
        if (bResetDynamicState)
        {
            constexpr double Gt3WarmGridTempC = 78.0;
            constexpr double Gt3WarmGridGasRimTempC = 72.0;
            for (int32 I = 0; I < 4; ++I)
            {
                TourTire::InitState(State.Tire[I], State.Params, Gt3WarmGridTempC);
                State.Thermal3Zone[I].Init(Gt3WarmGridTempC, Gt3WarmGridGasRimTempC, State.Thermal3ZoneParams);
                State.Tire[I].TreadC = State.Thermal3Zone[I].MeanTreadC();
                State.Tire[I].CarcassC = State.Thermal3Zone[I].CarcassC;
                State.Tire[I].GasRimC = State.Thermal3Zone[I].GasRimC;
                State.Tire[I].PressureKPa = State.Thermal3Zone[I].PressureKPa;
                State.Tire[I].LastThermalScale = State.Thermal3Zone[I].EffectiveGripScale;
                State.LastSyncedTreadC[I] = State.Tire[I].TreadC;
            }
        }
    }
}

void ApplyWetOverlayConfig(const FTourSettings& Settings, TourUltra::FVehicleState& State, bool bResetDynamicState)
{
    const bool bWantWet = (Settings.BrakeMode == TEXT("wet"));
    if (bWantWet)
    {
        if (State.Profile.bGT3())
        {
            // BUG-4 + Wave 1B: preserve GT3 cast-iron Brembo hardware, dual-master,
            // disabled launch envelope, and disabled EV regen under wet mode;
            // mount explicit Pirelli WHB Full-Wet MF6.2 + 3-Zone thermal params
            // (eliminating the legacy 1.436 MF6.2 scaling bug) and Bosch M5 wet ABS targets,
            // while preserving legacy WetIntermediate compound scalars for -TourBrakeMode=wet
            // callers (TourAI4ControlTests AI43-W2E); explicit ETourTireCompound::Wet mounts
            // PirelliWhbGT3 (1.26 / 1.14) directly via ApplyTireCompound.
            ApplyGt3TireCompoundInternal(ETourTireCompound::Wet, State, bResetDynamicState);
            TourBrakeGrip::FCompoundSpec WetComp = TourBrakeGrip::FCompoundSpec::WetIntermediate();
            WetComp.LoadRefN = State.Compound.LoadRefN;
            State.Compound = WetComp;
            TourBrakeGrip::ApplyCompound(State.Compound, State.Params);
            State.Params.RelaxLatM = State.Compound.RelaxLatM;
            State.Params.RelaxLongM = State.Compound.RelaxLongM;
            State.BrakeControllerConfig.bWetMode = true;
            State.BrakeControllerConfig.Abs.TargetSlip = Gt3WetAbsTargetSlip;
            State.BrakeControllerConfig.Abs.LowSlip = Gt3WetAbsLowSlip;
            State.BrakeControllerConfig.Abs.HighSlip = Gt3WetAbsHighSlip;
            State.BrakeControllerConfig.Abs.BaseTargetSlip = Gt3WetAbsTargetSlip;
            State.BrakeControllerConfig.Abs.BaseLowSlip = Gt3WetAbsLowSlip;
            State.BrakeControllerConfig.Abs.BaseHighSlip = Gt3WetAbsHighSlip;
            if (bResetDynamicState)
            {
                TourBrakeController::ResetState(State.BrakeControllerState, State.BrakeControllerConfig,
                    Gt3WetInitialBrakeTempC);
            }
        }
        else
        {
            const TourBrakeModes::FSetupProfile Profile = TourBrakeModes::FSetupProfile::ForMode(
                TourBrakeModes::EBrakeMode::Wet, Settings.GripScale);
            State.Compound = Profile.Compound;
            TourBrakeGrip::ApplyCompound(State.Compound, State.Params);
            State.Params.RelaxLatM = State.Compound.RelaxLatM;
            State.Params.RelaxLongM = State.Compound.RelaxLongM;
            State.BrakeControllerConfig = Profile.Controller;
            State.BrakeControllerConfig.Hardware = Profile.Hardware;
            State.BrakeControllerConfig.Thermal = Profile.Thermal;
            State.AeroBrakeSpec = Profile.Aero;
            State.LaunchEnvelope = Profile.Launch;
            State.RegenSpec = Profile.Regen;
            if (bResetDynamicState)
            {
                TourBrakeController::ResetState(State.BrakeControllerState, State.BrakeControllerConfig,
                    Profile.InitialTempC);
                TourBrakeAero::ResetState(State.AeroBrakeState);
                TourBrakeDrivetrain::ResetState(State.RegenState, State.RegenSpec);
            }
        }
    }
    else if (!bResetDynamicState && State.BrakeControllerConfig.bWetMode)
    {
        // Live dry restoration from wet mode without resetting dynamic temperatures/kinematics.
        if (State.Profile.bGT3())
        {
            ApplyGt3TireCompoundInternal(ETourTireCompound::Slick, State, /*bResetDynamicState=*/false);
            const TourBrakeController::FControllerConfig DryCfg =
                TourBrakeController::FControllerConfig::ForGt3Vehicle(State.Profile.VehicleId);
            State.BrakeControllerConfig.bWetMode = false;
            State.BrakeControllerConfig.Abs.TargetSlip = DryCfg.Abs.TargetSlip;
            State.BrakeControllerConfig.Abs.LowSlip = DryCfg.Abs.LowSlip;
            State.BrakeControllerConfig.Abs.HighSlip = DryCfg.Abs.HighSlip;
            State.BrakeControllerConfig.Abs.BaseTargetSlip = DryCfg.Abs.BaseTargetSlip;
            State.BrakeControllerConfig.Abs.BaseLowSlip = DryCfg.Abs.BaseLowSlip;
            State.BrakeControllerConfig.Abs.BaseHighSlip = DryCfg.Abs.BaseHighSlip;
        }
        else
        {
            State.Compound = TourBrakeGrip::FCompoundSpec::RaceSlickGT3();
            TourBrakeGrip::ApplyCompound(State.Compound, State.Params);
            State.Params.RelaxLatM = State.Compound.RelaxLatM;
            State.Params.RelaxLongM = State.Compound.RelaxLongM;
            State.BrakeControllerConfig = TourBrakeController::FControllerConfig::GT3Race();
            State.AeroBrakeSpec = TourBrakeAero::FActiveAeroSpec::GT3Race();
            State.LaunchEnvelope = TourBrakeGrip::FLaunchEnvelopeSpec::Default();
            State.RegenSpec = TourBrakeDrivetrain::FRegenSpec::Production();
        }
    }
}

void ApplyLiveAssistAndBrakeConfig(const FTourSettings& Settings, TourUltra::FVehicleState& State)
{
    const TourBrakeController::EAbsMode TargetAbsMode = Settings.bAbs
        ? TourBrakeController::ParseAbsMode(Settings.AbsMode)
        : TourBrakeController::EAbsMode::Off;
    TourBrakeController::ApplyAbsMode(State.BrakeControllerConfig.Abs, TargetAbsMode);
    State.AssistConfig.TcLevel = Settings.TcLevel;
    if (State.Profile.bGT3())
    {
        // Physics 1.2 Pillar 1: FIA GT3 defaults to mechanical dual-master balance bar
        // (dynamic EBD disabled) + Bosch M5 yaw-aware ABS, while preserving explicit
        // player/CLI manual EBD override via bEbdOverridden.
        const bool bEnableGt3Ebd = Settings.bEbdOverridden ? Settings.bEbd : false;
        State.BrakeControllerConfig.Ebd.bEnabled = bEnableGt3Ebd;
        State.BrakeControllerConfig.Ebd.bPerWheel = bEnableGt3Ebd;
        const ETcLevel TcTier = QuantizeTcLevel(Settings.TcLevel);
        const double HuracanCoupledTc2 = Tc2LevelForVehicle(TcTier, ETourVehicleId::HuracanGt3);
        const bool bExplicitTc2 = Settings.bTc2Overridden ||
            (!Nearly(Settings.Tc2Level, TourAssists::Constants::Gt3DefaultTc2Level) &&
             !Nearly(Settings.Tc2Level, HuracanCoupledTc2));
        State.AssistConfig.Tc2Level = bExplicitTc2
            ? Settings.Tc2Level
            : Tc2LevelForVehicle(TcTier, State.Profile.VehicleId);
        State.AssistConfig.EscLevel = Settings.bEscOverridden ? Settings.EscLevel : TourUltra::Gt3DefaultEscLevel;
        State.AssistConfig.VectorLevel = TourUltra::Gt3DefaultVectorLevel;
    }
    else
    {
        State.BrakeControllerConfig.Ebd.bEnabled = Settings.bEbd;
        State.AssistConfig.Tc2Level = -1.0;
        State.AssistConfig.EscLevel = Settings.EscLevel;
        State.AssistConfig.VectorLevel = Settings.VectorLevel;
    }
    State.AssistConfig.LaunchLevel = Settings.bLaunchControl ? 1.0 : 0.0;
    State.bManualShiftMode = Settings.bManualShiftMode;
}
}

FTourSettings MakeAiParticipantSettings(const FTourSettings& SessionSettings)
{
    FTourSettings Ai = SessionSettings;
    // Strictly isolate AI vehicles from player personal driving preferences while keeping
    // shared track/session rules (GripScale, BrakeMode, AiDifficulty, AiSpeedCapKph, PhysicsMode).
    Ai.bManualShiftMode = false;
    Ai.bAbs = true;
    Ai.AbsMode = TEXT("default");
    Ai.bEbd = true;
    Ai.bEbdOverridden = false;
    Ai.TcLevel = 0.25;
    Ai.Tc2Level = TourAssists::Constants::Gt3DefaultTc2Level;
    Ai.bTc2Overridden = false;
    Ai.EscLevel = 0.35;
    Ai.bEscOverridden = false;
    Ai.VectorLevel = 0.30;
    Ai.bLaunchControl = true;
    Ai.bBrakeAssist = false;
    Ai.CountersteerAssist = ECountersteerAssist::Off;
    if (Ai.DamageMode == ETourDamageMode::Realistic)
    {
        Ai.DamageMode = ETourDamageMode::Light;
    }
    return Ai;
}

void InitializePhysics(const FTourSettings& Settings, TourUltra::FVehicleState& State)
{
    if (Settings.PhysicsMode == EPhysicsMode::Compat)
    {
        State.ResetCompat();
        return;
    }
    State.Reset();
    // Reset() already configures the GT3-class track setup; only "wet" overlays
    // wet-track weather conditions on the GT3 package.
    ApplyWetOverlayConfig(Settings, State, /*bResetDynamicState=*/true);
    ApplyLiveAssistAndBrakeConfig(Settings, State);
}

void UpdateLivePhysicsSettings(const FTourSettings& Settings, TourUltra::FVehicleState& State)
{
    // P0-2: Mid-session settings edits NEVER call State.Reset() or wipe live
    // Gear, EngineRpm, TurboBoostNorm, WheelOmega, UnsprungZ/Vz, Thermal3Zone,
    // BrakeControllerState.Thermal, or BrakeSurfaceState.
    if (Settings.PhysicsMode == EPhysicsMode::Compat && !State.Profile.bGT3())
    {
        State.Combined = TourTire::ECombinedMode::LateralPriority;
        State.bLongitudinalTransient = false;
        State.bBrakeV2 = false;
        State.bAeroGT = false;
        State.bAssists = false;
        State.bSurfaceActive = false;
        State.bSteeringActive = false;
        State.bPhysicsCompat = true;
        State.bContactFootprint = false;
        State.bWheelDynamics = false;
        State.bUnsprungDynamics = false;
        State.bRoadRoughnessActive = false;
        State.bUseTireMF62 = false;
        State.CombinedLateralYield = 0.;
        State.ActiveLateralGripScale = 1.;
        State.BrakeSpec = TourBrakes::FBrakeSpec::ProductionCompat();
        State.Compound = TourBrakeGrip::FCompoundSpec::RoadPS4S();
        TourBrakeGrip::ApplyCompound(State.Compound, State.Params);
        State.Params.RelaxLatM = .26;
        State.Params.RelaxLongM = .03;
        State.LaunchEnvelope = TourBrakeGrip::FLaunchEnvelopeSpec::Default();
        State.LaunchEnvelope.bEnabled = false;
        State.bBrakePackage = false;
        State.AeroBrakeSpec = TourBrakeAero::FActiveAeroSpec::Baseline();
        State.BrakeControllerConfig = TourBrakeController::FControllerConfig::Compat();
        State.AssistConfig = TourAssists::FConfig();
        State.bBrakeSurfaceActive = false;
        State.bManualShiftMode = Settings.bManualShiftMode;
        return;
    }

    if (State.bPhysicsCompat)
    {
        // Live transition from Compat back to Overhaul: rebuild config structs from a
        // fresh reference state without touching live dynamic state fields.
        TourUltra::FVehicleState RefState;
        RefState.ApplyProfile(State.Profile);
        State.Params = RefState.Params;
        State.Combined = RefState.Combined;
        State.bTransient = RefState.bTransient;
        State.bThermal = RefState.bThermal;
        State.bLongitudinalTransient = RefState.bLongitudinalTransient;
        State.bBrakeV2 = RefState.bBrakeV2;
        State.bAeroGT = RefState.bAeroGT;
        State.bAssists = RefState.bAssists;
        State.bSurfaceActive = RefState.bSurfaceActive;
        State.bSteeringActive = RefState.bSteeringActive;
        State.bPhysicsCompat = false;
        State.bContactFootprint = RefState.bContactFootprint;
        State.bWheelDynamics = RefState.bWheelDynamics;
        State.bUnsprungDynamics = RefState.bUnsprungDynamics;
        State.bUseTireMF62 = RefState.bUseTireMF62;
        State.CombinedLateralYield = RefState.CombinedLateralYield;
        State.ActiveLateralGripScale = RefState.ActiveLateralGripScale;
        State.FrontLoadRefN = RefState.FrontLoadRefN;
        State.RearLoadRefN = RefState.RearLoadRefN;
        State.BrakeSpec = RefState.BrakeSpec;
        State.Compound = RefState.Compound;
        State.LaunchEnvelope = RefState.LaunchEnvelope;
        State.bBrakePackage = RefState.bBrakePackage;
        State.AeroBrakeSpec = RefState.AeroBrakeSpec;
        State.BrakeControllerConfig = RefState.BrakeControllerConfig;
        State.RegenSpec = RefState.RegenSpec;
        State.bBrakeSurfaceActive = RefState.bBrakeSurfaceActive;
        State.AssistConfig = RefState.AssistConfig;
    }

    State.bThermal = true;
    State.bSurfaceActive = true;
    ApplyWetOverlayConfig(Settings, State, /*bResetDynamicState=*/false);
    ApplyLiveAssistAndBrakeConfig(Settings, State);
}

void ApplyPhysics(const FTourSettings& Settings, TourUltra::FVehicleState& State)
{
    InitializePhysics(Settings, State);
}

void ApplyTireCompound(ETourTireCompound Compound, TourUltra::FVehicleState& State, bool bResetDynamicState)
{
    if (State.bPhysicsCompat) return;
    if (State.Profile.bGT3())
    {
        ApplyGt3TireCompoundInternal(Compound, State, bResetDynamicState);
    }
    // SU7 Ultra runs its RoadSport (PS4S / Trofeo RS) grooved tire across dry & wet sessions.
}

void ApplyCliAssistOverrides(const FCliOverrides& Cli, const FTourSettings& Settings,
    TourUltra::FVehicleState& State)
{
    if (State.bPhysicsCompat) return;
    if (Cli.AssistPreset.IsSet())
    {
        const TourAssists::EPreset Preset = TourAssists::ParsePreset(Cli.AssistPreset.GetValue());
        // P1-6: Snapshot vehicle-specific geometry and hardware fields before
        // applying the preset so GT3 wheelbase/track/TC ignition-cut period/wheel
        // slip sensor are never clobbered by SU7 defaults.
        const bool bWasIce = State.AssistConfig.bIceIgnitionCut;
        const double SavedWheelbaseM = State.AssistConfig.WheelbaseM;
        const double SavedTrackM = State.AssistConfig.TrackM;
        const double SavedTcIgnitionCutPeriodS = State.AssistConfig.TcIgnitionCutPeriodS;
        const bool bSavedUseWheelSlipSensor = State.AssistConfig.bUseWheelSlipSensor;
        const double SavedTcMaxCut = State.AssistConfig.TcMaxCut;
        const bool bPresetChanged = (State.AssistConfig.Preset != int32(Preset));

        State.AssistConfig = TourAssists::FConfig::ForPreset(Preset);
        State.AssistConfig.WheelbaseM = SavedWheelbaseM;
        State.AssistConfig.TrackM = SavedTrackM;
        State.AssistConfig.bUseWheelSlipSensor = bSavedUseWheelSlipSensor;
        if (bWasIce)
        {
            State.AssistConfig.bIceIgnitionCut = true;
            State.AssistConfig.TcMaxCut = SavedTcMaxCut;
            State.AssistConfig.TcSlewUpPerS = TourAssists::Constants::IceTcSlewUpPerS;
            State.AssistConfig.TcSlewDownPerS = TourAssists::Constants::IceTcSlewDownPerS;
            State.AssistConfig.TcIgnitionCutPeriodS = SavedTcIgnitionCutPeriodS;
        }
        if (bPresetChanged)
        {
            State.AssistState.Reset();
        }
        if (Preset == TourAssists::EPreset::Wet) State.BrakeControllerConfig.bWetMode = true;
        // Re-apply resolved Settings assist levels so live Settings UI edits win over startup preset.
        State.AssistConfig.TcLevel = Settings.TcLevel;
        if (State.Profile.bGT3())
        {
            const ETcLevel TcTier = QuantizeTcLevel(Settings.TcLevel);
            const double HuracanCoupledTc2 = Tc2LevelForVehicle(TcTier, ETourVehicleId::HuracanGt3);
            const bool bExplicitTc2 = Settings.bTc2Overridden ||
                (!Nearly(Settings.Tc2Level, TourAssists::Constants::Gt3DefaultTc2Level) &&
                 !Nearly(Settings.Tc2Level, HuracanCoupledTc2));
            State.AssistConfig.Tc2Level = bExplicitTc2
                ? Settings.Tc2Level
                : Tc2LevelForVehicle(TcTier, State.Profile.VehicleId);
        }
        else
        {
            State.AssistConfig.Tc2Level = -1.0;
        }
        State.AssistConfig.EscLevel = State.Profile.bGT3()
            ? (Settings.bEscOverridden ? Settings.EscLevel : TourUltra::Gt3DefaultEscLevel)
            : Settings.EscLevel;
        State.AssistConfig.VectorLevel = State.Profile.bGT3() ? TourUltra::Gt3DefaultVectorLevel : Settings.VectorLevel;
        State.AssistConfig.LaunchLevel = Settings.bLaunchControl ? 1.0 : 0.0;
    }
    if (Cli.AbsMode.IsSet() && Settings.bAbs)
    {
        TourBrakeController::ApplyAbsMode(State.BrakeControllerConfig.Abs,
            TourBrakeController::ParseAbsMode(Cli.AbsMode.GetValue()));
    }
    if (Cli.EbdPerWheel.IsSet())
        State.BrakeControllerConfig.Ebd.bPerWheel = Cli.EbdPerWheel.GetValue();
    if (Cli.LaunchMode.IsSet())
        State.AssistConfig.LaunchMode = Cli.LaunchMode.GetValue();
    if (Cli.WheelDynamics.IsSet())
        State.bWheelDynamics = Cli.WheelDynamics.GetValue();
    if (Cli.WheelSensor.IsSet())
    {
        State.AssistConfig.bUseWheelSlipSensor = Cli.WheelSensor.GetValue();
        State.BrakeControllerConfig.Abs.bUseWheelSlipSensor = Cli.WheelSensor.GetValue();
    }
    if (Cli.Wetness.IsSet())
        State.BrakeControllerConfig.bWetMode = Cli.Wetness.GetValue() > 0.5;
}

TArray<FString> BuildAudioCommands(const FTourSettings& Settings)
{
    TArray<FString> Commands;
    Commands.Add(FString::Printf(TEXT("tour.Audio.Master %.3f"), Settings.MasterVolume));
    Commands.Add(FString::Printf(TEXT("tour.Audio.Engine %.3f"), Settings.EngineVolume));
    Commands.Add(FString::Printf(TEXT("tour.Audio.Rivals %.3f"), Settings.RivalVolume));
    Commands.Add(FString::Printf(TEXT("tour.Audio.Tires %.3f"), Settings.TireVolume));
    Commands.Add(FString::Printf(TEXT("tour.Audio.Wind %.3f"), Settings.WindVolume));
    Commands.Add(FString::Printf(TEXT("tour.Audio.MenuMusic %.3f"), Settings.MenuMusicVolume));
    Commands.Add(FString::Printf(TEXT("tour.Audio.OutputMode %d"), int32(Settings.AudioOutputMode)));
    Commands.Add(FString::Printf(TEXT("tour.Audio.DynamicRange %d"), int32(Settings.AudioDynamicRange)));
    return Commands;
}

TArray<FString> BuildDisplayCommands(const FTourSettings& Settings, int32 DefaultQualityLevel,
    int32 CurrentWidth, int32 CurrentHeight, bool bApplyWindow)
{
    TArray<FString> Commands;
    if (Settings.Quality != EQualityPreset::EngineDefault)
    {
        // EngineDefault=0, Low=1..Cinematic=5 maps to Scalability 0..4.
        const int32 Scale = FMath::Clamp(static_cast<int32>(Settings.Quality) - 1, 0, 4);
        Commands.Add(FString::Printf(TEXT("Scalability %d"), Scale));
    }
    Commands.Add(FString::Printf(TEXT("r.Lumen.Reflections.Allow %d"), Settings.bReflections ? 1 : 0));
    Commands.Add(FString::Printf(TEXT("tour.Weather.StormLightning %d"), Settings.bStormLightning ? 1 : 0));
    Commands.Add(FString::Printf(TEXT("r.VSync %d"), Settings.bVSync ? 1 : 0));
    Commands.Add(FString::Printf(TEXT("t.MaxFPS %d"), Settings.FpsCap));
    if (bApplyWindow)
    {
        int32 Width = CurrentWidth, Height = CurrentHeight;
        if (Settings.Resolution != TEXT("default"))
        {
            FString Left, Right;
            if (Settings.Resolution.Split(TEXT("x"), &Left, &Right))
            {
                const int32 ParsedW = FCString::Atoi(*Left);
                const int32 ParsedH = FCString::Atoi(*Right);
                if (ParsedW > 0 && ParsedH > 0) { Width = ParsedW; Height = ParsedH; }
            }
        }
        if (Width <= 0 || Height <= 0) { Width = 1920; Height = 1080; }
        if (Settings.Resolution != TEXT("default") || Settings.WindowMode != ETourWindowMode::Default)
        {
            const TCHAR* Suffix = Settings.WindowMode == ETourWindowMode::Windowed ? TEXT("w") :
                Settings.WindowMode == ETourWindowMode::Fullscreen ? TEXT("f") : TEXT("");
            Commands.Add(FString::Printf(TEXT("r.SetRes %dx%d%s"), Width, Height, Suffix));
        }
    }
    (void)DefaultQualityLevel;
    return Commands;
}

FString SettingsSummary(const FTourSettings& S, const FString& Path, bool bLoadedFile,
    bool bIgnoredSaved, const FCliOverrides& Cli)
{
    const FString Overrides = Cli.ActiveOverrides.Num() > 0 ?
        FString::Join(Cli.ActiveOverrides, TEXT(",")) : FString(TEXT("none"));
    return FString::Printf(TEXT("file=%s loaded=%d ignored_saved=%d lang=%s physics=%s brake_mode=%s brake_assist=%d grip=%.3f damage=%s abs=%d ebd=%d tc=%.2f esc=%.2f countersteer=%s vector=%.2f launch=%d corner_advice=%d ai_diff=%s ai_cap=%d camera=%s fov=%+.0f height=%+.0f hud=%s mfd=%s radar=%d perf_overlay=%s window=%s res=%s vsync=%d fps=%d quality=%s reflections=%d clouds=%d upscaler=%s reflex=%d rr=%d fg=%d audio=%.2f/%.2f/%.2f/%.2f/%.2f/%.2f steering=%.2f/%.2f/%.2f brake_gamma=%.2f ffb=%d/%.2f/%.2f/%.2f/%d/%ddeg overrides=%s"),
        *FriendlyPath(Path), bLoadedFile ? 1 : 0, bIgnoredSaved ? 1 : 0, TourLoc::LanguageKey(S.Language), PhysicsKey(S.PhysicsMode), *S.BrakeMode,
        S.bBrakeAssist ? 1 : 0, S.GripScale, DamageModeKey(S.DamageMode), S.bAbs ? 1 : 0, S.bEbd ? 1 : 0, S.TcLevel, S.EscLevel,
        CountersteerAssistKey(S.CountersteerAssist), S.VectorLevel,
        S.bLaunchControl ? 1 : 0, S.bCornerAdvice ? 1 : 0, AiDifficultyKey(S.AiDifficulty), S.AiSpeedCapKph, CameraKey(S.CameraView),
        S.FovOffsetDeg, S.HeightOffsetCm, HudProfileKey(S.HudProfile), MfdPinnedPageKey(S.MfdPinnedPage), S.bShowProximityRadar ? 1 : 0, PerfOverlayKey(S.PerfOverlay), WindowKey(S.WindowMode), *S.Resolution,
        S.bVSync ? 1 : 0, S.FpsCap, QualityKey(S.Quality), S.bReflections ? 1 : 0, S.bClouds ? 1 : 0,
        UpscalerKey(S.Upscaler), S.bReflex ? 1 : 0, S.bRayReconstruction ? 1 : 0, S.FrameGeneration,
        S.MasterVolume, S.EngineVolume, S.RivalVolume, S.TireVolume, S.WindVolume, S.MenuMusicVolume,
        S.SteeringSensitivity, S.SteeringCurve, S.SteeringDeadzone, S.BrakeGamma,
        S.bGamepadHaptics ? 1 : 0, S.FfbGain, S.FfbDamping, S.FfbRoadDetail, S.bFfbInvert ? 1 : 0, S.WheelRotationDeg, *Overrides);
}

void FTourSettingsMenu::Open(const FTourSettings& Active)
{
    Open(Active, FSettingsContext{});
}

void FTourSettingsMenu::Open(const FTourSettings& Active, const FSettingsContext& InContext)
{
    bOpen = true;
    bDirty = false;
    Category = 0;
    Selection = 0;
    FocusZone = ESettingsFocusZone::Options;
    ActionButton = ESettingsActionButton::Back;
    BindingsTab = TourBindings::EBindingViewTab::Gamepad;
    BindingsContext = TourBindings::EBindingPadContext::Driving;
    Context = InContext;
    Draft = Active;
    EnsureValidFocusZone();
}

void FTourSettingsMenu::SetContext(const FSettingsContext& InContext)
{
    if (Context == InContext) return;
    const ESettingId PrevId = bOpen ? SelectedId() : ESettingId::Count;
    Context = InContext;
    if (!bOpen) return;
    const TArray<ESettingId> Rows = CategoryOptions(static_cast<ECategory>(Category), Context);
    if (Rows.Num() <= 0)
    {
        Selection = 0;
    }
    else
    {
        const int32 KeptIdx = (PrevId != ESettingId::Count) ? Rows.IndexOfByKey(PrevId) : INDEX_NONE;
        Selection = (KeptIdx != INDEX_NONE) ? KeptIdx : FMath::Clamp(Selection, 0, Rows.Num() - 1);
    }
    EnsureValidFocusZone();
}

void FTourSettingsMenu::Close()
{
    bOpen = false;
    bDirty = false;
    FocusZone = ESettingsFocusZone::Options;
    ActionButton = ESettingsActionButton::Back;
    BindingsTab = TourBindings::EBindingViewTab::Gamepad;
    BindingsContext = TourBindings::EBindingPadContext::Driving;
}

void FTourSettingsMenu::MoveCategory(int32 Delta)
{
    if (!bOpen) return;
    const int32 Count = static_cast<int32>(ECategory::Count);
    Category = ((Category + Delta) % Count + Count) % Count;
    Selection = 0;
    EnsureValidFocusZone();
}

void FTourSettingsMenu::MoveSelection(int32 Delta)
{
    if (!bOpen) return;
    const int32 Rows = RowCount();
    if (Rows <= 0) { Selection = 0; return; }
    Selection = FMath::Clamp(Selection + Delta, 0, Rows - 1);
}

bool FTourSettingsMenu::IsActionEnabled(ESettingsActionButton Button) const
{
    const bool bReadOnly = IsReadOnly();
    switch (Button)
    {
        case ESettingsActionButton::ResetDefaults: return !bReadOnly;
        case ESettingsActionButton::ApplyAndSave:  return !bReadOnly && bDirty;
        case ESettingsActionButton::Back:          return true;
        default:                                   return false;
    }
}

void FTourSettingsMenu::EnsureValidFocusZone()
{
    if (!bOpen) return;
    if (FocusZone == ESettingsFocusZone::Options && RowCount() <= 0 && !IsBindingsCategory())
    {
        FocusZone = ESettingsFocusZone::CategoryBar;
    }
    if (FocusZone == ESettingsFocusZone::Actions && !IsActionEnabled(ActionButton))
    {
        ActionButton = IsActionEnabled(ESettingsActionButton::ApplyAndSave)
            ? ESettingsActionButton::ApplyAndSave
            : ESettingsActionButton::Back;
    }
}

void FTourSettingsMenu::NavigateVertical(int32 Delta)
{
    if (!bOpen || Delta == 0) return;
    const int32 Step = Delta > 0 ? 1 : -1;
    const int32 Rows = RowCount();
    const bool bBindings = IsBindingsCategory();
    EnsureValidFocusZone();

    if (FocusZone == ESettingsFocusZone::CategoryBar)
    {
        if (Step > 0)
        {
            if (Rows > 0 || bBindings)
            {
                FocusZone = ESettingsFocusZone::Options;
                Selection = 0;
            }
            else
            {
                FocusZone = ESettingsFocusZone::Actions;
                ActionButton = ESettingsActionButton::Back;
            }
        }
        else
        {
            FocusZone = ESettingsFocusZone::Actions;
            ActionButton = IsActionEnabled(ESettingsActionButton::ApplyAndSave)
                ? ESettingsActionButton::ApplyAndSave
                : ESettingsActionButton::Back;
        }
        EnsureValidFocusZone();
        return;
    }

    if (FocusZone == ESettingsFocusZone::Options)
    {
        if (bBindings)
        {
            if (Step > 0)
            {
                FocusZone = ESettingsFocusZone::Actions;
                ActionButton = ESettingsActionButton::Back;
                EnsureValidFocusZone();
            }
            else
            {
                FocusZone = ESettingsFocusZone::CategoryBar;
            }
            return;
        }
        if (Step > 0)
        {
            if (Selection < Rows - 1)
            {
                ++Selection;
            }
            else
            {
                FocusZone = ESettingsFocusZone::Actions;
                ActionButton = IsActionEnabled(ESettingsActionButton::ApplyAndSave)
                    ? ESettingsActionButton::ApplyAndSave
                    : ESettingsActionButton::Back;
                EnsureValidFocusZone();
            }
        }
        else
        {
            if (Selection > 0)
            {
                --Selection;
            }
            else
            {
                FocusZone = ESettingsFocusZone::CategoryBar;
            }
        }
        return;
    }

    // FocusZone == Actions
    if (Step > 0)
    {
        FocusZone = ESettingsFocusZone::CategoryBar;
    }
    else
    {
        if (Rows > 0)
        {
            FocusZone = ESettingsFocusZone::Options;
            Selection = Rows - 1;
        }
        else if (bBindings)
        {
            FocusZone = ESettingsFocusZone::Options;
            Selection = 0;
        }
        else
        {
            FocusZone = ESettingsFocusZone::CategoryBar;
        }
    }
}

void FTourSettingsMenu::MoveActionButton(int32 Delta)
{
    if (!bOpen || Delta == 0) return;
    constexpr int32 Count = static_cast<int32>(ESettingsActionButton::Count);
    const int32 Step = Delta > 0 ? 1 : -1;
    int32 Cur = static_cast<int32>(ActionButton);
    for (int32 Attempt = 0; Attempt < Count; ++Attempt)
    {
        Cur = ((Cur + Step) % Count + Count) % Count;
        if (IsActionEnabled(static_cast<ESettingsActionButton>(Cur)))
        {
            ActionButton = static_cast<ESettingsActionButton>(Cur);
            return;
        }
    }
    ActionButton = ESettingsActionButton::Back;
}

int32 FTourSettingsMenu::RowCount() const
{
    return CategoryOptions(static_cast<ECategory>(Category), Context).Num();
}

ESettingId FTourSettingsMenu::RowId(int32 Index) const
{
    const TArray<ESettingId> Rows = CategoryOptions(static_cast<ECategory>(Category), Context);
    return Rows.IsValidIndex(Index) ? Rows[Index] : ESettingId::Count;
}

ESettingId FTourSettingsMenu::SelectedId() const
{
    return RowId(Selection);
}

bool FTourSettingsMenu::AdjustSelected(int32 Direction)
{
    if (!bOpen) return false;
    const ESettingId Id = SelectedId();
    if (Id == ESettingId::Count) return false;
    const bool bChanged = AdjustValue(Draft, Id, Direction);
    if (bChanged) bDirty = true;
    return bChanged;
}

EMenuAction FTourSettingsMenu::ActivateSelected()
{
    if (!bOpen) return EMenuAction::None;
    const ESettingId Id = SelectedId();
    if (Id == ESettingId::Count) return EMenuAction::None;
    if (ActivateValue(Draft, Id)) bDirty = true;
    return EMenuAction::None;
}

void FTourSettingsMenu::ResetDefaults()
{
    TourSettings::ResetToDefaults(Draft);
    bDirty = true;
}
}
