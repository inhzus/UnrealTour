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

FUpscaling ReadDefaultGameUpscaling()
{
    FUpscaling Defaults;
    if (!GConfig) return Defaults;
    const TCHAR* Section = TEXT("Tour.Upscaling");
    FString Mode;
    GConfig->GetString(Section, TEXT("Mode"), Mode, GGameIni);
    Defaults.Mode = ParseUpscaler(Mode);
    GConfig->GetBool(Section, TEXT("RayReconstruction"), Defaults.bRayReconstruction, GGameIni);
    GConfig->GetBool(Section, TEXT("Reflex"), Defaults.bReflex, GGameIni);
    GConfig->GetInt(Section, TEXT("FrameGeneration"), Defaults.FrameGeneration, GGameIni);
    if (Defaults.FrameGeneration < 2 || Defaults.FrameGeneration > 4) Defaults.FrameGeneration = 0;
    return Defaults;
}

FUpscaling ResolveUpscaling(const TCHAR* Args, const FUpscaling& Defaults)
{
    FUpscaling Out = Defaults;
    const TCHAR* Stream = Args ? Args : TEXT("");
    FString Value;
    if (FParse::Value(Stream, TEXT("TourUpscaler="), Value)) Out.Mode = ParseUpscaler(Value);
    FParse::Bool(Stream, TEXT("TourRR="), Out.bRayReconstruction);
    FParse::Bool(Stream, TEXT("TourReflex="), Out.bReflex);
    if (FParse::Value(Stream, TEXT("TourFG="), Value))
    {
        int32 ParsedFg = 0;
        Out.FrameGeneration = TryParseFrameGen(Value, ParsedFg) ? ParsedFg : 0;
    }
    if (Out.FrameGeneration < 2 || Out.FrameGeneration > 4) Out.FrameGeneration = 0;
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

bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, const FUpscalingCapabilities& Caps,
    bool bIsGT3, FString* OutReason)
{
    if (OutReason) OutReason->Reset();
    if (Id == ESettingId::VectorLevel && bIsGT3)
    {
        if (OutReason) *OutReason = TEXT("N/A on FIA GT3 (RWD mechanical LSD — SU7 Ultra EV only)");
        return false;
    }
    if (Id == ESettingId::TcCutLevel && !bIsGT3)
    {
        if (OutReason) *OutReason = TEXT("N/A on SU7 Ultra (single-stage 15 ms EV eTCS — FIA GT3 only)");
        return false;
    }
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
            if (OutReason) *OutReason = TEXT("Requires a DLSS upscaler mode");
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
        static const FChoiceSet AbsMode = MakeChoices(
            {TEXT("off"), TEXT("competition"), TEXT("weak"), TEXT("default"), TEXT("strong")},
            {TEXT("Off"), TEXT("1 · Competition (Race)"), TEXT("2 · Weak (Sport)"),
             TEXT("3 · Default (Balanced)"), TEXT("4 · Strong (Wet)")});
        static const FChoiceSet Countersteer = MakeChoices(
            {TEXT("off"), TEXT("weak"), TEXT("strong")},
            {TEXT("OFF"), TEXT("WEAK"), TEXT("STRONG")});
        static const FChoiceSet Camera = MakeChoices(
            {TEXT("close"), TEXT("far"), TEXT("hood")},
            {TEXT("Close Chase (Default)"), TEXT("Far Chase"), TEXT("Hood")});
        static const FChoiceSet PerfOverlay = MakeChoices(
            {TEXT("off"), TEXT("compact"), TEXT("detailed")},
            {TEXT("Off"), TEXT("Compact (Default)"), TEXT("Detailed")});
        static const FChoiceSet Window = MakeChoices(
            {TEXT("default"), TEXT("fullscreen"), TEXT("windowed")},
            {TEXT("Launch Default"), TEXT("Fullscreen"), TEXT("Windowed")});
        static const FChoiceSet Resolution = MakeChoices(
            {TEXT("default"), TEXT("1280x720"), TEXT("1600x900"), TEXT("1920x1080"), TEXT("2560x1440"), TEXT("3840x2160")},
            {TEXT("Launch Default (Native)"), TEXT("1280 x 720"), TEXT("1600 x 900"), TEXT("1920 x 1080"),
             TEXT("2560 x 1440"), TEXT("3840 x 2160")});
        static const FChoiceSet Fps = MakeChoices(
            {TEXT("30"), TEXT("60"), TEXT("120"), TEXT("144"), TEXT("240"), TEXT("0")},
            {TEXT("30"), TEXT("60"), TEXT("120 (Default)"), TEXT("144"), TEXT("240"), TEXT("Unlimited")});
        static const FChoiceSet Quality = MakeChoices(
            {TEXT("default"), TEXT("low"), TEXT("medium"), TEXT("high"), TEXT("epic"), TEXT("cinematic")},
            {TEXT("Engine Default"), TEXT("Low"), TEXT("Medium"), TEXT("High"), TEXT("Epic"), TEXT("Cinematic")});
        static const FChoiceSet Upscaler = MakeChoices(
            {TEXT("native"), TEXT("tsr_quality"), TEXT("tsr_balanced"),
             TEXT("dlss_quality"), TEXT("dlss_balanced"), TEXT("dlss_performance")},
            {TEXT("TSR Native (Default)"), TEXT("TSR Quality"), TEXT("TSR Balanced"),
             TEXT("DLSS Quality"), TEXT("DLSS Balanced"), TEXT("DLSS Performance")});
        static const FChoiceSet FrameGen = MakeChoices(
            {TEXT("0"), TEXT("2"), TEXT("3"), TEXT("4")},
            {TEXT("Off (Default)"), TEXT("2x"), TEXT("3x"), TEXT("4x")});
        static const FChoiceSet AiDifficulty = MakeChoices(
            {TEXT("low"), TEXT("medium"), TEXT("high")},
            {TEXT("Low"), TEXT("Medium (Default)"), TEXT("High")});
        static const FChoiceSet AiCap = MakeChoices(
            {TEXT("0"), TEXT("100"), TEXT("110"), TEXT("120"), TEXT("130"), TEXT("140"), TEXT("150"), TEXT("160"),
             TEXT("170"), TEXT("173")},
            {TEXT("Script Default"), TEXT("100 km/h"), TEXT("110 km/h"), TEXT("120 km/h"), TEXT("130 km/h"),
             TEXT("140 km/h"), TEXT("150 km/h"), TEXT("160 km/h"), TEXT("170 km/h"), TEXT("173 km/h")});
        static const FChoiceSet WheelRotation = MakeChoices(
            {TEXT("360"), TEXT("540"), TEXT("720"), TEXT("900")},
            {TEXT("360 DEG"), TEXT("540 DEG (GT3 Default)"), TEXT("720 DEG"), TEXT("900 DEG")});
        switch (Id)
        {
        case ESettingId::AbsMode: return AbsMode;
        case ESettingId::CountersteerAssist: return Countersteer;
        case ESettingId::CameraView: return Camera;
        case ESettingId::PerfOverlay: return PerfOverlay;
        case ESettingId::WindowMode: return Window;
        case ESettingId::Resolution: return Resolution;
        case ESettingId::FpsCap: return Fps;
        case ESettingId::Quality: return Quality;
        case ESettingId::Upscaler: return Upscaler;
        case ESettingId::FrameGeneration: return FrameGen;
        case ESettingId::AiDifficulty: return AiDifficulty;
        case ESettingId::AiSpeedCap: return AiCap;
        case ESettingId::WheelRotationDeg: return WheelRotation;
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
    const TCHAR* CountersteerAssistKey(ECountersteerAssist Mode) { return TourSteering::CountersteerAssistName(Mode); }
    const TCHAR* AiDifficultyKey(EAIDifficulty Difficulty)
    {
        return Difficulty == EAIDifficulty::Low ? TEXT("low")
            : Difficulty == EAIDifficulty::High ? TEXT("high") : TEXT("medium");
    }
    const TCHAR* CameraKey(ECameraView View)
    {
        return View == ECameraView::Far ? TEXT("far") : View == ECameraView::Hood ? TEXT("hood") : TEXT("close");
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
        case ESettingId::BrakeAssist: S.bBrakeAssist = bValue; return true;
        case ESettingId::Abs:
            S.bAbs = bValue;
            if (!bValue) S.AbsMode = TEXT("off");
            else if (LowerTrim(S.AbsMode) == TEXT("off")) S.AbsMode = TEXT("default");
            return true;
        case ESettingId::Ebd: S.bEbd = bValue; return true;
        case ESettingId::LaunchControl: S.bLaunchControl = bValue; return true;
        case ESettingId::ManualShiftMode: S.bManualShiftMode = bValue; return true;
        case ESettingId::CornerAdvice: S.bCornerAdvice = bValue; return true;
        case ESettingId::Hud: S.bHud = bValue; return true;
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
        case ESettingId::BrakeAssist: bOut = S.bBrakeAssist; return true;
        case ESettingId::Abs: bOut = S.bAbs; return true;
        case ESettingId::Ebd: bOut = S.bEbd; return true;
        case ESettingId::LaunchControl: bOut = S.bLaunchControl; return true;
        case ESettingId::ManualShiftMode: bOut = S.bManualShiftMode; return true;
        case ESettingId::CornerAdvice: bOut = S.bCornerAdvice; return true;
        case ESettingId::Hud: bOut = S.bHud; return true;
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
        case ESettingId::GripScale: Out = S.GripScale; return true;
        case ESettingId::TcLevel: Out = S.TcLevel; return true;
        case ESettingId::TcCutLevel: Out = S.Tc2Level; return true;
        case ESettingId::EscLevel: Out = S.EscLevel; return true;
        case ESettingId::VectorLevel: Out = S.VectorLevel; return true;
        case ESettingId::FovOffset: Out = S.FovOffsetDeg; return true;
        case ESettingId::HeightOffset: Out = S.HeightOffsetCm; return true;
        case ESettingId::AudioMaster: Out = S.MasterVolume; return true;
        case ESettingId::AudioEngine: Out = S.EngineVolume; return true;
        case ESettingId::AudioRivals: Out = S.RivalVolume; return true;
        case ESettingId::AudioTires: Out = S.TireVolume; return true;
        case ESettingId::AudioWind: Out = S.WindVolume; return true;
        case ESettingId::SteeringSensitivity: Out = S.SteeringSensitivity; return true;
        case ESettingId::SteeringCurve: Out = S.SteeringCurve; return true;
        case ESettingId::SteeringDeadzone: Out = S.SteeringDeadzone; return true;
        case ESettingId::FfbGain: Out = S.FfbGain; return true;
        case ESettingId::FfbDamping: Out = S.FfbDamping; return true;
        default: return false;
        }
    }

    bool SetDoubleField(FTourSettings& S, ESettingId Id, double Value)
    {
        switch (Id)
        {
        case ESettingId::GripScale: S.GripScale = Value; return true;
        case ESettingId::TcLevel: S.TcLevel = Value; return true;
        case ESettingId::TcCutLevel: S.Tc2Level = Value; return true;
        case ESettingId::EscLevel:
            S.EscLevel = Value;
            S.bEscOverridden = true;
            return true;
        case ESettingId::VectorLevel: S.VectorLevel = Value; return true;
        case ESettingId::FovOffset: S.FovOffsetDeg = Value; return true;
        case ESettingId::HeightOffset: S.HeightOffsetCm = Value; return true;
        case ESettingId::AudioMaster: S.MasterVolume = Value; return true;
        case ESettingId::AudioEngine: S.EngineVolume = Value; return true;
        case ESettingId::AudioRivals: S.RivalVolume = Value; return true;
        case ESettingId::AudioTires: S.TireVolume = Value; return true;
        case ESettingId::AudioWind: S.WindVolume = Value; return true;
        case ESettingId::SteeringSensitivity: S.SteeringSensitivity = Value; return true;
        case ESettingId::SteeringCurve: S.SteeringCurve = Value; return true;
        case ESettingId::SteeringDeadzone: S.SteeringDeadzone = Value; return true;
        case ESettingId::FfbGain: S.FfbGain = Value; return true;
        case ESettingId::FfbDamping: S.FfbDamping = Value; return true;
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
        case ESettingId::AbsMode: return S.AbsMode;
        case ESettingId::CountersteerAssist: return CountersteerAssistKey(S.CountersteerAssist);
        case ESettingId::AiDifficulty: return AiDifficultyKey(S.AiDifficulty);
        case ESettingId::AiSpeedCap: return FString::FromInt(S.AiSpeedCapKph);
        case ESettingId::CameraView: return CameraKey(S.CameraView);
        case ESettingId::PerfOverlay: return PerfOverlayKey(S.PerfOverlay);
        case ESettingId::WindowMode: return WindowKey(S.WindowMode);
        case ESettingId::Resolution: return S.Resolution;
        case ESettingId::FpsCap: return FString::FromInt(S.FpsCap);
        case ESettingId::Quality: return QualityKey(S.Quality);
        case ESettingId::Upscaler: return UpscalerKey(S.Upscaler);
        case ESettingId::FrameGeneration: return FString::FromInt(S.FrameGeneration);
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
        case ESettingId::AbsMode:
        {
            if (Lower == TEXT("off") || Lower == TEXT("0"))
            {
                S.AbsMode = TEXT("off");
                S.bAbs = false;
                return true;
            }
            if (Lower == TEXT("competition") || Lower == TEXT("comp") || Lower == TEXT("race") || Lower == TEXT("1"))
            {
                S.AbsMode = TEXT("competition");
                S.bAbs = true;
                return true;
            }
            if (Lower == TEXT("weak") || Lower == TEXT("low") || Lower == TEXT("sport") || Lower == TEXT("2"))
            {
                S.AbsMode = TEXT("weak");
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
        case ESettingId::CountersteerAssist:
            if (Lower == TEXT("off") || Lower == TEXT("0")) { S.CountersteerAssist = ECountersteerAssist::Off; return true; }
            if (Lower == TEXT("weak") || Lower == TEXT("low") || Lower == TEXT("1")) { S.CountersteerAssist = ECountersteerAssist::Weak; return true; }
            if (Lower == TEXT("strong") || Lower == TEXT("high") || Lower == TEXT("2")) { S.CountersteerAssist = ECountersteerAssist::Strong; return true; }
            return false;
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
            if (Lower == TEXT("close")) { S.CameraView = ECameraView::Close; return true; }
            if (Lower == TEXT("far")) { S.CameraView = ECameraView::Far; return true; }
            if (Lower == TEXT("hood")) { S.CameraView = ECameraView::Hood; return true; }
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
            if (Lower == TEXT("cinematic")) { S.Quality = EQualityPreset::Cinematic; return true; }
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
            TEXT("Physics"), TEXT("Brakes"), TEXT("Assists"), TEXT("Driving"), TEXT("AI"),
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
        case ESettingId::AiSpeedCap: return FString::FromInt(S.AiSpeedCapKph);
        default: return GetStringValue(S, Id);
        }
    }
}

const TArray<FOptionDef>& Options()
{
    static const TArray<FOptionDef> Table = {
        {ESettingId::BrakeAssist, ECategory::PhysicsBrakes, EOptionKind::Toggle, TEXT("Corner Brake Assist"), TEXT("Brakes"), TEXT("Assist"),
            TEXT("Optional proportional corner-entry brake aid modulating brake pressure to match corner target speed; off by default (-TourBrakeAssist overrides).")},
        {ESettingId::GripScale, ECategory::PhysicsBrakes, EOptionKind::Slider, TEXT("Grip Level"), TEXT("Physics"), TEXT("GripScale"),
            TEXT("Tire capacity scale used by physics, planner and brake cue (60-100%). -TourGripScale overrides."),
            0.60, 1.00, 0.05, true, TEXT("")},
        {ESettingId::Abs, ECategory::PhysicsBrakes, EOptionKind::Toggle, TEXT("ABS (Slip-Target)"), TEXT("Brakes"), TEXT("ABS"),
            TEXT("Per-wheel slip-target anti-lock cycling in the active brake controller.")},
        {ESettingId::AbsMode, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("ABS Map"), TEXT("Brakes"), TEXT("AbsMode"),
            TEXT("Monotonic motorsport ABS map scaled to each vehicle: Off, 1 Competition (Race), 2 Weak (Sport), 3 Default, 4 Strong (Wet).")},
        {ESettingId::Ebd, ECategory::PhysicsBrakes, EOptionKind::Toggle, TEXT("EBD (Brake Balance)"), TEXT("Brakes"), TEXT("EBD"),
            TEXT("Dynamic front/rear brake torque split from tire load and capacity.")},
        {ESettingId::TcLevel, ECategory::PhysicsBrakes, EOptionKind::Slider, TEXT("Traction Control"), TEXT("Assists"), TEXT("TC"),
            TEXT("GT3 TC1 slip/yaw trigger threshold or SU7 Ultra 15 ms EV eTCS strength (0% off, 25% default)."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::TcCutLevel, ECategory::PhysicsBrakes, EOptionKind::Slider, TEXT("TC2 Ignition Cut (GT3)"), TEXT("Assists"), TEXT("TC2"),
            TEXT("FIA GT3 discrete 20 ms ignition-cut severity when TC1 triggers (50% default; N/A on SU7 EV)."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::EscLevel, ECategory::PhysicsBrakes, EOptionKind::Slider, TEXT("Stability Control (ESC)"), TEXT("Assists"), TEXT("ESC"),
            TEXT("ESC yaw-moment and brake-vectoring strength (0% authentic GT3 default, 35% SU7 road/track default)."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::CountersteerAssist, ECategory::PhysicsBrakes, EOptionKind::Choice, TEXT("Countersteer Assist"), TEXT("Assists"), TEXT("CountersteerAssist"),
            TEXT("Optional gamepad/keyboard countersteer aid for rear oversteer (OFF / WEAK / STRONG). Automatically bypassed on DirectInput8 steering wheels.")},
        {ESettingId::VectorLevel, ECategory::PhysicsBrakes, EOptionKind::Slider, TEXT("Torque Vectoring"), TEXT("Assists"), TEXT("Vector"),
            TEXT("Independent dual-rear-motor electric torque vectoring (SU7 Ultra EV only; N/A on RWD FIA GT3)."),
            0.0, 1.0, 0.05, true, TEXT("")},
        {ESettingId::LaunchControl, ECategory::PhysicsBrakes, EOptionKind::Toggle, TEXT("Launch Control"), TEXT("Assists"), TEXT("Launch"),
            TEXT("Standstill full-throttle launch ramp and traction limiting (on by default).")},
        {ESettingId::ManualShiftMode, ECategory::PhysicsBrakes, EOptionKind::Toggle, TEXT("Gearbox Mode"), TEXT("Driving"), TEXT("ManualShift"),
            TEXT("Sequential gearbox shifting: Auto (ECU auto-shift with paddle hold) or Manual (driver paddle control only).")},
        {ESettingId::CameraView, ECategory::Driving, EOptionKind::Choice, TEXT("Driving Camera"), TEXT("Camera"), TEXT("View"),
            TEXT("In-race driving camera view: Close Chase, Far Chase or Hood (press V while driving to cycle).")},
        {ESettingId::FovOffset, ECategory::Driving, EOptionKind::Slider, TEXT("Field of View Offset"), TEXT("Camera"), TEXT("FovOffsetDeg"),
            TEXT("Added to the dynamic chase/hood driving FOV in degrees."),
            -12.0, 18.0, 1.0, false, TEXT("DEG")},
        {ESettingId::HeightOffset, ECategory::Driving, EOptionKind::Slider, TEXT("Camera Height Offset"), TEXT("Camera"), TEXT("HeightOffsetCm"),
            TEXT("Raises or lowers the chase/hood driving camera mount by centimetres."),
            -30.0, 50.0, 5.0, false, TEXT("CM")},
        {ESettingId::Hud, ECategory::Driving, EOptionKind::Toggle, TEXT("HUD Visible"), TEXT("Display"), TEXT("Hud"),
            TEXT("Show the in-game driving HUD. Settings (F1) and its overlay stay available.")},
        {ESettingId::CornerAdvice, ECategory::Driving, EOptionKind::Toggle, TEXT("Corner Advice"), TEXT("Driving"), TEXT("CornerAdvice"),
            TEXT("Show the manual corner/brake guidance panel (B toggles for the current drive).")},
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
            TEXT("Scalability preset (Low..Cinematic). Engine Default leaves startup scalability untouched.")},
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
        {ESettingId::SteeringSensitivity, ECategory::Controls, EOptionKind::Slider, TEXT("Steering Sensitivity"), TEXT("Controls"), TEXT("SteeringSensitivity"),
            TEXT("Manual steering lock scale for gamepad stick and keyboard targets (100% default)."),
            0.50, 1.50, 0.05, true, TEXT("")},
        {ESettingId::SteeringCurve, ECategory::Controls, EOptionKind::Slider, TEXT("Steering Curve"), TEXT("Controls"), TEXT("SteeringCurve"),
            TEXT("Gamepad stick curve exponent (1.00 default keeps linear+quadratic feel; lower = quicker response)."),
            0.60, 2.00, 0.05, false, TEXT("")},
        {ESettingId::SteeringDeadzone, ECategory::Controls, EOptionKind::Slider, TEXT("Steering Deadzone"), TEXT("Controls"), TEXT("SteeringDeadzone"),
            TEXT("Manual steering stick dead zone (11% default)."),
            0.0, 0.30, 0.01, true, TEXT("")},
        {ESettingId::GamepadHaptics, ECategory::Controls, EOptionKind::Toggle, TEXT("Gamepad Haptics"), TEXT("Controls"), TEXT("GamepadHaptics"),
            TEXT("Dual-motor gamepad tactile feedback for kerbs, tire slip saturation, ABS pulses, TC and impacts.")},
        {ESettingId::FfbGain, ECategory::Controls, EOptionKind::Slider, TEXT("FFB Gain"), TEXT("Controls"), TEXT("FfbGain"),
            TEXT("Master force-feedback gain for gamepad haptics and DirectInput8 steering wheels (100% default)."),
            0.0, 1.50, 0.05, true, TEXT("")},
        {ESettingId::FfbDamping, ECategory::Controls, EOptionKind::Slider, TEXT("FFB Damping"), TEXT("Controls"), TEXT("FfbDamping"),
            TEXT("Local 400 Hz steering-wheel velocity damping to prevent direct-drive oscillation (15% default)."),
            0.0, 1.00, 0.05, true, TEXT("")},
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

const TCHAR* CategoryName(ECategory Category)
{
    switch (Category)
    {
    case ECategory::PhysicsBrakes: return TEXT("ASSISTS & PHYSICS");
    case ECategory::Driving: return TEXT("DRIVING & CAMERA");
    case ECategory::CameraDisplay: return TEXT("DISPLAY & DLSS");
    case ECategory::Audio: return TEXT("AUDIO");
    case ECategory::Controls: return TEXT("CONTROLS");
    case ECategory::Credits: return TEXT("CREDITS");
    default: return TEXT("");
    }
}

TArray<ESettingId> CategoryOptions(ECategory Category)
{
    TArray<ESettingId> Out;
    for (const FOptionDef& Def : Options())
        if (Def.Category == Category) Out.Add(Def.Id);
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
    if (Id == ESettingId::ManualShiftMode)
        return Settings.bManualShiftMode ? TEXT("MANUAL") : TEXT("AUTO");
    bool bBool = false;
    if (GetBoolField(Settings, Id, bBool))
        return bBool ? TEXT("ON") : TEXT("OFF");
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
        const int32 Index = ChoiceIndex(Id, Settings.AbsMode);
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("3 · Default (Balanced)");
    }
    case ESettingId::CountersteerAssist:
        return TourSteering::CountersteerAssistLabel(Settings.CountersteerAssist);
    case ESettingId::CameraView:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, CameraKey(Settings.CameraView));
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("Close Chase (Default)");
    }
    case ESettingId::PerfOverlay:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, PerfOverlayKey(Settings.PerfOverlay));
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("Compact (Default)");
    }
    case ESettingId::WindowMode:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, WindowKey(Settings.WindowMode));
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("Launch Default");
    }
    case ESettingId::Resolution:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, Settings.Resolution);
        return Index != INDEX_NONE ? Set.Labels[Index] : Settings.Resolution;
    }
    case ESettingId::FpsCap:
        return Settings.FpsCap == 0 ? FString(TEXT("Unlimited")) : FString::Printf(TEXT("%d FPS"), Settings.FpsCap);
    case ESettingId::Quality:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, QualityKey(Settings.Quality));
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("Engine Default");
    }
    case ESettingId::Upscaler:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, UpscalerKey(Settings.Upscaler));
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("TSR Native (Default)");
    }
    case ESettingId::FrameGeneration:
        return Settings.FrameGeneration >= 2 && Settings.FrameGeneration <= 4
            ? FString::Printf(TEXT("%dx"), Settings.FrameGeneration) : FString(TEXT("Off (Default)"));
    case ESettingId::AiDifficulty:
    {
        const FChoiceSet& Set = GetChoices(Id);
        const int32 Index = ChoiceIndex(Id, AiDifficultyKey(Settings.AiDifficulty));
        return Index != INDEX_NONE ? Set.Labels[Index] : TEXT("Medium (Default)");
    }
    case ESettingId::AiSpeedCap:
        return Settings.AiSpeedCapKph <= 0 ? FString(TEXT("Script Default"))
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
    if (static_cast<uint8>(S.PhysicsMode) > static_cast<uint8>(EPhysicsMode::Compat)) S.PhysicsMode = EPhysicsMode::Overhaul;
    if (static_cast<uint8>(S.AiDifficulty) > static_cast<uint8>(EAIDifficulty::High)) S.AiDifficulty = EAIDifficulty::Medium;
    S.BrakeMode = NormalizeBrakeMode(S.BrakeMode, false);
    if (static_cast<uint8>(S.CameraView) > static_cast<uint8>(ECameraView::Hood)) S.CameraView = ECameraView::Close;
    if (static_cast<uint8>(S.PerfOverlay) > static_cast<uint8>(EPerfOverlayMode::Detailed)) S.PerfOverlay = EPerfOverlayMode::Compact;
    if (static_cast<uint8>(S.WindowMode) > static_cast<uint8>(ETourWindowMode::Windowed)) S.WindowMode = ETourWindowMode::Default;
    if (static_cast<uint8>(S.Quality) > static_cast<uint8>(EQualityPreset::Cinematic)) S.Quality = EQualityPreset::EngineDefault;
    if (static_cast<uint8>(S.Upscaler) > static_cast<uint8>(EUpscaler::DlssPerformance)) S.Upscaler = EUpscaler::Native;
    if (S.FrameGeneration < 2 || S.FrameGeneration > 4) S.FrameGeneration = 0;
    if (S.FrameGeneration > 0) S.bReflex = true;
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
    S.MasterVolume = ClampFinite(S.MasterVolume, 0.0, 1.0, 1.0);
    S.EngineVolume = ClampFinite(S.EngineVolume, 0.0, 1.0, 1.0);
    S.RivalVolume = ClampFinite(S.RivalVolume, 0.0, 1.0, 1.0);
    S.TireVolume = ClampFinite(S.TireVolume, 0.0, 1.0, 1.0);
    S.WindVolume = ClampFinite(S.WindVolume, 0.0, 1.0, 1.0);
    S.SteeringSensitivity = ClampFinite(S.SteeringSensitivity, 0.50, 1.50, 1.00);
    S.SteeringCurve = ClampFinite(S.SteeringCurve, 0.60, 2.00, 1.00);
    S.SteeringDeadzone = ClampFinite(S.SteeringDeadzone, 0.0, 0.30, 0.11);
    S.FfbGain = ClampFinite(S.FfbGain, 0.0, 1.50, 1.00);
    S.FfbDamping = ClampFinite(S.FfbDamping, 0.0, 1.00, 0.15);
    if (!IsValidWheelRotation(S.WheelRotationDeg)) S.WheelRotationDeg = 540;
    if (const TourTrackRegistry::FTourTrackDescriptor* TrackDesc = TourTrackRegistry::Find(S.SelectedTrack))
        S.SelectedTrack = TrackDesc->TrackId.ToString();
    else
        S.SelectedTrack = TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::SilverstoneGP).TrackId.ToString();
}

bool FTourSettings::Equals(const FTourSettings& O) const
{
    return PhysicsMode == O.PhysicsMode && BrakeMode == O.BrakeMode && bBrakeAssist == O.bBrakeAssist &&
        Nearly(GripScale, O.GripScale) && bAbs == O.bAbs && AbsMode == O.AbsMode && bEbd == O.bEbd &&
        Nearly(TcLevel, O.TcLevel) && Nearly(Tc2Level, O.Tc2Level) &&
        Nearly(EscLevel, O.EscLevel) && CountersteerAssist == O.CountersteerAssist && Nearly(VectorLevel, O.VectorLevel) &&
        bLaunchControl == O.bLaunchControl && bManualShiftMode == O.bManualShiftMode &&
        bCornerAdvice == O.bCornerAdvice &&
        AiDifficulty == O.AiDifficulty && AiSpeedCapKph == O.AiSpeedCapKph &&
        CameraView == O.CameraView && Nearly(FovOffsetDeg, O.FovOffsetDeg) && Nearly(HeightOffsetCm, O.HeightOffsetCm) &&
        bHud == O.bHud && PerfOverlay == O.PerfOverlay && WindowMode == O.WindowMode && Resolution == O.Resolution && bVSync == O.bVSync &&
        FpsCap == O.FpsCap && Quality == O.Quality && bReflections == O.bReflections && bClouds == O.bClouds &&
        UpscalingEquals(O) &&
        Nearly(MasterVolume, O.MasterVolume) && Nearly(EngineVolume, O.EngineVolume) &&
        Nearly(RivalVolume, O.RivalVolume) &&
        Nearly(TireVolume, O.TireVolume) && Nearly(WindVolume, O.WindVolume) &&
        Nearly(SteeringSensitivity, O.SteeringSensitivity) && Nearly(SteeringCurve, O.SteeringCurve) &&
        Nearly(SteeringDeadzone, O.SteeringDeadzone) &&
        bGamepadHaptics == O.bGamepadHaptics && Nearly(FfbGain, O.FfbGain) &&
        Nearly(FfbDamping, O.FfbDamping) && bFfbInvert == O.bFfbInvert &&
        WheelRotationDeg == O.WheelRotationDeg &&
        SelectedTrack.Equals(O.SelectedTrack, ESearchCase::IgnoreCase);
}

bool FTourSettings::PhysicsEquals(const FTourSettings& O) const
{
    return PhysicsMode == O.PhysicsMode && BrakeMode == O.BrakeMode && bBrakeAssist == O.bBrakeAssist &&
        Nearly(GripScale, O.GripScale) && bAbs == O.bAbs && AbsMode == O.AbsMode && bEbd == O.bEbd &&
        Nearly(TcLevel, O.TcLevel) && Nearly(Tc2Level, O.Tc2Level) &&
        Nearly(EscLevel, O.EscLevel) && bEscOverridden == O.bEscOverridden &&
        CountersteerAssist == O.CountersteerAssist &&
        Nearly(VectorLevel, O.VectorLevel) &&
        bLaunchControl == O.bLaunchControl && bManualShiftMode == O.bManualShiftMode;
}

bool FTourSettings::UpscalingEquals(const FTourSettings& O) const
{
    return Upscaler == O.Upscaler && bReflex == O.bReflex &&
        bRayReconstruction == O.bRayReconstruction && FrameGeneration == O.FrameGeneration;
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
        if (Match->Id == ESettingId::EscLevel)
        {
            // Preserve authentic GT3 0% ESC default unless saved INI explicitly customized ESC away from 0.35.
            InOut.bEscOverridden = !Nearly(InOut.EscLevel, 0.35);
        }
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
        }
        if (bWroteSection) Content += TEXT("\n");
    }
    Content += TEXT("[Session]\n");
    Content += FString::Printf(TEXT("Track=%s\n\n"), *Settings.SelectedTrack);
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
    if ((FParse::Value(Stream, TEXT("TourTC="), AssistNum) || FParse::Value(Stream, TEXT("TC="), AssistNum)) &&
        FMath::IsFinite(AssistNum))
    {
        Cli.TcLevel = FMath::Clamp(AssistNum, 0.0, 1.0);
        Add(FString::Printf(TEXT("TourTC=%.2f"), *Cli.TcLevel));
    }
    if ((FParse::Value(Stream, TEXT("TourTC2="), AssistNum) || FParse::Value(Stream, TEXT("TC2="), AssistNum)) &&
        FMath::IsFinite(AssistNum))
    {
        Cli.Tc2Level = FMath::Clamp(AssistNum, 0.0, 1.0);
        Add(FString::Printf(TEXT("TourTC2=%.2f"), *Cli.Tc2Level));
    }
    if ((FParse::Value(Stream, TEXT("TourESC="), AssistNum) || FParse::Value(Stream, TEXT("ESC="), AssistNum)) &&
        FMath::IsFinite(AssistNum))
    {
        Cli.EscLevel = FMath::Clamp(AssistNum, 0.0, 1.0);
        Add(FString::Printf(TEXT("TourESC=%.2f"), *Cli.EscLevel));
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
        const EUpscaler Mode = ParseUpscaler(UpscalerText);
        Cli.Upscaler = Mode;
        Add(FString::Printf(TEXT("TourUpscaler=%s"), UpscalerKey(Mode)));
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
        }
    }
    if (Cli.PhysicsMode.IsSet()) Out.PhysicsMode = Cli.PhysicsMode.GetValue();
    if (Cli.BrakeMode.IsSet()) Out.BrakeMode = Cli.BrakeMode.GetValue();
    if (Cli.BrakeAssist.IsSet()) Out.bBrakeAssist = Cli.BrakeAssist.GetValue();
    if (Cli.GripScale.IsSet()) Out.GripScale = Cli.GripScale.GetValue();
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
        if (Cli.Ebd.IsSet()) Out.bEbd = Cli.Ebd.GetValue();
        if (Cli.TcLevel.IsSet()) Out.TcLevel = Cli.TcLevel.GetValue();
        if (Cli.Tc2Level.IsSet()) Out.Tc2Level = Cli.Tc2Level.GetValue();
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
    if (Cli.PerfOverlay.IsSet()) Out.PerfOverlay = Cli.PerfOverlay.GetValue();
    if (Cli.Upscaler.IsSet()) Out.Upscaler = Cli.Upscaler.GetValue();
    if (Cli.RayReconstruction.IsSet()) Out.bRayReconstruction = Cli.RayReconstruction.GetValue();
    if (Cli.Reflex.IsSet())
    {
        Out.bReflex = Cli.Reflex.GetValue();
        if (!Out.bReflex && !Cli.FrameGeneration.IsSet()) Out.FrameGeneration = 0;
    }
    if (Cli.FrameGeneration.IsSet()) Out.FrameGeneration = Cli.FrameGeneration.GetValue();
    if (Cli.Track.IsSet()) Out.SelectedTrack = Cli.Track.GetValue();
    Validate(Out);
    return Out;
}

void ApplyPhysics(const FTourSettings& Settings, TourUltra::FVehicleState& State)
{
    if (Settings.PhysicsMode == EPhysicsMode::Compat)
    {
        State.ResetCompat();
        return;
    }
    State.Reset();
    // Reset() already configures the GT3-class track setup; only "wet" overlays
    // wet-track weather conditions on the GT3 package.
    if (Settings.BrakeMode == TEXT("wet"))
    {
        if (State.Profile.bGT3())
        {
            // BUG-4: preserve GT3 cast-iron Brembo hardware (380/355 mm), thermal,
            // aero, disabled launch envelope, and disabled EV regen under wet mode;
            // overlay only wet-weather grooved compound friction and Bosch M5 wet ABS targets.
            TourBrakeGrip::FCompoundSpec Gt3WetCompound = TourBrakeGrip::FCompoundSpec::WetIntermediate();
            Gt3WetCompound.LoadRefN = State.Compound.LoadRefN;
            Gt3WetCompound.LoadSlope = State.Compound.LoadSlope;
            Gt3WetCompound.LoadClampMin = State.Compound.LoadClampMin;
            Gt3WetCompound.LoadClampMax = State.Compound.LoadClampMax;
            State.Compound = Gt3WetCompound;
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
            TourBrakeController::ResetState(State.BrakeControllerState, State.BrakeControllerConfig,
                Gt3WetInitialBrakeTempC);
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
            TourBrakeController::ResetState(State.BrakeControllerState, State.BrakeControllerConfig,
                Profile.InitialTempC);
            State.AeroBrakeSpec = Profile.Aero;
            TourBrakeAero::ResetState(State.AeroBrakeState);
            State.LaunchEnvelope = Profile.Launch;
            State.RegenSpec = Profile.Regen;
            TourBrakeDrivetrain::ResetState(State.RegenState, State.RegenSpec);
        }
    }
    const TourBrakeController::EAbsMode TargetAbsMode = Settings.bAbs
        ? TourBrakeController::ParseAbsMode(Settings.AbsMode)
        : TourBrakeController::EAbsMode::Off;
    TourBrakeController::ApplyAbsMode(State.BrakeControllerConfig.Abs, TargetAbsMode);
    State.BrakeControllerConfig.Ebd.bEnabled = Settings.bEbd;
    State.AssistConfig.TcLevel = Settings.TcLevel;
    if (State.Profile.bGT3())
    {
        State.AssistConfig.Tc2Level = Settings.Tc2Level;
        State.AssistConfig.EscLevel = Settings.bEscOverridden ? Settings.EscLevel : TourUltra::Gt3DefaultEscLevel;
        State.AssistConfig.VectorLevel = TourUltra::Gt3DefaultVectorLevel;
    }
    else
    {
        State.AssistConfig.Tc2Level = -1.0;
        State.AssistConfig.EscLevel = Settings.EscLevel;
        State.AssistConfig.VectorLevel = Settings.VectorLevel;
    }
    State.AssistConfig.LaunchLevel = Settings.bLaunchControl ? 1.0 : 0.0;
    State.bManualShiftMode = Settings.bManualShiftMode;
}

void ApplyCliAssistOverrides(const FCliOverrides& Cli, const FTourSettings& Settings,
    TourUltra::FVehicleState& State)
{
    if (State.bPhysicsCompat) return;
    if (Cli.AssistPreset.IsSet())
    {
        const TourAssists::EPreset Preset = TourAssists::ParsePreset(Cli.AssistPreset.GetValue());
        const bool bWasIce = State.AssistConfig.bIceIgnitionCut;
        State.AssistConfig = TourAssists::FConfig::ForPreset(Preset);
        if (bWasIce)
        {
            State.AssistConfig.bIceIgnitionCut = true;
            State.AssistConfig.TcSlewUpPerS = TourAssists::Constants::IceTcSlewUpPerS;
            State.AssistConfig.TcSlewDownPerS = TourAssists::Constants::IceTcSlewDownPerS;
            State.AssistConfig.TcIgnitionCutPeriodS = TourAssists::Constants::IceIgnitionCutPeriodS;
        }
        State.AssistState.Reset();
        if (Preset == TourAssists::EPreset::Wet) State.BrakeControllerConfig.bWetMode = true;
        // Re-apply resolved Settings assist levels so live Settings UI edits win over startup preset.
        State.AssistConfig.TcLevel = Settings.TcLevel;
        State.AssistConfig.Tc2Level = State.Profile.bGT3() ? Settings.Tc2Level : -1.0;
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
    return FString::Printf(TEXT("file=%s loaded=%d ignored_saved=%d physics=%s brake_mode=%s brake_assist=%d grip=%.3f abs=%d ebd=%d tc=%.2f esc=%.2f countersteer=%s vector=%.2f launch=%d corner_advice=%d ai_diff=%s ai_cap=%d camera=%s fov=%+.0f height=%+.0f hud=%d perf_overlay=%s window=%s res=%s vsync=%d fps=%d quality=%s reflections=%d clouds=%d upscaler=%s reflex=%d rr=%d fg=%d audio=%.2f/%.2f/%.2f/%.2f/%.2f steering=%.2f/%.2f/%.2f ffb=%d/%.2f/%.2f/%d/%ddeg overrides=%s"),
        *FriendlyPath(Path), bLoadedFile ? 1 : 0, bIgnoredSaved ? 1 : 0, PhysicsKey(S.PhysicsMode), *S.BrakeMode,
        S.bBrakeAssist ? 1 : 0, S.GripScale, S.bAbs ? 1 : 0, S.bEbd ? 1 : 0, S.TcLevel, S.EscLevel,
        CountersteerAssistKey(S.CountersteerAssist), S.VectorLevel,
        S.bLaunchControl ? 1 : 0, S.bCornerAdvice ? 1 : 0, AiDifficultyKey(S.AiDifficulty), S.AiSpeedCapKph, CameraKey(S.CameraView),
        S.FovOffsetDeg, S.HeightOffsetCm, S.bHud ? 1 : 0, PerfOverlayKey(S.PerfOverlay), WindowKey(S.WindowMode), *S.Resolution,
        S.bVSync ? 1 : 0, S.FpsCap, QualityKey(S.Quality), S.bReflections ? 1 : 0, S.bClouds ? 1 : 0,
        UpscalerKey(S.Upscaler), S.bReflex ? 1 : 0, S.bRayReconstruction ? 1 : 0, S.FrameGeneration,
        S.MasterVolume, S.EngineVolume, S.RivalVolume, S.TireVolume, S.WindVolume,
        S.SteeringSensitivity, S.SteeringCurve, S.SteeringDeadzone,
        S.bGamepadHaptics ? 1 : 0, S.FfbGain, S.FfbDamping, S.bFfbInvert ? 1 : 0, S.WheelRotationDeg, *Overrides);
}

void FTourSettingsMenu::Open(const FTourSettings& Active)
{
    bOpen = true;
    bDirty = false;
    Category = 0;
    Selection = 0;
    FocusZone = ESettingsFocusZone::Options;
    ActionButton = ESettingsActionButton::Back;
    Draft = Active;
}

void FTourSettingsMenu::Close()
{
    bOpen = false;
    bDirty = false;
    FocusZone = ESettingsFocusZone::Options;
    ActionButton = ESettingsActionButton::Back;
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
    const bool bCredits = (Category == static_cast<int32>(ECategory::Credits));
    switch (Button)
    {
        case ESettingsActionButton::ResetDefaults: return !bCredits;
        case ESettingsActionButton::ApplyAndSave:  return !bCredits && bDirty;
        case ESettingsActionButton::Back:          return true;
        default:                                   return false;
    }
}

void FTourSettingsMenu::EnsureValidFocusZone()
{
    if (!bOpen) return;
    if (FocusZone == ESettingsFocusZone::Options && RowCount() <= 0)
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
    EnsureValidFocusZone();

    if (FocusZone == ESettingsFocusZone::CategoryBar)
    {
        if (Step > 0)
        {
            if (Rows > 0)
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
    return CategoryOptions(static_cast<ECategory>(Category)).Num();
}

ESettingId FTourSettingsMenu::RowId(int32 Index) const
{
    const TArray<ESettingId> Rows = CategoryOptions(static_cast<ECategory>(Category));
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
