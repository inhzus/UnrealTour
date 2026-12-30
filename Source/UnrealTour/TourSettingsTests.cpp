#include "TourSettings.h"
#include "TourMode.h"
#include "Rendering/TourLookDev.h"
#include "TourManual.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourAssists.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourBrakeGrip.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSettingsModelTest,"UnrealTour.Settings.Model",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourSettingsModelTest::RunTest(const FString&)
{
    using namespace TourSettings;
    const auto Quality = ResolveUpscaling(TEXT("-TourUpscaler=DLSSQuality -TourRR=1 -TourReflex=1 -TourFG=3"));
    TestTrue(TEXT("DLSS flags"), Quality.Mode == EUpscaler::DlssQuality && Quality.bRayReconstruction &&
        Quality.bReflex && Quality.FrameGeneration == 3);
    const auto Perf = ResolveUpscaling(TEXT("-TourUpscaler=DLSSPerformance -TourFG=4"), Quality);
    TestTrue(TEXT("DLSS Performance and 4x FG"), Perf.Mode == EUpscaler::DlssPerformance &&
        Perf.FrameGeneration == 4 && Perf.bReflex);
    const auto Balanced = ResolveUpscaling(TEXT("-TourUpscaler=TSRBalanced -TourFG=off"), Quality);
    TestTrue(TEXT("Override mode while preserving INI flags"), Balanced.Mode == EUpscaler::TsrBalanced &&
        Balanced.FrameGeneration == 0 && Balanced.bReflex);
    const auto Invalid = ResolveUpscaling(TEXT("-TourUpscaler=bad -TourFG=5 -TourRR=0"), Quality);
    TestTrue(TEXT("Invalid values fail closed"), Invalid.Mode == EUpscaler::Native &&
        !Invalid.bRayReconstruction && Invalid.FrameGeneration == 0);
    FTourSettings D;
    ResetToDefaults(D);
    TestTrue(TEXT("Default physics overhaul"),D.PhysicsMode==EPhysicsMode::Overhaul);
    TestTrue(TEXT("Default brake mode race"),D.BrakeMode==TEXT("race"));
    TestFalse(TEXT("Default brake assist off"),D.bBrakeAssist);
    TestTrue(TEXT("Default grip 100%"),FMath::IsNearlyEqual(D.GripScale,1.));
    TestEqual(TEXT("Default damage mode is Light"),D.DamageMode,ETourDamageMode::Light);
    TestTrue(TEXT("Default ABS/EBD on"),D.bAbs&&D.bEbd);
    TestTrue(TEXT("Default assist levels match ProductionGT"),
        FMath::IsNearlyEqual(D.TcLevel,.25)&&FMath::IsNearlyEqual(D.EscLevel,.35)&&
        FMath::IsNearlyEqual(D.VectorLevel,.30)&&D.bLaunchControl);
    TestTrue(TEXT("Default corner advice and AI difficulty/cap"),
        D.bCornerAdvice&&D.AiDifficulty==EAIDifficulty::Medium&&D.AiSpeedCapKph==0);
    TestTrue(TEXT("Default camera/display"),
        D.CameraView==ECameraView::Close&&FMath::IsNearlyZero(D.FovOffsetDeg)&&
        FMath::IsNearlyZero(D.HeightOffsetCm)&&D.bHud&&D.bShowProximityRadar&&
        FMath::IsNearlyZero(D.HudSafeZoneMarginPct)&&D.PerfOverlay==EPerfOverlayMode::Compact&&
        D.WindowMode==ETourWindowMode::Default&&
        D.Resolution==TEXT("default")&&!D.bVSync&&D.FpsCap==120&&
        D.Quality==EQualityPreset::EngineDefault&&D.bReflections&&D.bClouds&&
        D.Upscaler==EUpscaler::Native&&!D.bReflex&&!D.bRayReconstruction&&D.FrameGeneration==0);
    TestTrue(TEXT("Default audio unity"),FMath::IsNearlyEqual(D.MasterVolume,1.)&&
        FMath::IsNearlyEqual(D.EngineVolume,1.)&&FMath::IsNearlyEqual(D.RivalVolume,1.)&&
        FMath::IsNearlyEqual(D.TireVolume,1.)&&FMath::IsNearlyEqual(D.WindVolume,1.)&&
        FMath::IsNearlyEqual(D.MenuMusicVolume,1.)&&
        D.AudioOutputMode==EAudioOutputMode::Headphones&&
        D.AudioDynamicRange==EAudioDynamicRange::FullSim);
    TestTrue(TEXT("Default steering"),FMath::IsNearlyEqual(D.SteeringSensitivity,1.)&&
        FMath::IsNearlyEqual(D.SteeringCurve,1.)&&FMath::IsNearlyEqual(D.SteeringDeadzone,.11)&&
        FMath::IsNearlyEqual(D.BrakeGamma,1.)&&
        D.bGamepadHaptics && FMath::IsNearlyEqual(D.FfbGain,1.) && FMath::IsNearlyEqual(D.FfbDamping,.15) &&
        FMath::IsNearlyEqual(D.FfbRoadDetail,1.) && !D.bFfbInvert && D.WheelRotationDeg==540);
    {
        TourDrive::FManualInput In;
        In.Keys=.5f;
        In.Stick=.5f;
        const float DefaultDemand=In.Demand();
        TourSteering::FInputFilter Filter;
        Filter.Deadzone=D.SteeringDeadzone;
        Filter.CurveExponent=D.SteeringCurve;
        Filter.LinearScale=D.SteeringSensitivity;
        Filter.QuadraticMix=.48;
        TestTrue(TEXT("Default steering filter matches legacy Demand"),
            FMath::IsNearlyEqual(In.Demand(Filter),DefaultDemand,1.e-6f));
        Filter.LinearScale=.5f;
        TestTrue(TEXT("Steering sensitivity reduces combined demand"),In.Demand(Filter)<DefaultDemand);
        TourDrive::FManualInput KeysOnly;
        KeysOnly.Keys=.5f;
        TestTrue(TEXT("Steering sensitivity scales keyboard lock"),
            FMath::IsNearlyEqual(KeysOnly.Demand(Filter),.25f,1.e-6f));
        TourDrive::FManualInput StickOnly;
        StickOnly.Stick=.5f;
        Filter.LinearScale=1.f;
        Filter.CurveExponent=1.f;
        const float Curve1=StickOnly.Demand(Filter);
        Filter.CurveExponent=2.f;
        const float Curve2=StickOnly.Demand(Filter);
        TestTrue(TEXT("Steering curve exponent changes stick response"),FMath::Abs(Curve1-Curve2)>.01f);
    }

    // Descriptor schema and category counts (HUD 2.3B: StandingsGapMode + SpectateBroadcastHud exposed in Driving;
    // Audio 4.0A: AudioOutputMode + AudioDynamicRange exposed in Audio).
    TestEqual(TEXT("Default language is English"),D.Language,ETourLanguage::English);
    TestEqual(TEXT("Option count"),Options().Num(),49);
    TestEqual(TEXT("Assists & Physics full options (Language + 6 essentials + DamageMode)"),CategoryOptions(ECategory::PhysicsBrakes).Num(),8);
    TestEqual(TEXT("Language is row 0 of first tab"),CategoryOptions(ECategory::PhysicsBrakes)[0],ESettingId::Language);
    TestEqual(TEXT("Row 1 is Gearbox"),CategoryOptions(ECategory::PhysicsBrakes)[1],ESettingId::ManualShiftMode);
    TestEqual(TEXT("Row 2 is ABS"),CategoryOptions(ECategory::PhysicsBrakes)[2],ESettingId::AbsMode);
    TestEqual(TEXT("Row 3 is Traction Control"),CategoryOptions(ECategory::PhysicsBrakes)[3],ESettingId::TcLevel);
    TestEqual(TEXT("Row 4 is Stability Control (ESP)"),CategoryOptions(ECategory::PhysicsBrakes)[4],ESettingId::EscLevel);
    TestEqual(TEXT("Row 5 is Countersteer Assist"),CategoryOptions(ECategory::PhysicsBrakes)[5],ESettingId::CountersteerAssist);
    TestEqual(TEXT("Row 6 is Braking Aid"),CategoryOptions(ECategory::PhysicsBrakes)[6],ESettingId::BrakingAid);
    TestEqual(TEXT("Row 7 is Damage Mode"),CategoryOptions(ECategory::PhysicsBrakes)[7],ESettingId::DamageMode);
    // Context-aware auto-hiding: SU7 hides Gearbox; Steering Wheel hides Countersteer Assist; zero N/A rows!
    {
        FSettingsContext Gt3PadCtx{true, true, false, ETourVehicleId::HuracanGt3};
        FSettingsContext Su7PadCtx{false, false, false, ETourVehicleId::Su7Ultra};
        FSettingsContext Gt3WheelCtx{true, true, true, ETourVehicleId::Porsche992Gt3R};
        FSettingsContext Su7WheelCtx{false, false, true, ETourVehicleId::Su7Ultra};
        const TArray<ESettingId> Gt3PadRows = CategoryOptions(ECategory::PhysicsBrakes, Gt3PadCtx);
        const TArray<ESettingId> Su7PadRows = CategoryOptions(ECategory::PhysicsBrakes, Su7PadCtx);
        const TArray<ESettingId> Gt3WheelRows = CategoryOptions(ECategory::PhysicsBrakes, Gt3WheelCtx);
        const TArray<ESettingId> Su7WheelRows = CategoryOptions(ECategory::PhysicsBrakes, Su7WheelCtx);
        TestEqual(TEXT("GT3 + Gamepad shows Language + all 6 assists + DamageMode (8 rows)"), Gt3PadRows.Num(), 8);
        TestEqual(TEXT("SU7 EV + Gamepad auto-hides Gearbox (7 rows)"), Su7PadRows.Num(), 7);
        TestFalse(TEXT("SU7 EV hides ManualShiftMode"), Su7PadRows.Contains(ESettingId::ManualShiftMode));
        TestEqual(TEXT("GT3 + Wheel auto-hides Countersteer Assist (7 rows)"), Gt3WheelRows.Num(), 7);
        TestFalse(TEXT("Wheel hides CountersteerAssist"), Gt3WheelRows.Contains(ESettingId::CountersteerAssist));
        TestEqual(TEXT("SU7 EV + Wheel hides both Gearbox and Countersteer (6 rows)"), Su7WheelRows.Num(), 6);
        TestFalse(TEXT("SU7 EV + Wheel hides ManualShiftMode and CountersteerAssist"),
            Su7WheelRows.Contains(ESettingId::ManualShiftMode) || Su7WheelRows.Contains(ESettingId::CountersteerAssist));
    }
    TestEqual(TEXT("Language choice count"),ChoiceKeys(ESettingId::Language).Num(),2);
    TestEqual(TEXT("Driving & Camera options (HUD Profile + ProximityRadar + Ultrawide Inset + Standings Timing + Spectate Broadcast HUD + ManualCooldownLap)"),CategoryOptions(ECategory::Driving).Num(),11);
    TestEqual(TEXT("Display & DLSS options"),CategoryOptions(ECategory::CameraDisplay).Num(),12);
    TestEqual(TEXT("Audio options"),CategoryOptions(ECategory::Audio).Num(),8);
    TestEqual(TEXT("AudioOutputMode choice count"),ChoiceKeys(ESettingId::AudioOutputMode).Num(),2);
    TestEqual(TEXT("AudioDynamicRange choice count"),ChoiceKeys(ESettingId::AudioDynamicRange).Num(),3);
    TestTrue(TEXT("AudioOutputMode & DynamicRange default texts"),
        ValueText(D,ESettingId::AudioOutputMode)==TEXT("Headphones (Binaural)")&&
        ValueText(D,ESettingId::AudioDynamicRange)==TEXT("Full Sim (Default)"));
    {
        FTourSettings AudEdit = D;
        TestTrue(TEXT("AudioOutputMode cycles Headphones -> Speakers -> Headphones"),
            AdjustValue(AudEdit, ESettingId::AudioOutputMode, 1) &&
            AudEdit.AudioOutputMode == EAudioOutputMode::Speakers &&
            ValueText(AudEdit, ESettingId::AudioOutputMode) == TEXT("Stereo Speakers / TV") &&
            AdjustValue(AudEdit, ESettingId::AudioOutputMode, 1) &&
            AudEdit.AudioOutputMode == EAudioOutputMode::Headphones);
        TestTrue(TEXT("AudioDynamicRange cycles FullSim -> LivingRoom -> Night -> FullSim"),
            AdjustValue(AudEdit, ESettingId::AudioDynamicRange, 1) &&
            AudEdit.AudioDynamicRange == EAudioDynamicRange::LivingRoom &&
            ValueText(AudEdit, ESettingId::AudioDynamicRange) == TEXT("Living Room") &&
            AdjustValue(AudEdit, ESettingId::AudioDynamicRange, 1) &&
            AudEdit.AudioDynamicRange == EAudioDynamicRange::Night &&
            ValueText(AudEdit, ESettingId::AudioDynamicRange) == TEXT("Night") &&
            AdjustValue(AudEdit, ESettingId::AudioDynamicRange, 1) &&
            AudEdit.AudioDynamicRange == EAudioDynamicRange::FullSim);
        AudEdit.AudioOutputMode = EAudioOutputMode::Speakers;
        AudEdit.AudioDynamicRange = EAudioDynamicRange::Night;
        const TArray<FString> AudCmds = BuildAudioCommands(AudEdit);
        TestTrue(TEXT("BuildAudioCommands emits OutputMode & DynamicRange cvars"),
            AudCmds.Contains(TEXT("tour.Audio.OutputMode 1")) &&
            AudCmds.Contains(TEXT("tour.Audio.DynamicRange 2")));
    }
    TestEqual(TEXT("Controls options"),CategoryOptions(ECategory::Controls).Num(),10);
    TestEqual(TEXT("Bindings category has no editable rows"),CategoryOptions(ECategory::Bindings).Num(),0);
    TestEqual(TEXT("Credits category has no editable rows"),CategoryOptions(ECategory::Credits).Num(),0);
    TestEqual(TEXT("Settings category count is 7"),int32(ECategory::Count),7);
    TestEqual(TEXT("Bindings category index is 5"),int32(ECategory::Bindings),5);
    TestEqual(TEXT("Credits category index is 6"),int32(ECategory::Credits),6);
    TestTrue(TEXT("IsReadOnlyCategory true for Bindings & Credits only"),
        IsReadOnlyCategory(ECategory::Bindings) && IsReadOnlyCategory(ECategory::Credits) &&
        !IsReadOnlyCategory(ECategory::PhysicsBrakes) && !IsReadOnlyCategory(ECategory::Driving) &&
        !IsReadOnlyCategory(ECategory::CameraDisplay) && !IsReadOnlyCategory(ECategory::Audio) &&
        !IsReadOnlyCategory(ECategory::Controls));
    TestEqual(TEXT("AbsMode choice count (Off/Race/Default/Wet)"),ChoiceKeys(ESettingId::AbsMode).Num(),4);
    TestEqual(TEXT("TcLevel choice count (Off/Low/Medium/High)"),ChoiceKeys(ESettingId::TcLevel).Num(),4);
    TestEqual(TEXT("EscLevel choice count (Off/Weak/Strong)"),ChoiceKeys(ESettingId::EscLevel).Num(),3);
    TestEqual(TEXT("CountersteerAssist choice count"),ChoiceKeys(ESettingId::CountersteerAssist).Num(),3);
    TestEqual(TEXT("BrakingAid choice count (Off/HUD Cue/Auto-Brake)"),ChoiceKeys(ESettingId::BrakingAid).Num(),3);
    TestEqual(TEXT("DamageMode choice count (Off/Light/Realistic)"),ChoiceKeys(ESettingId::DamageMode).Num(),3);
    TestTrue(TEXT("DamageMode default text is Light (Auto-Repair)"),
        ValueText(D,ESettingId::DamageMode)==TEXT("Light (Auto-Repair)"));
    TestTrue(TEXT("FfbRoadDetail default text is 100%"),
        ValueText(D,ESettingId::FfbRoadDetail)==TEXT("100%"));
    TestTrue(TEXT("BrakeGamma default text is 1.00"),
        ValueText(D,ESettingId::BrakeGamma)==TEXT("1.00"));
    TestTrue(TEXT("HudSafeZoneMarginPct default text is 0%"),
        ValueText(D,ESettingId::HudSafeZoneMarginPct)==TEXT("0%"));
    TestTrue(TEXT("CountersteerAssist default is OFF"),
        D.CountersteerAssist==ECountersteerAssist::Off &&
        ValueText(D,ESettingId::CountersteerAssist)==TEXT("OFF"));
    TestTrue(TEXT("ManualShiftMode default text is AUTO"),ValueText(D,ESettingId::ManualShiftMode)==TEXT("AUTO"));
    TestTrue(TEXT("AbsMode default text is DEFAULT"),ValueText(D,ESettingId::AbsMode)==TEXT("DEFAULT"));
    TestTrue(TEXT("TcLevel default text is LOW"),ValueText(D,ESettingId::TcLevel)==TEXT("LOW"));
    TestTrue(TEXT("EscLevel default text is WEAK"),ValueText(D,ESettingId::EscLevel)==TEXT("WEAK"));
    TestTrue(TEXT("BrakingAid default text is HUD CUE"),
        D.GetBrakingAid()==EBrakingAid::HudCue && ValueText(D,ESettingId::BrakingAid)==TEXT("HUD CUE"));
    TestTrue(TEXT("PerfOverlay lives in Display & DLSS"),
        FindOption(ESettingId::PerfOverlay) && FindOption(ESettingId::PerfOverlay)->Category==ECategory::CameraDisplay);
    TestEqual(TEXT("PerfOverlay choice count"),ChoiceKeys(ESettingId::PerfOverlay).Num(),3);
    TestEqual(TEXT("Upscaler choice count"),ChoiceKeys(ESettingId::Upscaler).Num(),6);
    TestEqual(TEXT("WheelRotationDeg choice count"),ChoiceKeys(ESettingId::WheelRotationDeg).Num(),4);
    TestEqual(TEXT("FrameGeneration choice count"),ChoiceKeys(ESettingId::FrameGeneration).Num(),4);
    TestTrue(TEXT("Category name"),FString(CategoryName(ECategory::PhysicsBrakes))==TEXT("ASSISTS & PHYSICS"));
    TestTrue(TEXT("Driving & Camera category name"),FString(CategoryName(ECategory::Driving))==TEXT("DRIVING & CAMERA"));
    TestTrue(TEXT("Display & DLSS category name"),FString(CategoryName(ECategory::CameraDisplay))==TEXT("DISPLAY & DLSS"));
    TestTrue(TEXT("Bindings category name"),FString(CategoryName(ECategory::Bindings))==TEXT("BINDINGS"));
    TestTrue(TEXT("FOV value text"),ValueText(D,ESettingId::FovOffset)==TEXT("+0 DEG"));
    TestTrue(TEXT("Audio value text"),ValueText(D,ESettingId::AudioMaster)==TEXT("100%")&&
        ValueText(D,ESettingId::AudioRivals)==TEXT("100%"));
    TestTrue(TEXT("HUD profile and toggle value text"),
        ValueText(D,ESettingId::Hud)==TEXT("Full (Default)") &&
        ValueText(D,ESettingId::ProximityRadar)==TEXT("ON") &&
        ValueText(D,ESettingId::StandingsGapMode)==TEXT("GAP (Leader)") &&
        ValueText(D,ESettingId::SpectateBroadcastHud)==TEXT("ON"));

    // Adjust/activate semantics: slider snapping, clamping, toggle, discrete assist choice wrap.
    FTourSettings Edit=D;
    TestTrue(TEXT("AudioMaster decreases"),AdjustValue(Edit,ESettingId::AudioMaster,-1)&&
        FMath::IsNearlyEqual(Edit.MasterVolume,.95,1e-6));
    for (int32 I=0;I<25;++I) AdjustValue(Edit,ESettingId::AudioMaster,-1);
    TestTrue(TEXT("AudioMaster clamps at 0%"),FMath::IsNearlyEqual(Edit.MasterVolume,0.0,1e-6));
    AdjustValue(Edit,ESettingId::AudioMaster,1);
    AdjustValue(Edit,ESettingId::AudioMaster,-1);
    TestTrue(TEXT("AudioMaster snaps without drift"),FMath::IsNearlyEqual(Edit.MasterVolume,0.0,1e-6));
    Edit=D;
    TestTrue(TEXT("HUD Profile cycles Full -> Minimal -> Off -> Full"),
        AdjustValue(Edit,ESettingId::Hud,1)&&Edit.HudProfile==EHudProfile::Minimal&&Edit.bHud&&
        ValueText(Edit,ESettingId::Hud)==TEXT("Minimal")&&
        AdjustValue(Edit,ESettingId::Hud,1)&&Edit.HudProfile==EHudProfile::Off&&!Edit.bHud&&
        ValueText(Edit,ESettingId::Hud)==TEXT("Off")&&
        ActivateValue(Edit,ESettingId::Hud)&&Edit.HudProfile==EHudProfile::Full&&Edit.bHud);
    TestTrue(TEXT("Toggle off ProximityRadar"),AdjustValue(Edit,ESettingId::ProximityRadar,-1)&&!Edit.bShowProximityRadar);
    TestFalse(TEXT("Left on OFF is no-op"),AdjustValue(Edit,ESettingId::ProximityRadar,-1));
    TestTrue(TEXT("Activate flips toggle"),ActivateValue(Edit,ESettingId::ProximityRadar)&&Edit.bShowProximityRadar);
    Edit=D;
    TestTrue(TEXT("ABS cycles DEFAULT -> WET -> OFF -> RACE -> DEFAULT with bAbs synced"),
        AdjustValue(Edit,ESettingId::AbsMode,1)&&Edit.AbsMode==TEXT("strong")&&Edit.bAbs&&
        ValueText(Edit,ESettingId::AbsMode)==TEXT("WET")&&
        AdjustValue(Edit,ESettingId::AbsMode,1)&&Edit.AbsMode==TEXT("off")&&!Edit.bAbs&&
        ValueText(Edit,ESettingId::AbsMode)==TEXT("OFF")&&
        AdjustValue(Edit,ESettingId::AbsMode,1)&&Edit.AbsMode==TEXT("competition")&&Edit.bAbs&&
        ValueText(Edit,ESettingId::AbsMode)==TEXT("RACE")&&
        AdjustValue(Edit,ESettingId::AbsMode,1)&&Edit.AbsMode==TEXT("default")&&Edit.bAbs);
    Edit=D;
    TestTrue(TEXT("TC cycles LOW -> MEDIUM -> HIGH -> OFF -> LOW with coupled TC2"),
        AdjustValue(Edit,ESettingId::TcLevel,1)&&FMath::IsNearlyEqual(Edit.TcLevel,.55,1e-6)&&
        FMath::IsNearlyEqual(Edit.Tc2Level,.65,1e-6)&&ValueText(Edit,ESettingId::TcLevel)==TEXT("MEDIUM")&&
        AdjustValue(Edit,ESettingId::TcLevel,1)&&FMath::IsNearlyEqual(Edit.TcLevel,.85,1e-6)&&
        FMath::IsNearlyEqual(Edit.Tc2Level,.80,1e-6)&&ValueText(Edit,ESettingId::TcLevel)==TEXT("HIGH")&&
        AdjustValue(Edit,ESettingId::TcLevel,1)&&FMath::IsNearlyEqual(Edit.TcLevel,.00,1e-6)&&
        FMath::IsNearlyEqual(Edit.Tc2Level,.00,1e-6)&&ValueText(Edit,ESettingId::TcLevel)==TEXT("OFF")&&
        AdjustValue(Edit,ESettingId::TcLevel,1)&&FMath::IsNearlyEqual(Edit.TcLevel,.25,1e-6)&&
        FMath::IsNearlyEqual(Edit.Tc2Level,.50,1e-6)&&ValueText(Edit,ESettingId::TcLevel)==TEXT("LOW"));
    Edit=D;
    TestTrue(TEXT("ESP cycles WEAK -> STRONG -> OFF -> WEAK and marks bEscOverridden"),
        AdjustValue(Edit,ESettingId::EscLevel,1)&&FMath::IsNearlyEqual(Edit.EscLevel,.80,1e-6)&&Edit.bEscOverridden&&
        ValueText(Edit,ESettingId::EscLevel)==TEXT("STRONG")&&
        AdjustValue(Edit,ESettingId::EscLevel,1)&&FMath::IsNearlyEqual(Edit.EscLevel,.00,1e-6)&&Edit.bEscOverridden&&
        ValueText(Edit,ESettingId::EscLevel)==TEXT("OFF")&&
        AdjustValue(Edit,ESettingId::EscLevel,1)&&FMath::IsNearlyEqual(Edit.EscLevel,.35,1e-6)&&Edit.bEscOverridden&&
        ValueText(Edit,ESettingId::EscLevel)==TEXT("WEAK"));
    Edit=D;
    TestTrue(TEXT("BrakingAid cycles HUD CUE -> AUTO-BRAKE -> OFF -> HUD CUE"),
        AdjustValue(Edit,ESettingId::BrakingAid,1)&&Edit.GetBrakingAid()==EBrakingAid::AutoBrake&&
        Edit.bCornerAdvice&&Edit.bBrakeAssist&&ValueText(Edit,ESettingId::BrakingAid)==TEXT("AUTO-BRAKE")&&
        AdjustValue(Edit,ESettingId::BrakingAid,1)&&Edit.GetBrakingAid()==EBrakingAid::Off&&
        !Edit.bCornerAdvice&&!Edit.bBrakeAssist&&ValueText(Edit,ESettingId::BrakingAid)==TEXT("OFF")&&
        AdjustValue(Edit,ESettingId::BrakingAid,1)&&Edit.GetBrakingAid()==EBrakingAid::HudCue&&
        Edit.bCornerAdvice&&!Edit.bBrakeAssist&&ValueText(Edit,ESettingId::BrakingAid)==TEXT("HUD CUE"));
    Edit=D;
    TestTrue(TEXT("DamageMode cycles Light -> Realistic -> Off -> Light"),
        AdjustValue(Edit,ESettingId::DamageMode,1)&&Edit.DamageMode==ETourDamageMode::Realistic&&
        ValueText(Edit,ESettingId::DamageMode)==TEXT("Realistic")&&
        AdjustValue(Edit,ESettingId::DamageMode,1)&&Edit.DamageMode==ETourDamageMode::Off&&
        ValueText(Edit,ESettingId::DamageMode)==TEXT("Off")&&
        AdjustValue(Edit,ESettingId::DamageMode,1)&&Edit.DamageMode==ETourDamageMode::Light&&
        ValueText(Edit,ESettingId::DamageMode)==TEXT("Light (Auto-Repair)"));
    {
        FTourSettings AiSrc = D;
        AiSrc.DamageMode = ETourDamageMode::Realistic;
        TestEqual(TEXT("MakeAiParticipantSettings caps Realistic damage to Light"),
            MakeAiParticipantSettings(AiSrc).DamageMode, ETourDamageMode::Light);
        AiSrc.DamageMode = ETourDamageMode::Off;
        TestEqual(TEXT("MakeAiParticipantSettings preserves Off damage"),
            MakeAiParticipantSettings(AiSrc).DamageMode, ETourDamageMode::Off);
        AiSrc.DamageMode = ETourDamageMode::Light;
        TestEqual(TEXT("MakeAiParticipantSettings preserves Light damage"),
            MakeAiParticipantSettings(AiSrc).DamageMode, ETourDamageMode::Light);
    }
    Edit=D;
    TestTrue(TEXT("Camera choice cycles"),AdjustValue(Edit,ESettingId::CameraView,1)&&
        Edit.CameraView==ECameraView::Far);
    TestTrue(TEXT("CountersteerAssist cycles OFF -> WEAK -> STRONG -> OFF"),
        AdjustValue(Edit,ESettingId::CountersteerAssist,1)&&Edit.CountersteerAssist==ECountersteerAssist::Weak&&
        ValueText(Edit,ESettingId::CountersteerAssist)==TEXT("WEAK")&&
        AdjustValue(Edit,ESettingId::CountersteerAssist,1)&&Edit.CountersteerAssist==ECountersteerAssist::Strong&&
        ValueText(Edit,ESettingId::CountersteerAssist)==TEXT("STRONG")&&
        AdjustValue(Edit,ESettingId::CountersteerAssist,1)&&Edit.CountersteerAssist==ECountersteerAssist::Off&&
        ValueText(Edit,ESettingId::CountersteerAssist)==TEXT("OFF"));
    TestTrue(TEXT("PerfOverlay cycles Compact -> Detailed -> Off -> Compact"),
        AdjustValue(Edit,ESettingId::PerfOverlay,1)&&Edit.PerfOverlay==EPerfOverlayMode::Detailed&&
        AdjustValue(Edit,ESettingId::PerfOverlay,1)&&Edit.PerfOverlay==EPerfOverlayMode::Off&&
        AdjustValue(Edit,ESettingId::PerfOverlay,1)&&Edit.PerfOverlay==EPerfOverlayMode::Compact);
    TestTrue(TEXT("Upscaler cycles through TSR and DLSS modes including Performance"),
        AdjustValue(Edit,ESettingId::Upscaler,1)&&Edit.Upscaler==EUpscaler::TsrQuality&&
        AdjustValue(Edit,ESettingId::Upscaler,1)&&Edit.Upscaler==EUpscaler::TsrBalanced&&
        AdjustValue(Edit,ESettingId::Upscaler,1)&&Edit.Upscaler==EUpscaler::DlssQuality&&
        AdjustValue(Edit,ESettingId::Upscaler,1)&&Edit.Upscaler==EUpscaler::DlssBalanced&&
        AdjustValue(Edit,ESettingId::Upscaler,1)&&Edit.Upscaler==EUpscaler::DlssPerformance&&
        AdjustValue(Edit,ESettingId::Upscaler,1)&&Edit.Upscaler==EUpscaler::Native);
    TestTrue(TEXT("FrameGeneration enables Reflex automatically"),
        AdjustValue(Edit,ESettingId::FrameGeneration,1)&&Edit.FrameGeneration==2&&Edit.bReflex&&
        AdjustValue(Edit,ESettingId::FrameGeneration,1)&&Edit.FrameGeneration==3&&
        AdjustValue(Edit,ESettingId::FrameGeneration,1)&&Edit.FrameGeneration==4);
    TestTrue(TEXT("Turning Reflex off clears FrameGeneration"),
        AdjustValue(Edit,ESettingId::Reflex,-1)&&!Edit.bReflex&&Edit.FrameGeneration==0);
    TestTrue(TEXT("Resolution cycles"),AdjustValue(Edit,ESettingId::Resolution,1)&&
        Edit.Resolution==TEXT("1280x720"));
    TestTrue(TEXT("AI difficulty cycles Medium -> High -> Low -> Medium"),
        AdjustValue(Edit,ESettingId::AiDifficulty,1)&&Edit.AiDifficulty==EAIDifficulty::High&&
        AdjustValue(Edit,ESettingId::AiDifficulty,1)&&Edit.AiDifficulty==EAIDifficulty::Low&&
        AdjustValue(Edit,ESettingId::AiDifficulty,1)&&Edit.AiDifficulty==EAIDifficulty::Medium);
    TestTrue(TEXT("AI cap cycles from script default"),AdjustValue(Edit,ESettingId::AiSpeedCap,1)&&
        Edit.AiSpeedCapKph==100);
    Edit.AiSpeedCapKph=0;
    TestTrue(TEXT("AI cap wraps to 173"),AdjustValue(Edit,ESettingId::AiSpeedCap,-1)&&
        Edit.AiSpeedCapKph==173);
    Edit=D;
    for (int32 I=0;I<20;++I) AdjustValue(Edit,ESettingId::SteeringCurve,1);
    TestTrue(TEXT("Steering curve max 2.0"),FMath::IsNearlyEqual(Edit.SteeringCurve,2.0,1e-6));
    for (int32 I=0;I<40;++I) AdjustValue(Edit,ESettingId::SteeringCurve,-1);
    TestTrue(TEXT("Steering curve min 0.6"),FMath::IsNearlyEqual(Edit.SteeringCurve,.6,1e-6));

    // Menu state machine.
    Edit=D;
    Edit.TcLevel=.55;
    FTourSettingsMenu Menu;
    Menu.Open(Edit);
    TestTrue(TEXT("Menu opens on Assists & Physics"),Menu.bOpen&&Menu.Category==0&&Menu.Selection==0&&!Menu.bDirty);
    TestEqual(TEXT("Assists & Physics row count (full context)"),Menu.RowCount(),8);
    Menu.MoveSelection(99);
    TestEqual(TEXT("Selection clamps to last row"),Menu.Selection,7);
    // Dynamic context switch preserves selection or clamps cleanly when rows auto-hide.
    Menu.SetContext(FSettingsContext{false, false, false, ETourVehicleId::Su7Ultra});
    TestEqual(TEXT("SU7 context hides Gearbox -> 7 rows"),Menu.RowCount(),7);
    TestEqual(TEXT("Selection tracks DamageMode at row 6"),Menu.SelectedId(),ESettingId::DamageMode);
    Menu.SetContext(FSettingsContext{false, false, true, ETourVehicleId::Su7Ultra});
    TestEqual(TEXT("SU7 + Wheel hides Gearbox & Countersteer -> 6 rows"),Menu.RowCount(),6);
    TestEqual(TEXT("Selection tracks DamageMode at row 5"),Menu.SelectedId(),ESettingId::DamageMode);
    Menu.SetContext(FSettingsContext{true, true, false, ETourVehicleId::HuracanGt3});
    TestEqual(TEXT("Restored GT3 + Pad context -> 8 rows"),Menu.RowCount(),8);
    Menu.MoveSelection(-99);
    TestEqual(TEXT("Selection clamps to first row"),Menu.Selection,0);
    Menu.MoveCategory(1);
    TestTrue(TEXT("Driving & Camera category"),Menu.Category==1&&Menu.Selection==0);
    TestEqual(TEXT("Driving & Camera row count"),Menu.RowCount(),11);
    TestTrue(TEXT("Adjust selected driving camera marks dirty"),Menu.AdjustSelected(1)&&Menu.bDirty&&
        Menu.Draft.CameraView==ECameraView::Far);
    Menu.MoveCategory(1);
    TestTrue(TEXT("Display & DLSS category"),Menu.Category==2&&Menu.Selection==0);
    TestEqual(TEXT("Display & DLSS row count"),Menu.RowCount(),12);
    Menu.MoveCategory(3);
    TestTrue(TEXT("Bindings category"),Menu.Category==int32(ECategory::Bindings) && Menu.IsBindingsCategory() && Menu.IsReadOnly());
    TestEqual(TEXT("Bindings row count"),Menu.RowCount(),0);
    TestTrue(TEXT("Bindings defaults to Gamepad + Driving"),
        Menu.BindingsTab == TourBindings::EBindingViewTab::Gamepad &&
        Menu.BindingsContext == TourBindings::EBindingPadContext::Driving);
    Menu.ToggleBindingsTab();
    TestEqual(TEXT("ToggleBindingsTab switches to Keyboard"), Menu.BindingsTab, TourBindings::EBindingViewTab::Keyboard);
    Menu.ToggleBindingsTab();
    TestEqual(TEXT("ToggleBindingsTab switches back to Gamepad"), Menu.BindingsTab, TourBindings::EBindingViewTab::Gamepad);
    Menu.ToggleBindingsContext();
    TestEqual(TEXT("ToggleBindingsContext switches to Spectate"), Menu.BindingsContext, TourBindings::EBindingPadContext::Spectate);
    Menu.ToggleBindingsContext();
    TestEqual(TEXT("ToggleBindingsContext switches back to Driving"), Menu.BindingsContext, TourBindings::EBindingPadContext::Driving);
    TestTrue(TEXT("Bindings category only enables Back action"),
        !Menu.IsActionEnabled(ESettingsActionButton::ResetDefaults) &&
        !Menu.IsActionEnabled(ESettingsActionButton::ApplyAndSave) &&
        Menu.IsActionEnabled(ESettingsActionButton::Back));
    Menu.MoveCategory(1);
    TestTrue(TEXT("Credits category"),Menu.Category==int32(ECategory::Credits) && Menu.IsCreditsCategory() && Menu.IsReadOnly());
    TestEqual(TEXT("Credits row count"),Menu.RowCount(),0);
    Menu.MoveCategory(1);
    TestTrue(TEXT("Category wraps back to 0"),Menu.Category==0);
    // Item 199: Gamepad zone navigation (CategoryBar <-> Options <-> Actions) + auto-scroll window.
    TestTrue(TEXT("Passing Credits via MoveCategory stays in CategoryBar safely"),
        Menu.FocusZone == ESettingsFocusZone::CategoryBar);
    Menu.NavigateVertical(1);
    TestTrue(TEXT("Down from CategoryBar enters Options row 0"),
        Menu.FocusZone == ESettingsFocusZone::Options && Menu.Selection == 0);
    Menu.NavigateVertical(-1);
    TestTrue(TEXT("Up from row 0 enters CategoryBar"), Menu.FocusZone == ESettingsFocusZone::CategoryBar);
    Menu.MoveCategory(1);
    TestTrue(TEXT("MoveCategory in CategoryBar keeps CategoryBar focus"),
        Menu.FocusZone == ESettingsFocusZone::CategoryBar && Menu.Category == 1);
    Menu.NavigateVertical(1);
    TestTrue(TEXT("Down from CategoryBar enters Driving Options row 0"),
        Menu.FocusZone == ESettingsFocusZone::Options && Menu.Selection == 0);
    for (int32 R = 0; R < Menu.RowCount(); ++R) Menu.NavigateVertical(1);
    TestTrue(TEXT("Down past last row enters Actions on ApplyAndSave when dirty"),
        Menu.FocusZone == ESettingsFocusZone::Actions && Menu.ActionButton == ESettingsActionButton::ApplyAndSave);
    Menu.MoveActionButton(1);
    TestEqual(TEXT("Actions right -> Back"), Menu.ActionButton, ESettingsActionButton::Back);
    Menu.MoveActionButton(1);
    TestEqual(TEXT("Actions right wraps -> ResetDefaults"), Menu.ActionButton, ESettingsActionButton::ResetDefaults);
    Menu.bDirty = false;
    Menu.EnsureValidFocusZone();
    Menu.MoveActionButton(1);
    TestEqual(TEXT("Clean Actions skips disabled ApplyAndSave to Back"), Menu.ActionButton, ESettingsActionButton::Back);
    Menu.MoveCategory(int32(ECategory::Credits) - Menu.Category);
    TestTrue(TEXT("Credits category only enables Back action"),
        !Menu.IsActionEnabled(ESettingsActionButton::ResetDefaults) &&
        !Menu.IsActionEnabled(ESettingsActionButton::ApplyAndSave) &&
        Menu.IsActionEnabled(ESettingsActionButton::Back));
    Menu.MoveCategory(-Menu.Category);
    Menu.ResetDefaults();
    TestTrue(TEXT("ResetDefaults stages factory defaults and marks dirty"),Menu.Draft.Equals(D)&&Menu.bDirty);
    Menu.Close();
    TestTrue(TEXT("Close clears menu"),!Menu.bOpen&&!Menu.bDirty);

    // Persistence round-trip and deterministic output.
    FTourSettings Custom;
    Custom.Language=ETourLanguage::SimplifiedChinese;
    Custom.PhysicsMode=EPhysicsMode::Compat;
    Custom.BrakeMode=TEXT("wet");
    Custom.SetBrakingAid(EBrakingAid::AutoBrake);
    Custom.GripScale=.75;
    Custom.DamageMode=ETourDamageMode::Realistic;
    Custom.bAbs=false;
    Custom.AbsMode=TEXT("off");
    Custom.bEbd=false;
    Custom.TcLevel=.55; Custom.Tc2Level=.65; Custom.EscLevel=.80; Custom.bEscOverridden=true;
    Custom.CountersteerAssist=ECountersteerAssist::Strong; Custom.VectorLevel=.50; Custom.bLaunchControl=false;
    Custom.bManualShiftMode=true;
    Custom.AiDifficulty=EAIDifficulty::High; Custom.AiSpeedCapKph=130;
    Custom.CameraView=ECameraView::Hood; Custom.FovOffsetDeg=6.; Custom.HeightOffsetCm=-15.;
    Custom.SetHudProfile(EHudProfile::Minimal); Custom.bShowProximityRadar=false; Custom.StandingsGapMode=1; Custom.bSpectateBroadcastHud=false; Custom.MfdPinnedPage=2; Custom.PerfOverlay=EPerfOverlayMode::Detailed;
    Custom.WindowMode=ETourWindowMode::Windowed; Custom.Resolution=TEXT("1600x900");
    Custom.bVSync=true; Custom.FpsCap=60; Custom.Quality=EQualityPreset::High;
    Custom.bReflections=false; Custom.bClouds=false;
    Custom.Upscaler=EUpscaler::DlssPerformance; Custom.bReflex=true;
    Custom.bRayReconstruction=true; Custom.FrameGeneration=3;
    Custom.MasterVolume=.5; Custom.EngineVolume=.7; Custom.RivalVolume=.85; Custom.TireVolume=.4; Custom.WindVolume=.6; Custom.MenuMusicVolume=.75;
    Custom.SteeringSensitivity=1.2; Custom.SteeringCurve=1.5; Custom.SteeringDeadzone=.05; Custom.BrakeGamma=1.55;
    Custom.bGamepadHaptics=false; Custom.FfbGain=1.25; Custom.FfbDamping=.35; Custom.FfbRoadDetail=1.25; Custom.bFfbInvert=true; Custom.WheelRotationDeg=900;
    Custom.SelectedTrack=TEXT("spa-francorchamps-gp");
    const FString Dir=FPaths::ProjectSavedDir()/TEXT("Settings/Tests");
    IFileManager::Get().MakeDirectory(*Dir,true);
    const FString Path=Dir/TEXT("UserSettingsTest.ini");
    IFileManager::Get().Delete(*Path,false,true,true);
    FString Error;
    TestTrue(TEXT("Save custom settings"),SaveToFile(Custom,Path,&Error));
    FString Content;
    TestTrue(TEXT("Saved settings file readable"),FFileHelper::LoadFileToString(Content,*Path));
    TestTrue(TEXT("File has discrete assist sections and keys"),
        Content.Contains(TEXT("[Interface]"))&&Content.Contains(TEXT("Language=zh-CN"))&&
        Content.Contains(TEXT("[Physics]"))&&Content.Contains(TEXT("DamageMode=realistic"))&&
        Content.Contains(TEXT("[Brakes]"))&&Content.Contains(TEXT("AbsMode=off"))&&Content.Contains(TEXT("BrakingAid=auto_brake"))&&
        Content.Contains(TEXT("[Assists]"))&&Content.Contains(TEXT("TC=medium"))&&Content.Contains(TEXT("ESC=strong"))&&
        Content.Contains(TEXT("CountersteerAssist=strong"))&&
        Content.Contains(TEXT("[Driving]"))&&Content.Contains(TEXT("ManualShift=1")));
    TestTrue(TEXT("File has display/upscaling/audio/controls/session sections"),
        Content.Contains(TEXT("[Display]"))&&
        Content.Contains(TEXT("PerfOverlay=detailed"))&&
        Content.Contains(TEXT("[Upscaling]"))&&Content.Contains(TEXT("Mode=dlss_performance"))&&
        Content.Contains(TEXT("FrameGeneration=3"))&&
        Content.Contains(TEXT("[Audio]"))&&Content.Contains(TEXT("Rivals=0.8500"))&&Content.Contains(TEXT("[Controls]"))&&
        Content.Contains(TEXT("BrakeGamma=1.5500"))&&
        Content.Contains(TEXT("FfbRoadDetail=1.2500"))&&
        Content.Contains(TEXT("[Session]"))&&Content.Contains(TEXT("Track=spa-francorchamps-gp")));
    FTourSettings Loaded=D;
    TestTrue(TEXT("Load custom settings"),LoadFromFile(Loaded,Path,&Error));
    // Cut engineering/vehicle-native knobs stay at calibrated defaults on INI load (CLI still overrides).
    FTourSettings ExpectedLoaded=Custom;
    ExpectedLoaded.PhysicsMode=EPhysicsMode::Overhaul;
    ExpectedLoaded.BrakeMode=TEXT("race");
    ExpectedLoaded.GripScale=1.0;
    ExpectedLoaded.bEbd=true;
    ExpectedLoaded.VectorLevel=0.30;
    ExpectedLoaded.bLaunchControl=true;
    TestTrue(TEXT("Round-trip equals custom user settings"),Loaded.Equals(ExpectedLoaded));
    FString Content2;
    TestTrue(TEXT("Re-save settings"),SaveToFile(Loaded,Path,&Error));
    TestTrue(TEXT("Saved file readable again"),FFileHelper::LoadFileToString(Content2,*Path));
    TestTrue(TEXT("Deterministic serialisation"),Content2==Content);

    // Legacy UserSettings.ini migration (old float TC/ESC sliders, weak ABS, Assist+CornerAdvice, retired keys).
    const FString LegacyPath=Dir/TEXT("LegacySettingsMigrationTest.ini");
    FFileHelper::SaveStringToFile(
        FString(TEXT("[Physics]\r\nGripScale=0.7500\r\n[Brakes]\r\nAssist=1\r\nABS=1\r\nAbsMode=weak\r\nEBD=0\r\n[Assists]\r\nTC=0.6000\r\nTC2=0.9000\r\nESC=0.6500\r\nVector=0.1000\r\nLaunch=0\r\n[Driving]\r\nCornerAdvice=1\r\nManualShift=1\r\n")),
        *LegacyPath,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    FTourSettings Migrated=D;
    FString MigrateErr;
    TestTrue(TEXT("Legacy INI loads cleanly without warnings"),LoadFromFile(Migrated,LegacyPath,&MigrateErr)&&MigrateErr.IsEmpty());
    TestTrue(TEXT("Legacy INI migrates weak ABS -> competition, float TC 0.60 -> Medium 0.55/0.65, float ESC 0.65 -> Strong 0.80, Assist+Advice -> AutoBrake, retired keys -> defaults"),
        Migrated.bAbs && Migrated.AbsMode==TEXT("competition") &&
        Migrated.GetTcTier()==ETcLevel::Medium && FMath::IsNearlyEqual(Migrated.TcLevel,0.55,1e-6) &&
        FMath::IsNearlyEqual(Migrated.Tc2Level,0.65,1e-6) &&
        Migrated.GetEspTier()==EEspLevel::Strong && FMath::IsNearlyEqual(Migrated.EscLevel,0.80,1e-6) && Migrated.bEscOverridden &&
        Migrated.GetBrakingAid()==EBrakingAid::AutoBrake && Migrated.bBrakeAssist && Migrated.bCornerAdvice &&
        Migrated.bManualShiftMode &&
        FMath::IsNearlyEqual(Migrated.GripScale,1.0,1e-6) && Migrated.bEbd &&
        FMath::IsNearlyEqual(Migrated.VectorLevel,0.30,1e-6) && Migrated.bLaunchControl);
    // Legacy untouched default ESC=0.3500 preserves GT3 0% default (bEscOverridden=false); Assist=0 + CornerAdvice=0 -> Off.
    FFileHelper::SaveStringToFile(
        FString(TEXT("[Brakes]\r\nAssist=0\r\nABS=0\r\n[Assists]\r\nTC=0.2500\r\nESC=0.3500\r\n[Driving]\r\nCornerAdvice=0\r\n")),
        *LegacyPath,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    FTourSettings MigratedDef=D;
    TestTrue(TEXT("Legacy default INI loads cleanly"),LoadFromFile(MigratedDef,LegacyPath,&MigrateErr)&&MigrateErr.IsEmpty());
    TestTrue(TEXT("Legacy ESC=0.35 keeps bEscOverridden=false, ABS=0 -> off, Assist=0+CornerAdvice=0 -> BrakingAid::Off"),
        !MigratedDef.bAbs && MigratedDef.AbsMode==TEXT("off") &&
        MigratedDef.GetTcTier()==ETcLevel::Low && !MigratedDef.bEscOverridden &&
        FMath::IsNearlyEqual(MigratedDef.EscLevel,0.35,1e-6) &&
        MigratedDef.GetBrakingAid()==EBrakingAid::Off);
    IFileManager::Get().Delete(*LegacyPath,false,true,true);

    // Missing file keeps fallback and returns false; malformed/invalid lines are ignored or clamped.
    const FString Missing=Dir/TEXT("DoesNotExist.ini");
    IFileManager::Get().Delete(*Missing,false,true,true);
    FTourSettings Fallback=Custom;
    TestFalse(TEXT("Missing file returns false"),LoadFromFile(Fallback,Missing,&Error));
    TestTrue(TEXT("Missing file leaves fallback"),Fallback.Equals(Custom));
    const FString BadPath=Dir/TEXT("BadSettingsTest.ini");
    FFileHelper::SaveStringToFile(
        FString(TEXT("; comment\r\n[Physics]\r\nMode=bogus\r\nGripScale=2.5\r\nUnknown=1\r\n[Brakes]\r\nMode=weird\r\nABS=0\r\n[Audio]\r\nMaster=abc\r\nEngine=0.25\r\n[Display]\r\nPerfOverlay=bogus\r\nFpsCap=17\r\nResolution=999x999\r\nmalformed line\r\n")),
        *BadPath,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    FTourSettings Bad=D;
    TestTrue(TEXT("Malformed file still loads"),LoadFromFile(Bad,BadPath,&Error));
    TestTrue(TEXT("Invalid physics keeps default"),Bad.PhysicsMode==EPhysicsMode::Overhaul);
    TestTrue(TEXT("Retired grip keeps calibrated 1.0 default"),FMath::IsNearlyEqual(Bad.GripScale,1.));
    TestTrue(TEXT("Invalid brake mode falls back to race"),Bad.BrakeMode==TEXT("race"));
    TestFalse(TEXT("Legacy ABS=0 key still disables ABS cleanly"),Bad.bAbs);
    TestTrue(TEXT("Invalid audio keeps default"),FMath::IsNearlyEqual(Bad.MasterVolume,1.));
    TestTrue(TEXT("Valid engine volume applied"),FMath::IsNearlyEqual(Bad.EngineVolume,.25));
    TestTrue(TEXT("Invalid PerfOverlay keeps Compact default"),Bad.PerfOverlay==EPerfOverlayMode::Compact);
    TestTrue(TEXT("Invalid fps resolves to 120"),Bad.FpsCap==120);
    TestTrue(TEXT("Invalid resolution resolves to default"),Bad.Resolution==TEXT("default"));
    IFileManager::Get().Delete(*Path,false,true,true);
    IFileManager::Get().Delete(*BadPath,false,true,true);

    // Validation clamps every range and normalises enum/choice fields.
    FTourSettings Bad2;
    Bad2.Language=static_cast<ETourLanguage>(99);
    Bad2.BrakeMode=TEXT("nope");
    Bad2.GripScale=-2.; Bad2.TcLevel=9.; Bad2.EscLevel=-1.; Bad2.VectorLevel=2.;
    Bad2.FovOffsetDeg=100.; Bad2.HeightOffsetCm=-999.;
    Bad2.MasterVolume=2.; Bad2.EngineVolume=-1.; Bad2.RivalVolume=2.5; Bad2.TireVolume=3.; Bad2.WindVolume=-2.; Bad2.MenuMusicVolume=4.;
    Bad2.SteeringSensitivity=9.; Bad2.SteeringCurve=.1; Bad2.SteeringDeadzone=.9; Bad2.BrakeGamma=9.0;
    Bad2.FfbGain=5.; Bad2.FfbDamping=-1.; Bad2.FfbRoadDetail=5.; Bad2.WheelRotationDeg=450;
    Bad2.DamageMode=static_cast<ETourDamageMode>(99);
    Bad2.Resolution=TEXT("Bogus"); Bad2.FpsCap=17; Bad2.AiSpeedCapKph=20;
    Bad2.AiDifficulty=static_cast<EAIDifficulty>(99);
    Bad2.CountersteerAssist=static_cast<ECountersteerAssist>(99);
    Bad2.PhysicsMode=static_cast<EPhysicsMode>(99);
    Bad2.CameraView=static_cast<ECameraView>(99);
    Bad2.PerfOverlay=static_cast<EPerfOverlayMode>(99);
    Bad2.WindowMode=static_cast<ETourWindowMode>(99);
    Bad2.Quality=static_cast<EQualityPreset>(99);
    Bad2.Upscaler=static_cast<EUpscaler>(99);
    Bad2.FrameGeneration=7;
    Bad2.SelectedTrack=TEXT("unknown-circuit");
    Validate(Bad2);
    TestTrue(TEXT("Validate normalises all fields"),
        Bad2.Language==ETourLanguage::English&&
        Bad2.BrakeMode==TEXT("race")&&FMath::IsNearlyEqual(Bad2.GripScale,.6)&&
        FMath::IsNearlyEqual(Bad2.TcLevel,1.)&&FMath::IsNearlyEqual(Bad2.EscLevel,0.)&&
        FMath::IsNearlyEqual(Bad2.VectorLevel,1.)&&FMath::IsNearlyEqual(Bad2.FovOffsetDeg,18.)&&
        FMath::IsNearlyEqual(Bad2.HeightOffsetCm,-30.)&&FMath::IsNearlyEqual(Bad2.MasterVolume,1.)&&
        FMath::IsNearlyEqual(Bad2.EngineVolume,0.)&&FMath::IsNearlyEqual(Bad2.RivalVolume,1.)&&
        FMath::IsNearlyEqual(Bad2.TireVolume,1.)&&
        FMath::IsNearlyEqual(Bad2.WindVolume,0.)&&FMath::IsNearlyEqual(Bad2.MenuMusicVolume,1.)&&FMath::IsNearlyEqual(Bad2.SteeringSensitivity,1.5)&&
        FMath::IsNearlyEqual(Bad2.SteeringCurve,.6)&&FMath::IsNearlyEqual(Bad2.SteeringDeadzone,.3)&&
        FMath::IsNearlyEqual(Bad2.BrakeGamma,2.2)&&
        FMath::IsNearlyEqual(Bad2.FfbGain,1.5)&&FMath::IsNearlyEqual(Bad2.FfbDamping,0.)&&
        FMath::IsNearlyEqual(Bad2.FfbRoadDetail,1.5)&&Bad2.DamageMode==ETourDamageMode::Light&&
        Bad2.WheelRotationDeg==540&&
        Bad2.Resolution==TEXT("default")&&Bad2.FpsCap==120&&Bad2.AiSpeedCapKph==100&&
        Bad2.AiDifficulty==EAIDifficulty::Medium&&
        Bad2.CountersteerAssist==ECountersteerAssist::Off&&
        Bad2.PhysicsMode==EPhysicsMode::Overhaul&&Bad2.CameraView==ECameraView::Close&&
        Bad2.PerfOverlay==EPerfOverlayMode::Compact&&
        Bad2.WindowMode==ETourWindowMode::Default&&Bad2.Quality==EQualityPreset::EngineDefault&&
        Bad2.Upscaler==EUpscaler::Native&&Bad2.FrameGeneration==0&&
        Bad2.SelectedTrack==TEXT("silverstone-2024-gp"));
    TestTrue(TEXT("Retired/unknown brake mode normalizes to race"),NormalizeBrakeMode(TEXT("road"),true)==TEXT("race")&&
        NormalizeBrakeMode(TEXT("weird"),false)==TEXT("race")&&NormalizeBrakeMode(TEXT("wet"),false)==TEXT("wet"));

    // Command-line parsing and precedence over saved settings.
    FTourSettings Saved=D;
    Saved.PhysicsMode=EPhysicsMode::Overhaul;
    Saved.BrakeMode=TEXT("race");
    Saved.bBrakeAssist=false;
    Saved.GripScale=1.;
    Saved.TcLevel=.55; Saved.EscLevel=.45; Saved.VectorLevel=.40; Saved.bLaunchControl=false;
    Saved.bCornerAdvice=true; Saved.AiSpeedCapKph=0;
    Saved.WindowMode=ETourWindowMode::Windowed; Saved.Resolution=TEXT("1920x1080");
    Saved.FpsCap=60; Saved.bVSync=true; Saved.Quality=EQualityPreset::High;
    Saved.bReflections=false; Saved.bClouds=false;
    Saved.MasterVolume=.5; Saved.EngineVolume=.6; Saved.RivalVolume=.8; Saved.TireVolume=.7; Saved.WindVolume=.8;
    Saved.SteeringSensitivity=1.2;

    const FCliOverrides Cli=ParseCommandLine(TEXT(
        "-TourPhysicsCompat -TourBrakeMode=road -TourBrakeAssist -TourGripScale=0.75 "
        "-TourAIDifficulty=High -TourCap=130 -TourNoCue -windowed -ResX=1600 -ResY=900"));
    TestTrue(TEXT("CLI flags parsed"),
        Cli.PhysicsMode.IsSet()&&Cli.PhysicsMode.GetValue()==EPhysicsMode::Compat&&
        Cli.BrakeMode.IsSet()&&Cli.BrakeMode.GetValue()==TEXT("race")&&
        Cli.BrakeAssist.IsSet()&&Cli.BrakeAssist.GetValue()&&
        Cli.GripScale.IsSet()&&FMath::IsNearlyEqual(Cli.GripScale.GetValue(),.75)&&
        Cli.AiDifficulty.IsSet()&&Cli.AiDifficulty.GetValue()==EAIDifficulty::High&&
        Cli.AiSpeedCap.IsSet()&&Cli.AiSpeedCap.GetValue()==130&&
        Cli.CornerAdvice.IsSet()&&!Cli.CornerAdvice.GetValue()&&
        Cli.bDisplayCliOverride&&!Cli.bIgnoreUserSettings);
    TestTrue(TEXT("CLI has override list"),Cli.ActiveOverrides.Num()>=7);
    TestFalse(TEXT("Launcher -fullscreen alone does not override saved display"),ParseCommandLine(TEXT("-game -fullscreen")).bDisplayCliOverride);
    FTourSettings Resolved=Resolve(D,Saved,Cli);
    TestTrue(TEXT("CLI overrides physics/brake/assist/grip/AI/cue"),
        Resolved.PhysicsMode==EPhysicsMode::Compat&&Resolved.BrakeMode==TEXT("race")&&
        Resolved.bBrakeAssist&&FMath::IsNearlyEqual(Resolved.GripScale,.75)&&
        Resolved.AiDifficulty==EAIDifficulty::High&&Resolved.AiSpeedCapKph==130&&!Resolved.bCornerAdvice);
    TestTrue(TEXT("Display CLI override resets saved window/resolution"),
        Resolved.WindowMode==ETourWindowMode::Default&&Resolved.Resolution==TEXT("default"));
    TestTrue(TEXT("Unrelated saved settings survive CLI"),
        FMath::IsNearlyEqual(Resolved.TcLevel,.55)&&!Resolved.bLaunchControl&&
        Resolved.FpsCap==60&&FMath::IsNearlyEqual(Resolved.MasterVolume,.5)&&
        FMath::IsNearlyEqual(Resolved.SteeringSensitivity,1.2));

    const FCliOverrides CliMode=ParseCommandLine(TEXT(
        "-TourPhysicsMode=active -TourBrakeMode=WET -TourBrakeAssist=0 -TourNoBrakeAssist -TourGripScale=0.2 -TourCap=999"));
    TestTrue(TEXT("Physics mode active override and clamps"),
        CliMode.PhysicsMode.IsSet()&&CliMode.PhysicsMode.GetValue()==EPhysicsMode::Overhaul&&
        CliMode.BrakeMode.GetValue()==TEXT("wet")&&CliMode.BrakeAssist.IsSet()&&!CliMode.BrakeAssist.GetValue()&&
        FMath::IsNearlyEqual(CliMode.GripScale.GetValue(),.60)&&CliMode.AiSpeedCap.GetValue()==173);
    // Contradictory compat flag wins for rollback safety.
    const FCliOverrides CliCompat=ParseCommandLine(TEXT("-TourPhysicsMode=active -TourPhysicsCompat"));
    TestTrue(TEXT("TourPhysicsCompat wins over mode"),CliCompat.PhysicsMode.GetValue()==EPhysicsMode::Compat);

    // Step 3 assist CLI flags and settings-key aliases.
    const FCliOverrides CliAssist=ParseCommandLine(TEXT(
        "-TourDriveMode=wet -TourABS=weak -TourEBD=0 -TourEbdPerWheel=0 "
        "-TourTC=0.45 -TourESC=0.60 -TourVector=0.20 -TourLaunch=0 -TourLaunchMode=pro "
        "-TourWetness=0.8 -TourWheelDynamics=0 -TourWheelSensor=0"));
    TestTrue(TEXT("Step 3 CLI assist flags parsed"),
        CliAssist.AssistPreset.IsSet()&&CliAssist.AssistPreset.GetValue()==TEXT("wet")&&
        CliAssist.Abs.IsSet()&&CliAssist.Abs.GetValue()&&
        CliAssist.AbsMode.IsSet()&&CliAssist.AbsMode.GetValue()==TEXT("weak")&&
        CliAssist.Ebd.IsSet()&&!CliAssist.Ebd.GetValue()&&
        CliAssist.EbdPerWheel.IsSet()&&!CliAssist.EbdPerWheel.GetValue()&&
        CliAssist.TcLevel.IsSet()&&FMath::IsNearlyEqual(CliAssist.TcLevel.GetValue(),.45)&&
        CliAssist.EscLevel.IsSet()&&FMath::IsNearlyEqual(CliAssist.EscLevel.GetValue(),.60)&&
        CliAssist.VectorLevel.IsSet()&&FMath::IsNearlyEqual(CliAssist.VectorLevel.GetValue(),.20)&&
        CliAssist.LaunchControl.IsSet()&&!CliAssist.LaunchControl.GetValue()&&
        CliAssist.LaunchMode.IsSet()&&CliAssist.LaunchMode.GetValue()==2&&
        CliAssist.Wetness.IsSet()&&FMath::IsNearlyEqual(CliAssist.Wetness.GetValue(),.8)&&
        CliAssist.WheelDynamics.IsSet()&&!CliAssist.WheelDynamics.GetValue()&&
        CliAssist.WheelSensor.IsSet()&&!CliAssist.WheelSensor.GetValue());
    const FTourSettings AssistResolved=Resolve(D,Saved,CliAssist);
    TestTrue(TEXT("Step 3 CLI overrides saved assists"),
        AssistResolved.bAbs&&!AssistResolved.bEbd&&
        FMath::IsNearlyEqual(AssistResolved.TcLevel,.45)&&
        FMath::IsNearlyEqual(AssistResolved.EscLevel,.60)&&
        FMath::IsNearlyEqual(AssistResolved.VectorLevel,.20)&&
        !AssistResolved.bLaunchControl);
    const FCliOverrides CliAlias=ParseCommandLine(TEXT(
        "-TourAssistPreset=sport ABS=0 EBD=1 TC=0.10 ESC=0.15 Vector=0.35 Launch=1"));
    const FTourSettings AliasResolved=Resolve(D,Saved,CliAlias);
    TestTrue(TEXT("Step 3 settings-key aliases parsed and resolved"),
        !AliasResolved.bAbs&&AliasResolved.bEbd&&
        FMath::IsNearlyEqual(AliasResolved.TcLevel,.10)&&
        FMath::IsNearlyEqual(AliasResolved.EscLevel,.15)&&
        FMath::IsNearlyEqual(AliasResolved.VectorLevel,.35)&&
        AliasResolved.bLaunchControl);
    const FCliOverrides CliPresetOnly=ParseCommandLine(TEXT("-TourDriveMode=off"));
    const FTourSettings PresetResolved=Resolve(D,Saved,CliPresetOnly);
    TestTrue(TEXT("DriveMode=off zeroes assists in resolved settings"),
        FMath::IsNearlyZero(PresetResolved.TcLevel)&&FMath::IsNearlyZero(PresetResolved.EscLevel)&&
        FMath::IsNearlyZero(PresetResolved.VectorLevel)&&!PresetResolved.bLaunchControl);
    // Upscaling CLI backdoor override precedence & capability probing.
    {
        FTourSettings SavedUpscale = D;
        SavedUpscale.Upscaler = EUpscaler::DlssQuality;
        SavedUpscale.bReflex = true;
        SavedUpscale.bRayReconstruction = true;
        SavedUpscale.FrameGeneration = 2;

        const FCliOverrides UpscaleCli = ParseCommandLine(TEXT("-TourUpscaler=DLSSPerformance -TourRR=0 -TourFG=4"));
        const FTourSettings UpscaleResolved = Resolve(D, SavedUpscale, UpscaleCli);
        TestTrue(TEXT("CLI upscaling backdoor overrides saved upscaling"),
            UpscaleResolved.Upscaler == EUpscaler::DlssPerformance &&
            !UpscaleResolved.bRayReconstruction && UpscaleResolved.bReflex &&
            UpscaleResolved.FrameGeneration == 4);

        const FCliOverrides ReflexOffCli = ParseCommandLine(TEXT("-TourReflex=0"));
        const FTourSettings ReflexOffResolved = Resolve(D, SavedUpscale, ReflexOffCli);
        TestTrue(TEXT("CLI -TourReflex=0 clears saved FrameGeneration"),
            !ReflexOffResolved.bReflex && ReflexOffResolved.FrameGeneration == 0);

        const FCliOverrides SmokeCli = ParseCommandLine(TEXT("-TourSmoke -TourUpscaler=TSRBalanced"));
        const FTourSettings SmokeResolved = Resolve(D, SavedUpscale, SmokeCli);
        TestTrue(TEXT("Automated run ignores saved upscaling but honors explicit CLI override"),
            SmokeResolved.Upscaler == EUpscaler::TsrBalanced &&
            !SmokeResolved.bRayReconstruction && !SmokeResolved.bReflex &&
            SmokeResolved.FrameGeneration == 0);

        // PerfOverlay CLI overrides (-TourPerfOverlay=off|compact|detailed and -TourNoPerfOverlay).
        const FCliOverrides PerfDetailedCli = ParseCommandLine(TEXT("-TourPerfOverlay=DETAILED"));
        TestTrue(TEXT("CLI -TourPerfOverlay=DETAILED overrides saved"),
            Resolve(D, SavedUpscale, PerfDetailedCli).PerfOverlay == EPerfOverlayMode::Detailed);
        const FCliOverrides PerfOffCli = ParseCommandLine(TEXT("-TourNoPerfOverlay"));
        TestTrue(TEXT("CLI -TourNoPerfOverlay sets Off"),
            Resolve(D, SavedUpscale, PerfOffCli).PerfOverlay == EPerfOverlayMode::Off);

        // Circuit CLI override priority (-TourTrack= > -Track= > saved UserSettings.ini).
        FTourSettings SavedSpa = D;
        SavedSpa.SelectedTrack = TEXT("spa-francorchamps-gp");
        TestEqual(TEXT("Saved Spa survives when no CLI track flag"),
            Resolve(D, SavedSpa, ParseCommandLine(TEXT(""))).SelectedTrack, FString(TEXT("spa-francorchamps-gp")));
        TestEqual(TEXT("CLI -Track=Silverstone overrides saved Spa"),
            Resolve(D, SavedSpa, ParseCommandLine(TEXT("-Track=Silverstone"))).SelectedTrack, FString(TEXT("silverstone-2024-gp")));
        TestEqual(TEXT("CLI -Track=Spa overrides default Silverstone"),
            Resolve(D, D, ParseCommandLine(TEXT("-Track=Spa"))).SelectedTrack, FString(TEXT("spa-francorchamps-gp")));
        TestEqual(TEXT("CLI -TourTrack=Spa takes precedence over -Track=Silverstone"),
            Resolve(D, D, ParseCommandLine(TEXT("-Track=Silverstone -TourTrack=Spa"))).SelectedTrack, FString(TEXT("spa-francorchamps-gp")));

        // Capability probing must never crash in headless/nullrhi mode and returns clear reasons.
        FString Reason;
        const FUpscalingCapabilities LiveCaps = QueryUpscalingCapabilities();
        TestTrue(TEXT("Live capability probe populates reason when unavailable"),
            LiveCaps.bDlssAvailable || !LiveCaps.DlssUnavailableReason.IsEmpty());
        TestTrue(TEXT("TSR modes always available"), IsUpscalerModeAvailable(EUpscaler::Native) &&
            IsUpscalerModeAvailable(EUpscaler::TsrQuality) && IsUpscalerModeAvailable(EUpscaler::TsrBalanced));
        TestTrue(TEXT("FG Off always available"), IsFGMultiplierAvailable(0));
        (void)IsDLSSAvailable(&Reason);
        (void)IsRRAvailable(&Reason);
        (void)IsFGAvailable(&Reason);
        (void)IsReflexAvailable(&Reason);

        // Pure UI availability rules against synthetic full-RTX and TSR-only capability profiles.
        FUpscalingCapabilities RtxCaps;
        RtxCaps.bNvidiaPluginsCompiled = true;
        RtxCaps.bDlssAvailable = RtxCaps.bDlssQualitySupported = RtxCaps.bDlssBalancedSupported = RtxCaps.bDlssPerformanceSupported = true;
        RtxCaps.bRayReconstructionAvailable = true;
        RtxCaps.bReflexAvailable = true;
        RtxCaps.bFrameGenerationAvailable = RtxCaps.bFg2xSupported = RtxCaps.bFg3xSupported = RtxCaps.bFg4xSupported = true;
        RtxCaps.bRealTimePresent = true;

        FTourSettings Draft = D;
        TestFalse(TEXT("RR gated when upscaler is Native TSR"),
            IsSettingAvailable(ESettingId::RayReconstruction, Draft, RtxCaps, &Reason) || Reason.IsEmpty());
        Draft.Upscaler = EUpscaler::DlssQuality;
        TestTrue(TEXT("RR available when upscaler is DLSS Quality on RTX"),
            IsSettingAvailable(ESettingId::RayReconstruction, Draft, RtxCaps, &Reason) && Reason.IsEmpty());
        TestTrue(TEXT("FG and Reflex available on RTX"),
            IsSettingAvailable(ESettingId::Reflex, Draft, RtxCaps) &&
            IsSettingAvailable(ESettingId::FrameGeneration, Draft, RtxCaps));

        FUpscalingCapabilities TsrOnlyCaps;
        TsrOnlyCaps.DlssUnavailableReason = TEXT("Requires an NVIDIA RTX GPU");
        TsrOnlyCaps.RayReconstructionUnavailableReason = TEXT("Requires an NVIDIA RTX GPU");
        TsrOnlyCaps.ReflexUnavailableReason = TEXT("Requires an NVIDIA RTX GPU");
        TsrOnlyCaps.FrameGenerationUnavailableReason = TEXT("Requires an NVIDIA RTX GPU");
        TestFalse(TEXT("DLSS Quality reports unavailable on TSR-only profile"),
            IsSettingAvailable(ESettingId::Upscaler, Draft, TsrOnlyCaps, &Reason) || Reason.IsEmpty());
        Draft.Upscaler = EUpscaler::TsrQuality;
        TestTrue(TEXT("TSR Quality remains available on TSR-only profile"),
            IsSettingAvailable(ESettingId::Upscaler, Draft, TsrOnlyCaps));
        TestFalse(TEXT("FG unavailable on TSR-only profile with reason"),
            IsSettingAvailable(ESettingId::FrameGeneration, Draft, TsrOnlyCaps, &Reason) || Reason.IsEmpty());

        // Runtime ApplyUpscaling must gracefully fall back to TSR without crashing in nullrhi/editor tests.
        const FUpscalingApplyResult DlssAttempt = FTourLookDev::ApplyUpscaling({EUpscaler::DlssPerformance, true, true, 4}, true);
        TestTrue(TEXT("ApplyUpscaling returns finite scale and non-empty status"),
            FMath::IsFinite(DlssAttempt.AppliedScreenPercentage) &&
            DlssAttempt.AppliedScreenPercentage >= 50.f && DlssAttempt.AppliedScreenPercentage <= 100.f &&
            !DlssAttempt.StatusMessage.IsEmpty());
        const FUpscalingApplyResult TsrAttempt = FTourLookDev::ApplyUpscaling({EUpscaler::TsrBalanced, false, false, 0}, true);
        TestTrue(TEXT("ApplyUpscaling TSR Balanced resolves to 67%"),
            TsrAttempt.AppliedMode == EUpscaler::TsrBalanced &&
            FMath::IsNearlyEqual(TsrAttempt.AppliedScreenPercentage, 67.f, 0.1f));
    }

    // Compat ignores CLI assist overrides in Resolve.
    const FCliOverrides CliCompatAssist=ParseCommandLine(TEXT("-TourPhysicsCompat -TourTC=0.9 -TourABS=0"));
    const FTourSettings CompatAssistResolved=Resolve(D,Saved,CliCompatAssist);
    TestTrue(TEXT("Compat ignores CLI assist overrides in Resolve"),
        CompatAssistResolved.PhysicsMode==EPhysicsMode::Compat&&
        FMath::IsNearlyEqual(CompatAssistResolved.TcLevel,Saved.TcLevel)&&
        CompatAssistResolved.bAbs==Saved.bAbs);

    // Automated test/benchmark sessions ignore saved settings but keep explicit overrides.
    const FCliOverrides SavedCalc=ParseCommandLine(TEXT("-TourSmoke -UseFixedTimeStep -FPS=120 -TourPhysicsCompat"));
    TestTrue(TEXT("Test mode ignores saved file"),SavedCalc.bIgnoreUserSettings);
    FTourSettings TestResolved=Resolve(D,Saved,SavedCalc);
    TestTrue(TEXT("Test mode uses defaults plus explicit compat"),
        TestResolved.PhysicsMode==EPhysicsMode::Compat&&TestResolved.BrakeMode==TEXT("race")&&
        FMath::IsNearlyEqual(TestResolved.TcLevel,.25)&&TestResolved.FpsCap==120&&
        FMath::IsNearlyEqual(TestResolved.MasterVolume,1.));
    TestFalse(TEXT("TourUseUserSettings forces load"),ParseCommandLine(TEXT("-TourSmoke -TourUseUserSettings")).bIgnoreUserSettings);
    TestFalse(TEXT("TourSettingsFile forces load"),ParseCommandLine(TEXT("-TourSmoke -TourSettingsFile=Saved/Settings/X.ini")).bIgnoreUserSettings);
    TestTrue(TEXT("Benchmark flag ignores saved"),ParseCommandLine(TEXT("-TourAI -TourAILaps=2 -benchmark")).bIgnoreUserSettings);
    TestTrue(TEXT("Automation ExecCmds ignores saved"),ParseCommandLine(TEXT("-ExecCmds=\"Automation RunTests UnrealTour.;Quit\"")).bIgnoreUserSettings);
    TestTrue(TEXT("TourResetSettings parsed"),ParseCommandLine(TEXT("-TourResetSettings")).bResetSettings);
    TestFalse(TEXT("ResetSettings defaults off"),FCliOverrides().bResetSettings);
    TestTrue(TEXT("TourIgnoreUserSettings parsed"),ParseCommandLine(TEXT("-TourIgnoreUserSettings")).bIgnoreUserSettings);
    TestTrue(TEXT("Ignore wins when combined with UseUserSettings"),
        ParseCommandLine(TEXT("-TourIgnoreUserSettings -TourUseUserSettings")).bIgnoreUserSettings);

    // ExecCmds overrides saved rendering/audio groups.
    const FCliOverrides CliExec=ParseCommandLine(TEXT(
        "-ExecCmds=\"Scalability 1,t.MaxFPS 144,r.VSync 1,tour.Audio.Master 0.25\""));
    TestTrue(TEXT("ExecCmds groups parsed"),
        CliExec.bQualityCliOverride&&CliExec.bFpsCliOverride&&CliExec.bVsyncCliOverride&&CliExec.bAudioCliOverride);
    FTourSettings ExecResolved=Resolve(D,Saved,CliExec);
    TestTrue(TEXT("ExecCmds overrides saved display/audio"),
        ExecResolved.Quality==EQualityPreset::EngineDefault&&ExecResolved.bReflections&&ExecResolved.bClouds&&
        ExecResolved.FpsCap==120&&!ExecResolved.bVSync&&FMath::IsNearlyEqual(ExecResolved.MasterVolume,1.)&&
        FMath::IsNearlyEqual(ExecResolved.TcLevel,.55));

    // Config paths and runtime command generation.
    TestTrue(TEXT("Default config path ends UserSettings.ini"),
        DefaultConfigPath().EndsWith(TEXT("Saved/UserSettings.ini")));
    const FString CustomPath=ResolveConfigPath(TEXT("-TourSettingsFile=Saved/Settings/Probe.ini"));
    TestTrue(TEXT("TourSettingsFile resolves under project"),CustomPath.EndsWith(TEXT("Saved/Settings/Probe.ini")));
    TestTrue(TEXT("Friendly path trims project dir"),FriendlyPath(CustomPath)==TEXT("Saved/Settings/Probe.ini"));
    const TArray<FString> Audio=BuildAudioCommands(D);
    TestTrue(TEXT("Audio commands"),
        Audio.Num()==8&&Audio[0]==TEXT("tour.Audio.Master 1.000")&&Audio[1]==TEXT("tour.Audio.Engine 1.000")&&
        Audio[2]==TEXT("tour.Audio.Rivals 1.000")&&Audio[3]==TEXT("tour.Audio.Tires 1.000")&&
        Audio[4]==TEXT("tour.Audio.Wind 1.000")&&Audio[5]==TEXT("tour.Audio.MenuMusic 1.000")&&
        Audio[6]==TEXT("tour.Audio.OutputMode 0")&&Audio[7]==TEXT("tour.Audio.DynamicRange 0"));
    TArray<FString> DefaultDisplay=BuildDisplayCommands(D,3,1920,1080,true);
    TestTrue(TEXT("Default display commands"),
        DefaultDisplay.Contains(TEXT("r.Lumen.Reflections.Allow 1"))&&DefaultDisplay.Contains(TEXT("r.VSync 0"))&&
        DefaultDisplay.Contains(TEXT("t.MaxFPS 120"))&&!DefaultDisplay.Contains(TEXT("Scalability 3")));
    for (const FString& Cmd : DefaultDisplay) TestFalse(TEXT("Default emits no r.SetRes"),Cmd.StartsWith(TEXT("r.SetRes ")));
    FTourSettings Visual=D;
    Visual.Quality=EQualityPreset::Epic;
    Visual.WindowMode=ETourWindowMode::Windowed;
    Visual.Resolution=TEXT("1600x900");
    Visual.FpsCap=60; Visual.bVSync=true; Visual.bReflections=false;
    const TArray<FString> VisualCmd=BuildDisplayCommands(Visual,3,1920,1080,true);
    TestTrue(TEXT("Explicit visual commands"),
        VisualCmd.Contains(TEXT("Scalability 3"))&&VisualCmd.Contains(TEXT("r.Lumen.Reflections.Allow 0"))&&
        VisualCmd.Contains(TEXT("r.VSync 1"))&&VisualCmd.Contains(TEXT("t.MaxFPS 60"))&&
        VisualCmd.Contains(TEXT("r.SetRes 1600x900w")));
    FTourSettings Full=D;
    Full.WindowMode=ETourWindowMode::Fullscreen;
    const TArray<FString> FullCmd=BuildDisplayCommands(Full,3,1920,1080,true);
    TestTrue(TEXT("Fullscreen default resolution uses current size"),FullCmd.Contains(TEXT("r.SetRes 1920x1080f")));
    const FString Summary=SettingsSummary(Custom,CustomPath,true,false,Cli);
    TestTrue(TEXT("Summary contains key fields"),
        Summary.Contains(TEXT("physics=compat"))&&Summary.Contains(TEXT("brake_mode=wet"))&&
        Summary.Contains(TEXT("loaded=1"))&&Summary.Contains(TEXT("overrides=")));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSettingsApplyTest,"UnrealTour.Settings.Apply",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourSettingsApplyTest::RunTest(const FString&)
{
    using namespace TourSettings;
    FTourSettings Defaults;
    ResetToDefaults(Defaults);
    TourUltra::FVehicleState Baseline;
    TourUltra::FVehicleState Applied;
    ApplyPhysics(Defaults,Applied);
    TestTrue(TEXT("Defaults match Reset: physics flags"),
        !Applied.bPhysicsCompat&&Applied.bBrakePackage&&Applied.bAssists&&Applied.bBrakeV2&&
        Applied.bAeroGT==Baseline.bAeroGT&&Applied.bSurfaceActive==Baseline.bSurfaceActive);
    TestTrue(TEXT("Defaults match Reset: compound/tire params"),
        FMath::IsNearlyEqual(Applied.Params.SurfaceMu[0],Baseline.Params.SurfaceMu[0])&&
        FMath::IsNearlyEqual(Applied.Params.SurfaceMu[1],Baseline.Params.SurfaceMu[1])&&
        FMath::IsNearlyEqual(Applied.Params.RelaxLatM,Baseline.Params.RelaxLatM)&&
        FMath::IsNearlyEqual(Applied.Params.RelaxLongM,Baseline.Params.RelaxLongM));
    TestTrue(TEXT("Defaults match Reset: brake controller/abs/ebd"),
        FMath::IsNearlyEqual(Applied.BrakeControllerConfig.Abs.TargetSlip,Baseline.BrakeControllerConfig.Abs.TargetSlip)&&
        Applied.BrakeControllerConfig.Abs.bEnabled==Baseline.BrakeControllerConfig.Abs.bEnabled&&
        Applied.BrakeControllerConfig.Ebd.bEnabled==Baseline.BrakeControllerConfig.Ebd.bEnabled&&
        Applied.BrakeControllerConfig.Ebd.BaseFrontShare==Baseline.BrakeControllerConfig.Ebd.BaseFrontShare);
    TestTrue(TEXT("Defaults match Reset: aero/launch/assists"),
        FMath::IsNearlyEqual(Applied.AeroBrakeSpec.BrakeDeltaClA,Baseline.AeroBrakeSpec.BrakeDeltaClA)&&
        Applied.LaunchEnvelope.bEnabled==Baseline.LaunchEnvelope.bEnabled&&
        Applied.AssistConfig.TcLevel==Baseline.AssistConfig.TcLevel&&
        Applied.AssistConfig.EscLevel==Baseline.AssistConfig.EscLevel&&
        Applied.AssistConfig.VectorLevel==Baseline.AssistConfig.VectorLevel&&
        Applied.AssistConfig.LaunchLevel==Baseline.AssistConfig.LaunchLevel);

    // Compat rollback ignores active-only settings and matches ResetCompat.
    FTourSettings Compat=Defaults;
    Compat.PhysicsMode=EPhysicsMode::Compat;
    Compat.BrakeMode=TEXT("wet");
    Compat.TcLevel=.9; Compat.EscLevel=.9; Compat.bAbs=false;
    TourUltra::FVehicleState CompatState;
    ApplyPhysics(Compat,CompatState);
    TourUltra::FVehicleState CompatRef;
    CompatRef.ResetCompat();
    TestTrue(TEXT("Compat rollback"),
        CompatState.bPhysicsCompat&&!CompatState.bBrakePackage&&!CompatState.bAssists&&
        FMath::IsNearlyEqual(CompatState.Params.SurfaceMu[0],CompatRef.Params.SurfaceMu[0])&&
        !CompatState.BrakeControllerConfig.Abs.bEnabled&&
        CompatState.AssistConfig.TcLevel==CompatRef.AssistConfig.TcLevel);

    // Retired non-GT3 brake modes stay on GT3 race package; ABS/EBD toggles apply.
    FTourSettings Gt3Only=Defaults;
    Gt3Only.BrakeMode=TEXT("road");
    Gt3Only.bAbs=false; Gt3Only.bEbd=false;
    TourUltra::FVehicleState Gt3State;
    ApplyPhysics(Gt3Only,Gt3State);
    TestTrue(TEXT("Retired road mode keeps GT3 track compound/controller/aero/launch"),
        Gt3State.bBrakePackage&&
        FMath::IsNearlyEqual(Gt3State.Params.SurfaceMu[0],Baseline.Params.SurfaceMu[0],1e-6)&&
        FMath::IsNearlyEqual(Gt3State.AeroBrakeSpec.BrakeDeltaClA,Baseline.AeroBrakeSpec.BrakeDeltaClA,1e-9)&&
        Gt3State.LaunchEnvelope.bEnabled==Baseline.LaunchEnvelope.bEnabled);
    TestTrue(TEXT("ABS/EBD toggles applied"),
        !Gt3State.BrakeControllerConfig.Abs.bEnabled&&
        Gt3State.BrakeControllerConfig.Abs.Mode==TourBrakeController::EAbsMode::Off&&
        !Gt3State.BrakeControllerConfig.Ebd.bEnabled);

    // Wet brake mode enables wet controller flag.
    FTourSettings Wet=Defaults;
    Wet.BrakeMode=TEXT("wet");
    TourUltra::FVehicleState WetState;
    ApplyPhysics(Wet,WetState);
    TestTrue(TEXT("Wet brake mode sets bWetMode"),WetState.BrakeControllerConfig.bWetMode);

    // Step 3 CLI assist extras apply cleanly and respect Compat rollback.
    const FCliOverrides ExtrasCli=ParseCommandLine(TEXT(
        "-TourDriveMode=wet -TourAbsMode=competition -TourEbdPerWheel=0 "
        "-TourLaunchMode=staged -TourWheelDynamics=0 -TourWheelSensor=0 -TourWetness=1"));
    FTourSettings ExtrasSettings=Resolve(Defaults,Defaults,ExtrasCli);
    TourUltra::FVehicleState ExtrasState;
    ApplyPhysics(ExtrasSettings,ExtrasState);
    ApplyCliAssistOverrides(ExtrasCli,ExtrasSettings,ExtrasState);
    TestTrue(TEXT("Step 3 CLI extras applied to FVehicleState"),
        ExtrasState.AssistConfig.Preset==int32(TourAssists::EPreset::Wet)&&
        ExtrasState.BrakeControllerConfig.Abs.Mode==TourBrakeController::EAbsMode::Competition&&
        !ExtrasState.BrakeControllerConfig.Ebd.bPerWheel&&
        ExtrasState.AssistConfig.LaunchMode==1&&
        !ExtrasState.bWheelDynamics&&
        !ExtrasState.AssistConfig.bUseWheelSlipSensor&&
        !ExtrasState.BrakeControllerConfig.Abs.bUseWheelSlipSensor&&
        ExtrasState.BrakeControllerConfig.bWetMode);
    // Live Settings UI toggle ABS off overrides startup AbsMode.
    ExtrasSettings.bAbs=false;
    ExtrasSettings.AbsMode=TEXT("off");
    ApplyPhysics(ExtrasSettings,ExtrasState);
    ApplyCliAssistOverrides(ExtrasCli,ExtrasSettings,ExtrasState);
    TestTrue(TEXT("Live ABS off overrides startup AbsMode"),
        !ExtrasState.BrakeControllerConfig.Abs.bEnabled&&
        ExtrasState.BrakeControllerConfig.Abs.Mode==TourBrakeController::EAbsMode::Off);
    // Item 215 discrete TC/ESP/ABS/BrakingAid mappings across SU7 Ultra, Huracan GT3 & Porsche 992.
    {
        FTourSettings P124 = Defaults;
        P124.AbsMode = TEXT("competition");
        P124.TcLevel = 0.30;
        P124.Tc2Level = 0.70;
        P124.bManualShiftMode = true;
        TestTrue(TEXT("ManualShiftMode text is MANUAL when enabled"),
            ValueText(P124, ESettingId::ManualShiftMode) == TEXT("MANUAL"));
        // Zero N/A rows in Tab 0: all 6 assists are available in every context (auto-hidden when inapplicable).
        FUpscalingCapabilities DummyCaps;
        for (const ESettingId Id : CategoryOptions(ECategory::PhysicsBrakes))
        {
            TestTrue(TEXT("Every visible Tab 0 setting is available (zero N/A rows)"),
                IsSettingAvailable(Id, P124, DummyCaps, true) &&
                IsSettingAvailable(Id, P124, DummyCaps, false));
        }
        // Persistence round-trip for AbsMode, TC tier, ESP tier, BrakingAid, ManualShiftMode.
        FTourSettings RoundTrip = Defaults;
        RoundTrip.AbsMode = TEXT("competition");
        RoundTrip.TcLevel = TcLevelToScalar(ETcLevel::High);
        RoundTrip.Tc2Level = Tc2LevelForVehicle(ETcLevel::High, ETourVehicleId::HuracanGt3);
        RoundTrip.EscLevel = EspLevelToScalar(EEspLevel::Strong);
        RoundTrip.bEscOverridden = true;
        RoundTrip.SetBrakingAid(EBrakingAid::AutoBrake);
        RoundTrip.bManualShiftMode = true;
        const FString P124Path = FPaths::ProjectSavedDir() / TEXT("Settings/Tests/P124SettingsTest.ini");
        IFileManager::Get().Delete(*P124Path, false, true, true);
        TestTrue(TEXT("Save discrete assist settings"), SaveToFile(RoundTrip, P124Path));
        FTourSettings P124Loaded = Defaults;
        TestTrue(TEXT("Load discrete assist settings"), LoadFromFile(P124Loaded, P124Path));
        TestTrue(TEXT("Discrete assist settings round-trip cleanly"),
            P124Loaded.AbsMode == TEXT("competition") && P124Loaded.bAbs &&
            P124Loaded.GetTcTier() == ETcLevel::High && FMath::IsNearlyEqual(P124Loaded.TcLevel, 0.85, 1e-6) &&
            FMath::IsNearlyEqual(P124Loaded.Tc2Level, 0.80, 1e-6) &&
            P124Loaded.GetEspTier() == EEspLevel::Strong && FMath::IsNearlyEqual(P124Loaded.EscLevel, 0.80, 1e-6) &&
            P124Loaded.bEscOverridden && P124Loaded.GetBrakingAid() == EBrakingAid::AutoBrake &&
            P124Loaded.bManualShiftMode);
        IFileManager::Get().Delete(*P124Path, false, true, true);

        // ApplyPhysics on Huracan GT3: authentic 0% ESC default, 0% TV, EBA off,
        // explicit C++ TC1/TC2 override preserved, ManualShiftMode wired, and relative ABS scaling.
        TourUltra::FVehicleState Gt3P124State;
        Gt3P124State.Profile = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
        ApplyPhysics(P124, Gt3P124State);
        TestTrue(TEXT("GT3 ApplyPhysics sets authentic 0% ESC default, 0% TV, EBA off, explicit TC1/TC2, ManualShift, relative Competition ABS"),
            FMath::IsNearlyZero(Gt3P124State.AssistConfig.EscLevel, 1e-9) &&
            FMath::IsNearlyZero(Gt3P124State.AssistConfig.VectorLevel, 1e-9) &&
            !Gt3P124State.BrakeControllerConfig.Pedal.bBrakeAssist &&
            FMath::IsNearlyEqual(Gt3P124State.AssistConfig.TcLevel, 0.30, 1e-6) &&
            FMath::IsNearlyEqual(Gt3P124State.AssistConfig.Tc2Level, 0.70, 1e-6) &&
            Gt3P124State.bManualShiftMode &&
            Gt3P124State.BrakeControllerConfig.Abs.Mode == TourBrakeController::EAbsMode::Competition &&
            FMath::IsNearlyEqual(Gt3P124State.BrakeControllerConfig.Abs.TargetSlip,
                0.071 * TourBrakeController::Constants::AbsScaleCompetition, 1e-6));

        // Discrete TC tiers auto-couple calibrated TC1+TC2 on Huracan GT3 & Porsche 992 vs single-stage eTCS on SU7!
        TourUltra::FVehicleState PorscheState;
        PorscheState.Profile = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Porsche992Gt3R));
        TourUltra::FVehicleState Su7State;
        Su7State.Profile = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Su7Ultra));

        struct FTcTierExpect { ETcLevel Tier; double Tc; double HuracanTc2; double PorscheTc2; };
        const FTcTierExpect Tiers[] = {
            {ETcLevel::Off,    0.00, 0.00, 0.00},
            {ETcLevel::Low,    0.25, 0.50, 0.45},
            {ETcLevel::Medium, 0.55, 0.65, 0.60},
            {ETcLevel::High,   0.85, 0.80, 0.75},
        };
        for (const FTcTierExpect& Ex : Tiers)
        {
            FTourSettings TierCfg = Defaults;
            TierCfg.TcLevel = TcLevelToScalar(Ex.Tier);
            TierCfg.Tc2Level = Tc2LevelForVehicle(Ex.Tier, ETourVehicleId::HuracanGt3);
            TierCfg.bTc2Overridden = false;
            ApplyPhysics(TierCfg, Gt3P124State);
            ApplyPhysics(TierCfg, PorscheState);
            ApplyPhysics(TierCfg, Su7State);
            TestTrue(TEXT("Huracan GT3 discrete TC tier maps TC1 + TC2 cleanly"),
                FMath::IsNearlyEqual(Gt3P124State.AssistConfig.TcLevel, Ex.Tc, 1e-6) &&
                FMath::IsNearlyEqual(Gt3P124State.AssistConfig.Tc2Level, Ex.HuracanTc2, 1e-6));
            TestTrue(TEXT("Porsche 992 discrete TC tier maps TC1 + 992-calibrated TC2 cleanly"),
                FMath::IsNearlyEqual(PorscheState.AssistConfig.TcLevel, Ex.Tc, 1e-6) &&
                FMath::IsNearlyEqual(PorscheState.AssistConfig.Tc2Level, Ex.PorscheTc2, 1e-6) &&
                FMath::IsNearlyZero(PorscheState.AssistConfig.EscLevel, 1e-9));
            TestTrue(TEXT("SU7 Ultra discrete TC tier maps single-stage eTCS + calibrated 30% TV + 35% Weak ESP"),
                FMath::IsNearlyEqual(Su7State.AssistConfig.TcLevel, Ex.Tc, 1e-6) &&
                Su7State.AssistConfig.Tc2Level < 0.0 &&
                FMath::IsNearlyEqual(Su7State.AssistConfig.VectorLevel, 0.30, 1e-6) &&
                FMath::IsNearlyEqual(Su7State.AssistConfig.EscLevel, 0.35, 1e-6));
        }

        // User ESP override applies cleanly on GT3 (Weak 0.35 / Strong 0.80).
        FTourSettings Gt3EscCustom = P124;
        Gt3EscCustom.EscLevel = EspLevelToScalar(EEspLevel::Weak);
        Gt3EscCustom.bEscOverridden = true;
        ApplyPhysics(Gt3EscCustom, Gt3P124State);
        ApplyPhysics(Gt3EscCustom, PorscheState);
        TestTrue(TEXT("Explicit user ESP Weak override applies to Huracan GT3 and Porsche 992"),
            FMath::IsNearlyEqual(Gt3P124State.AssistConfig.EscLevel, 0.35, 1e-6) &&
            FMath::IsNearlyEqual(PorscheState.AssistConfig.EscLevel, 0.35, 1e-6));
        // CLI -TourManualShift=1 -TourTC2=0.80 -TourAbsMode=strong + discrete -TourTC=high -TourESP=strong -TourBrakingAid=auto_brake.
        const FCliOverrides P124Cli = ParseCommandLine(TEXT("-TourManualShift=1 -TourTC2=0.80 -TourAbsMode=strong"));
        const FTourSettings P124Res = Resolve(Defaults, Defaults, P124Cli);
        TestTrue(TEXT("CLI parses -TourManualShift, -TourTC2, -TourAbsMode=strong"),
            P124Res.bManualShiftMode && P124Res.bTc2Overridden && FMath::IsNearlyEqual(P124Res.Tc2Level, 0.80, 1e-6) &&
            P124Res.AbsMode == TEXT("strong") && P124Res.bAbs);
        const FCliOverrides DiscreteCli = ParseCommandLine(TEXT("-TourTC=high -TourESP=strong -TourBrakingAid=auto_brake -TourDamageMode=realistic"));
        const FTourSettings DiscreteRes = Resolve(Defaults, Defaults, DiscreteCli);
        TestTrue(TEXT("CLI parses discrete -TourTC=high -TourESP=strong -TourBrakingAid=auto_brake -TourDamageMode=realistic"),
            DiscreteRes.GetTcTier() == ETcLevel::High && FMath::IsNearlyEqual(DiscreteRes.TcLevel, 0.85, 1e-6) &&
            DiscreteRes.GetEspTier() == EEspLevel::Strong && FMath::IsNearlyEqual(DiscreteRes.EscLevel, 0.80, 1e-6) &&
            DiscreteRes.bEscOverridden && DiscreteRes.GetBrakingAid() == EBrakingAid::AutoBrake &&
            DiscreteRes.DamageMode == ETourDamageMode::Realistic);
    }
    // Compat ignores CLI assist extras.
    TourUltra::FVehicleState CompatExtras;
    ApplyPhysics(Compat,CompatExtras);
    ApplyCliAssistOverrides(ExtrasCli,Compat,CompatExtras);
    TestTrue(TEXT("Compat ignores Step 3 CLI extras"),
        CompatExtras.bPhysicsCompat&&!CompatExtras.bWheelDynamics&&
        !CompatExtras.BrakeControllerConfig.Abs.bEnabled);

    // Assists and grip values map into FVehicleState.
    FTourSettings Assists=Defaults;
    Assists.TcLevel=.80; Assists.EscLevel=.15; Assists.VectorLevel=.65; Assists.bLaunchControl=false;
    TourUltra::FVehicleState AssistState;
    ApplyPhysics(Assists,AssistState);
    TestTrue(TEXT("Assist levels applied"),
        FMath::IsNearlyEqual(AssistState.AssistConfig.TcLevel,.80)&&
        FMath::IsNearlyEqual(AssistState.AssistConfig.EscLevel,.15)&&
        FMath::IsNearlyEqual(AssistState.AssistConfig.VectorLevel,.65)&&
        FMath::IsNearlyZero(AssistState.AssistConfig.LaunchLevel));
    for (const TCHAR* Mode : {TEXT("race"),TEXT("road"),TEXT("sport"),TEXT("wet"),TEXT("endurance"),TEXT("custom")})
    {
        FTourSettings M=Defaults;
        M.BrakeMode=Mode;
        TourUltra::FVehicleState S;
        ApplyPhysics(M,S);
        TestTrue(*FString::Printf(TEXT("Mode %s applies finite active state"),Mode),
            S.bBrakePackage&&FMath::IsFinite(S.Params.SurfaceMu[0])&&S.Params.SurfaceMu[0]>.9);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSettingsInputBindingsTest,"UnrealTour.Settings.InputBindings",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourSettingsInputBindingsTest::RunTest(const FString&)
{
    const UPlayerInput* DefaultInput = GetDefault<UPlayerInput>();
    TestNotNull(TEXT("UPlayerInput CDO exists"), DefaultInput);
    if (!DefaultInput) return false;

    for (const FKeyBind& Bind : DefaultInput->DebugExecBindings)
    {
        const FString Cmd = Bind.Command.TrimStartAndEnd();
        TestFalse(*FString::Printf(TEXT("DefaultInput.ini strips viewmode binding (%s -> %s)"),
            *Bind.Key.ToString(), *Cmd),
            Cmd.StartsWith(TEXT("viewmode"), ESearchCase::IgnoreCase));
        TestFalse(*FString::Printf(TEXT("DefaultInput.ini strips F1..F5/gameplay-conflicting DebugExecBinding (%s)"),
            *Bind.Key.ToString()),
            Bind.Key == EKeys::F1 || Bind.Key == EKeys::F2 || Bind.Key == EKeys::F3 ||
            Bind.Key == EKeys::F4 || Bind.Key == EKeys::F5 ||
            Bind.Key == EKeys::PageUp || Bind.Key == EKeys::PageDown ||
            Bind.Key == EKeys::LeftShift || Bind.Key == EKeys::RightShift ||
            Bind.Key == EKeys::Semicolon);
    }

    // Verify runtime C++ defense-in-depth strips injected bindings (e.g. -NOINI or stale user Input.ini)
    // while keeping non-conflicting developer shortcuts like F9 (shot showui).
    APlayerController* DummyPC = NewObject<APlayerController>(GetTransientPackage());
    UPlayerInput* DummyInput = NewObject<UPlayerInput>(DummyPC);
    DummyPC->PlayerInput = DummyInput;
    DummyInput->DebugExecBindings.Reset();

    auto AddBind = [&](FKey Key, const TCHAR* Command)
    {
        FKeyBind B;
        B.Key = Key;
        B.Command = Command;
        DummyInput->DebugExecBindings.Add(B);
    };
    AddBind(EKeys::F1, TEXT("viewmode wireframe"));
    AddBind(EKeys::F2, TEXT("viewmode unlit"));
    AddBind(EKeys::F3, TEXT("viewmode lit"));
    AddBind(EKeys::F4, TEXT("viewmode lit_detaillighting"));
    AddBind(EKeys::F5, TEXT("viewmode shadercomplexity"));
    AddBind(EKeys::F6, TEXT("viewmode brushwireframe"));
    AddBind(EKeys::Semicolon, TEXT("ToggleDebugCamera"));
    AddBind(EKeys::LeftShift, TEXT("DebugManager.CycleToPreviousColumn"));
    AddBind(EKeys::PageUp, TEXT("NextDebugTarget"));
    AddBind(EKeys::PageDown, TEXT("PreviousDebugTarget"));
    AddBind(EKeys::F9, TEXT("shot showui"));

    ATourDriver::SanitizePlayerDebugBindings(DummyPC);

    TestEqual(TEXT("SanitizePlayerDebugBindings removes all conflicting/viewmode bindings and preserves F9"),
        DummyInput->DebugExecBindings.Num(), 1);
    if (DummyInput->DebugExecBindings.Num() == 1)
    {
        TestEqual(TEXT("Preserved binding is F9"), DummyInput->DebugExecBindings[0].Key, EKeys::F9);
        TestEqual(TEXT("Preserved command is shot showui"), DummyInput->DebugExecBindings[0].Command, FString(TEXT("shot showui")));
    }
    return true;
}
#endif
