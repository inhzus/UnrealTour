#include "CoreMinimal.h"
#if WITH_DEV_AUTOMATION_TESTS

#include "Misc/AutomationTest.h"
#include "TourDisplayInternal.h"
#include "TourSlateRaceResults.h"
#include "../TourFinishSequence.h"
#include "../TourReplayHook.h"
#include "../TourSettings.h"
#include "../Camera/TourChaseCamera.h"
#include "../Audio/TourAudioBus.h"
#include "../Audio/TourAudioVoices.h"
#include "../Menu/TourLocalization.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"

namespace TourFinishChoreographyTestInternal
{
    bool ContainsCjkCharacters(const FString& Text)
    {
        for (TCHAR Ch : Text)
        {
            const uint32 Cp = static_cast<uint32>(Ch);
            if ((Cp >= 0x4E00u && Cp <= 0x9FFFu)
                || (Cp >= 0x3400u && Cp <= 0x4DBFu)
                || (Cp >= 0x3000u && Cp <= 0x303Fu)
                || (Cp >= 0xFF00u && Cp <= 0xFFEFu))
            {
                return true;
            }
        }
        return false;
    }

    struct FMockReplaySubscriber final : public TourReplay::ITourReplayFinishHook
    {
        TArray<TourReplay::FFinishReplayEvent> Events;
        int32 PoseCallbacks = 0;

        virtual void OnFinishReplayEvent(
            const TourReplay::FFinishReplayEvent& Event,
            const TourReplay::FTourFinishReplaySnapshot& /*Snapshot*/) override
        {
            Events.Add(Event);
        }

        virtual void OnFinishReplayPose(const TourReplay::FFinishReplayPoseSample& /*Sample*/) override
        {
            ++PoseCallbacks;
        }
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayFinishChoreographyTest, "UnrealTour.Display.FinishChoreography",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourDisplayFinishChoreographyTest::RunTest(const FString&)
{
    using namespace TourRace;
    using namespace TourRace::FinishConstants;

    const ETourLanguage SavedLang = TourLoc::GetLanguage();
    ON_SCOPE_EXIT { TourLoc::SetLanguage(SavedLang); };

    constexpr double Dt60 = 1.0 / 60.0;

    // =========================================================================
    // 1. Default Auto-Cooldown 4-Phase Choreography (~4.8s) & Monotonic Curves
    // =========================================================================
    {
        FFinishPresentationState S;
        FFinishStepInput In;
        In.bTriggerCrossing = true;
        In.CrossingRank = 1;
        In.CrossingRaceElapsedS = 370.123;

        StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("Crossing enters GloryCrossing"), S.Phase, EFinishPresentationPhase::GloryCrossing);
        TestTrue(TEXT("Crossing triggers CheckeredFlag chime edge"), S.bTriggerCheckeredChime);
        TestTrue(TEXT("Crossing seeds subtle haptic pulse"), S.CrossingPulseIntensity > 0.2f);
        TestTrue(TEXT("IsCheckeredBannerActive true in GloryCrossing"), S.IsCheckeredBannerActive());
        TestFalse(TEXT("IsResultsOpen false in GloryCrossing"), S.IsResultsOpen());
        TestFalse(TEXT("CanSkip false immediately at t=0"), S.CanSkip());

        In.bTriggerCrossing = false;
        bool bSawCooldownSweep = false;
        bool bSawResultsReveal = false;
        bool bSawResultsLive = false;
        int32 ResultsRevealEntryCount = 0;

        float PrevHudDuringFade = 1.0f;
        float PrevControlDuringHandoff = 0.0f;
        float PrevCamSweep = 0.0f;
        float PrevAudioDuck = 1.0f;
        float PrevAudioLpf = 0.0f;
        float PrevResultsCard = 0.0f;
        float PrevResultsSlide = ResultsSlideStartPx;

        for (int32 Step = 1; Step <= 360; ++Step) // 6.0 s
        {
            StepFinishPresentation(S, Dt60, In);
            const double T = S.TotalElapsedS;

            TestFalse(TEXT("Chime only fires once on crossing"), S.bTriggerCheckeredChime);
            if (S.bEnteredResultsReveal) ++ResultsRevealEntryCount;

            // Phase 1 momentum preservation (0.00 - 0.65 s): zero abrupt AI takeover!
            if (T <= MomentumHoldEndS - 1e-4)
            {
                TestEqual(TEXT("ControlBlendToAi stays 0.0 during 0.00-0.65s momentum window"), S.ControlBlendToAi, 0.0f);
            }
            if (T >= MomentumHoldEndS && T <= ControlBlendEndS + 0.05)
            {
                TestTrue(TEXT("ControlBlendToAi increases monotonically during 0.65-1.35s handoff"),
                    S.ControlBlendToAi + 1e-5f >= PrevControlDuringHandoff);
                PrevControlDuringHandoff = S.ControlBlendToAi;
            }
            if (T >= ControlBlendEndS + 0.02)
            {
                TestTrue(TEXT("ControlBlendToAi reaches 1.0 after 1.35s"), S.ControlBlendToAi >= 0.999f);
            }

            // Haptics: 120ms pulse then smooth fade to 0.0 by 0.80 s.
            if (T >= CrossingPulseDurationS + 0.02)
            {
                TestEqual(TEXT("Crossing pulse clears after 120ms"), S.CrossingPulseIntensity, 0.0f);
            }
            if (T >= HapticsFadeEndS + 0.02)
            {
                TestEqual(TEXT("HapticsGain reaches 0.0 by 0.80s (zero wheel yank)"), S.HapticsGain, 0.0f);
            }

            // Skip hint unlocks only at t >= 0.80 s.
            if (T < SkipUnlockS - 1e-4)
            {
                TestEqual(TEXT("SkipHintAlpha strictly 0 before 0.80s"), S.SkipHintAlpha, 0.0f);
            }

            // Camera holds original view until 1.20 s, then sweeps monotonically.
            if (T <= CameraHoldEndS - 1e-4)
            {
                TestEqual(TEXT("CameraSweepAlpha stays 0 before 1.20s"), S.CameraSweepAlpha, 0.0f);
                TestEqual(TEXT("CameraOrbitDeg stays 0 before 1.20s"), S.CameraOrbitDeg, 0.0f);
            }
            else
            {
                TestTrue(TEXT("CameraSweepAlpha monotonic non-decreasing"), S.CameraSweepAlpha + 1e-5f >= PrevCamSweep);
                PrevCamSweep = S.CameraSweepAlpha;
            }

            // Driving HUD fades 1.0 -> 0.0 over 1.50 - 2.30 s.
            if (T < HudFadeStartS - 1e-4)
            {
                TestEqual(TEXT("DrivingHudAlpha stays 1.0 before 1.50s"), S.DrivingHudAlpha, 1.0f);
            }
            else if (T <= HudFadeEndS + 0.05)
            {
                TestTrue(TEXT("DrivingHudAlpha monotonic non-increasing during fade"),
                    S.DrivingHudAlpha <= PrevHudDuringFade + 1e-5f);
                PrevHudDuringFade = S.DrivingHudAlpha;
            }
            else
            {
                TestEqual(TEXT("DrivingHudAlpha reaches 0.0 after 2.30s (zero HUD bleed)"), S.DrivingHudAlpha, 0.0f);
            }

            // Audio ducking (1.0 -> 0.55 -> 0.28) and warm LPF (0.0 -> 1.0).
            TestTrue(TEXT("AudioDuckGain monotonic non-increasing"), S.AudioDuckGain <= PrevAudioDuck + 1e-5f);
            PrevAudioDuck = S.AudioDuckGain;
            TestTrue(TEXT("AudioLpfAlpha monotonic non-decreasing"), S.AudioLpfAlpha + 1e-5f >= PrevAudioLpf);
            PrevAudioLpf = S.AudioLpfAlpha;

            if (S.Phase == EFinishPresentationPhase::CooldownSweep)
            {
                bSawCooldownSweep = true;
            }
            else if (S.Phase == EFinishPresentationPhase::ResultsReveal)
            {
                bSawResultsReveal = true;
                TestTrue(TEXT("ResultsCardAlpha monotonic non-decreasing"), S.ResultsCardAlpha + 1e-5f >= PrevResultsCard);
                TestTrue(TEXT("ResultsSlideYPx monotonic non-increasing"), S.ResultsSlideYPx <= PrevResultsSlide + 1e-4f);
                PrevResultsCard = S.ResultsCardAlpha;
                PrevResultsSlide = S.ResultsSlideYPx;
                TestEqual(TEXT("ResultsInteractive matches >= 0.65 threshold"),
                    S.IsResultsInteractive(), S.ResultsCardAlpha >= ResultsInteractiveAlpha);
                TestTrue(TEXT("bAnimating true during ResultsReveal"), S.bAnimating);
            }
            else if (S.Phase == EFinishPresentationPhase::ResultsLive)
            {
                bSawResultsLive = true;
                TestFalse(TEXT("bAnimating settles to false in ResultsLive"), S.bAnimating);
                TestTrue(TEXT("IsResultsOpen true in ResultsLive"), S.IsResultsOpen());
                TestTrue(TEXT("IsResultsInteractive true in ResultsLive"), S.IsResultsInteractive());
            }
        }

        TestTrue(TEXT("Visited CooldownSweep phase"), bSawCooldownSweep);
        TestTrue(TEXT("Visited ResultsReveal phase"), bSawResultsReveal);
        TestTrue(TEXT("Visited ResultsLive phase"), bSawResultsLive);
        TestEqual(TEXT("Entered ResultsReveal exactly once"), ResultsRevealEntryCount, 1);
        TestTrue(TEXT("Final ResultsScrimAlpha == 0.54"), FMath::IsNearlyEqual(S.ResultsScrimAlpha, ResultsScrimTargetAlpha, 1e-3f));
        TestTrue(TEXT("Final ResultsCardAlpha == 1.0"), FMath::IsNearlyEqual(S.ResultsCardAlpha, 1.0f, 1e-3f));
        TestTrue(TEXT("Final ResultsSlideYPx == 0.0"), FMath::IsNearlyEqual(S.ResultsSlideYPx, 0.0f, 1e-3f));
        TestTrue(TEXT("Final AudioDuckGain == 0.28"), FMath::IsNearlyEqual(S.AudioDuckGain, AudioLiveResultsGain, 1e-3f));
        TestTrue(TEXT("Final AudioLpfAlpha == 1.0"), FMath::IsNearlyEqual(S.AudioLpfAlpha, 1.0f, 1e-3f));
        TestTrue(TEXT("CameraOrbitDeg exceeds +38 deg with continuous drift"), S.CameraOrbitDeg > float(CameraGloryOrbitDeg + 4.0));
    }

    // =========================================================================
    // 2. Fast-Forward Skip Guard (< 0.80 s ignored; >= 0.80 s accelerates cleanly)
    // =========================================================================
    {
        FFinishPresentationState S;
        FFinishStepInput In;
        In.bTriggerCrossing = true;
        In.CrossingRank = 2;
        StepFinishPresentation(S, Dt60, In);
        In.bTriggerCrossing = false;

        // Press skip at t = 0.40 s -> MUST be ignored!
        for (int32 I = 0; I < 24; ++I) StepFinishPresentation(S, Dt60, In);
        In.bSkipPressed = true;
        StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("Skip pressed at t < 0.80s is ignored"), S.Phase, EFinishPresentationPhase::GloryCrossing);
        TestFalse(TEXT("bSkipTriggeredThisStep false before 0.80s"), S.bSkipTriggeredThisStep);
        In.bSkipPressed = false;

        // Advance past 0.80 s (to ~0.90 s) and press skip -> MUST jump to rapid ResultsReveal!
        for (int32 I = 0; I < 32; ++I) StepFinishPresentation(S, Dt60, In);
        TestTrue(TEXT("CanSkip unlocks at t >= 0.80s"), S.CanSkip());
        In.bSkipPressed = true;
        StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("Skip pressed at t >= 0.80s enters ResultsReveal"), S.Phase, EFinishPresentationPhase::ResultsReveal);
        TestTrue(TEXT("bFastForwarded set on skip"), S.bFastForwarded);
        TestTrue(TEXT("bSkipTriggeredThisStep set on skip"), S.bSkipTriggeredThisStep);
        TestTrue(TEXT("bEnteredResultsReveal set on skip"), S.bEnteredResultsReveal);
        TestFalse(TEXT("Buttons not interactive on skip frame 0 (anti double-tap)"), S.IsResultsInteractive());
        In.bSkipPressed = false;

        // Advance 0.22 s: driving HUD already faded to 0.0 (0.20 s rapid fade).
        for (int32 I = 0; I < 14; ++I) StepFinishPresentation(S, Dt60, In);
        TestTrue(TEXT("Rapid skip HUD clears within 0.20s"), S.DrivingHudAlpha <= 0.01f);

        // Advance another 0.30 s (total 0.52 s > max(0.35s reveal, 0.45s audio)): settled in ResultsLive!
        for (int32 I = 0; I < 20; ++I) StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("Rapid skip settles into ResultsLive within ~0.50s"), S.Phase, EFinishPresentationPhase::ResultsLive);
        TestTrue(TEXT("Rapid skip ducks audio to 0.28"), FMath::IsNearlyEqual(S.AudioDuckGain, AudioLiveResultsGain, 1e-3f));
        TestTrue(TEXT("Rapid skip engages warm LPF 1.0"), FMath::IsNearlyEqual(S.AudioLpfAlpha, 1.0f, 1e-3f));
    }

    // =========================================================================
    // 3. Option C Manual Cooldown Lap Mode + TourSettings Persistence & i18n
    // =========================================================================
    {
        FFinishPresentationState S;
        FFinishStepInput In;
        In.bTriggerCrossing = true;
        In.bManualCooldownLap = true;
        In.CrossingRank = 1;
        StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("ManualCooldownLap enters ManualCooldown phase"), S.Phase, EFinishPresentationPhase::ManualCooldown);
        In.bTriggerCrossing = false;

        // Drive manually for 5.0 seconds without pressing Results trigger.
        for (int32 I = 0; I < 300; ++I) StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("Stays in ManualCooldown indefinitely until player triggers Results"), S.Phase, EFinishPresentationPhase::ManualCooldown);
        TestEqual(TEXT("ManualCooldown keeps ControlBlendToAi == 0.0"), S.ControlBlendToAi, 0.0f);
        TestEqual(TEXT("ManualCooldown keeps HapticsGain == 1.0"), S.HapticsGain, 1.0f);
        TestEqual(TEXT("ManualCooldown keeps AudioDuckGain == 1.0"), S.AudioDuckGain, 1.0f);
        TestEqual(TEXT("ManualCooldown keeps AudioLpfAlpha == 0.0"), S.AudioLpfAlpha, 0.0f);
        TestEqual(TEXT("ManualCooldown keeps DrivingHudAlpha == 1.0"), S.DrivingHudAlpha, 1.0f);
        TestEqual(TEXT("ManualCooldown banner fades out after 3.5s for clear windshield"), S.BannerAlpha, 0.0f);
        TestEqual(TEXT("ManualCooldown prompt [ENTER] RESULTS remains visible"), S.SkipHintAlpha, 1.0f);

        // Trigger Results manually.
        In.bSkipPressed = true;
        StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("ManualCooldown trigger enters ResultsReveal"), S.Phase, EFinishPresentationPhase::ResultsReveal);
        In.bSkipPressed = false;

        for (int32 I = 0; I < 45; ++I) StepFinishPresentation(S, Dt60, In);
        TestEqual(TEXT("ManualCooldown smoothly settles to ResultsLive"), S.Phase, EFinishPresentationPhase::ResultsLive);
        TestEqual(TEXT("ManualCooldown hands off to AI cruise once Results is open"), S.ControlBlendToAi, 1.0f);
        TestEqual(TEXT("ManualCooldown zeroes haptics once Results is open"), S.HapticsGain, 0.0f);

        // Verify TourSettings default, toggle, INI round-trip, and bilingual EN/zh-CN labels.
        TourSettings::FTourSettings Def;
        TestFalse(TEXT("bManualCooldownLap defaults false"), Def.bManualCooldownLap);
        TestTrue(TEXT("ManualCooldownLap option lives in Driving & Camera"),
            TourSettings::FindOption(TourSettings::ESettingId::ManualCooldownLap) != nullptr
            && TourSettings::FindOption(TourSettings::ESettingId::ManualCooldownLap)->Category == TourSettings::ECategory::Driving);

        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN label is Manual Cooldown Lap"),
            FString(TourSettings::OptionLabel(TourSettings::ESettingId::ManualCooldownLap)),
            FString(TEXT("Manual Cooldown Lap")));
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("ZH label is 手动冷却圈"),
            FString(TourSettings::OptionLabel(TourSettings::ESettingId::ManualCooldownLap)),
            FString(TEXT("\u624B\u52A8\u51B7\u5374\u5708")));

        TourSettings::FTourSettings Modified = Def;
        TestTrue(TEXT("ActivateValue toggles ManualCooldownLap on"),
            TourSettings::ActivateValue(Modified, TourSettings::ESettingId::ManualCooldownLap) && Modified.bManualCooldownLap);
        const FString TempIni = FPaths::ProjectSavedDir() / TEXT("Tests/FinishChoreographySettings.ini");
        TestTrue(TEXT("SaveToFile persists ManualCooldownLap"), TourSettings::SaveToFile(Modified, TempIni));
        TourSettings::FTourSettings Reloaded;
        TestTrue(TEXT("LoadFromFile reloads ManualCooldownLap"), TourSettings::LoadFromFile(Reloaded, TempIni));
        TestTrue(TEXT("Reloaded bManualCooldownLap == true"), Reloaded.bManualCooldownLap);
        IFileManager::Get().Delete(*TempIni, false, true);
    }

    // =========================================================================
    // 4. Future Replay Recording Hook (Zero-Alloc Ring Buffer & Event Capture)
    // =========================================================================
    {
        TourReplay::FTourFinishReplaySnapshot Snap;
        TourFinishChoreographyTestInternal::FMockReplaySubscriber Sub;

        TourReplay::FFinishReplayEvent CrossEv;
        CrossEv.TimestampS = 370.5;
        CrossEv.Kind = TourReplay::EFinishReplayEventKind::Crossing;
        CrossEv.Phase = EFinishPresentationPhase::GloryCrossing;
        CrossEv.CarIndex = 0;
        CrossEv.Rank = 1;
        CrossEv.RawFinishTimeS = 370.488;
        CrossEv.SpeedKph = 248.5;
        Snap.RecordEvent(CrossEv);
        Sub.OnFinishReplayEvent(CrossEv, Snap);

        TourReplay::FFinishReplayEvent PhaseEv = CrossEv;
        PhaseEv.TimestampS = 372.0;
        PhaseEv.Kind = TourReplay::EFinishReplayEventKind::PhaseChanged;
        PhaseEv.Phase = EFinishPresentationPhase::CooldownSweep;
        Snap.RecordEvent(PhaseEv);
        Sub.OnFinishReplayEvent(PhaseEv, Snap);

        // Push 600 samples (> 512 capacity) to verify wraparound without overflow.
        for (int32 I = 0; I < 600; ++I)
        {
            TourReplay::FFinishReplayPoseSample Pose;
            Pose.TimestampS = 370.5 + double(I) * Dt60;
            Pose.SpeedKph = 248.5 - double(I) * 0.2;
            Pose.Gear = 5;
            Pose.EngineRpm = 7200.0;
            Pose.Phase = EFinishPresentationPhase::GloryCrossing;
            Snap.RecordPose(Pose);
            Sub.OnFinishReplayPose(Pose);
        }

        TestTrue(TEXT("Replay snapshot recorded crossing metadata"),
            Snap.bHasCrossing && Snap.CrossingRank == 1 && FMath::IsNearlyEqual(Snap.CrossingSpeedKph, 248.5, 1e-3));
        TestEqual(TEXT("Replay snapshot recorded 2 events"), Snap.EventCount(), 2);
        TestEqual(TEXT("Replay pose ring caps at PoseCapacity (512)"), Snap.PoseCount(), TourReplay::FTourFinishReplaySnapshot::PoseCapacity);
        TestTrue(TEXT("Replay ring oldest sample wrapped cleanly to sample 88"),
            FMath::IsNearlyEqual(Snap.GetPose(0).TimestampS, 370.5 + 88.0 * Dt60, 1e-4));
        TestEqual(TEXT("Subscriber received all event & pose callbacks"), Sub.Events.Num() == 2 && Sub.PoseCallbacks == 600, true);
    }

    // =========================================================================
    // 5. Qualifying PB Non-Blocking Badge + Spectate Non-Leader 8s Wait Cap
    // =========================================================================
    {
        FQualifyingPbBannerState Pb;
        Pb.Trigger(118.412);
        TestTrue(TEXT("Quali PB active on trigger"), Pb.bActive);
        for (int32 I = 0; I < 30; ++I) Pb.Step(Dt60); // 0.50 s
        TestTrue(TEXT("Quali PB full alpha mid-hold"), FMath::IsNearlyEqual(Pb.Alpha, 1.0f, 1e-3f));
        for (int32 I = 0; I < 96; ++I) Pb.Step(Dt60); // +1.60 s -> 2.10 s total
        TestFalse(TEXT("Quali PB clears cleanly after 2.0s"), Pb.bActive);
        TestEqual(TEXT("Quali PB text formatted cleanly"),
            FormatQualifyingPbBannerText(118.412), FString(TEXT("NEW BEST LAP \u00B7 1:58.412")));

        // Spectate: leader crosses while focused car is still racing -> non-blocking banner up to 8.0 s.
        FFinishPresentationState Spec;
        FFinishStepInput SpecIn;
        SpecIn.bSpectateMode = true;
        SpecIn.bLeaderFinished = true;
        SpecIn.bFocusedCarFinished = false;
        SpecIn.CrossingRank = 4;

        StepFinishPresentation(Spec, 0.5, SpecIn);
        TestEqual(TEXT("Spectate stays Racing while waiting for focused car"), Spec.Phase, EFinishPresentationPhase::Racing);
        TestTrue(TEXT("Spectate shows LEADER FINISHED banner"), Spec.bLeaderFinishedBannerActive);
        TestTrue(TEXT("Spectate plays leader finish chime"), Spec.bTriggerCheckeredChime);

        // Advance to 7.5 s: still waiting cleanly.
        for (int32 I = 0; I < 28; ++I) StepFinishPresentation(Spec, 0.25, SpecIn);
        TestEqual(TEXT("Spectate still waiting at 7.5s"), Spec.Phase, EFinishPresentationPhase::Racing);
        TestTrue(TEXT("Spectate banner still active at 7.5s"), Spec.bLeaderFinishedBannerActive);

        // Advance past 8.0 s cap -> automatically enters broadcast GloryCrossing!
        for (int32 I = 0; I < 4; ++I) StepFinishPresentation(Spec, 0.25, SpecIn);
        TestEqual(TEXT("Spectate transitions to GloryCrossing at 8.0s timeout cap"), Spec.Phase, EFinishPresentationPhase::GloryCrossing);
        TestFalse(TEXT("Leader banner clears once GloryCrossing starts"), Spec.bLeaderFinishedBannerActive);

        // Complete broadcast ~4.2 s sequence -> ResultsLive.
        for (int32 I = 0; I < 280; ++I) StepFinishPresentation(Spec, Dt60, SpecIn);
        TestEqual(TEXT("Spectate completes broadcast sequence into ResultsLive"), Spec.Phase, EFinishPresentationPhase::ResultsLive);
    }

    // =========================================================================
    // 6. Headless / CI / Automation ShouldRunInteractiveFinishSequence() Guard
    // =========================================================================
    {
        FFinishSequenceGuardInput Valid;
        Valid.RouteLengthCm = 589100.0;
        Valid.ActiveLapGoal = 3;
        Valid.AutoLapGoal = 0;
        Valid.bUsesFiniteLaps = true;
        TestTrue(TEXT("Valid interactive finite race returns true"), ShouldRunInteractiveFinishSequence(Valid));

        auto CheckBlocked = [&](const TCHAR* Name, TFunctionRef<void(FFinishSequenceGuardInput&)> Mutate)
        {
            FFinishSequenceGuardInput G = Valid;
            Mutate(G);
            TestFalse(Name, ShouldRunInteractiveFinishSequence(G));
        };
        CheckBlocked(TEXT("Blocked for participant car"), [](auto& G) { G.bParticipantCar = true; });
        CheckBlocked(TEXT("Blocked in menu"), [](auto& G) { G.bMenu = true; });
        CheckBlocked(TEXT("Blocked on straight"), [](auto& G) { G.bStraight = true; });
        CheckBlocked(TEXT("Blocked with zero route length"), [](auto& G) { G.RouteLengthCm = 0.0; });
        CheckBlocked(TEXT("Blocked with ActiveLapGoal == 0"), [](auto& G) { G.ActiveLapGoal = 0; });
        CheckBlocked(TEXT("Blocked with AutoLapGoal > 0 (-TourAILaps)"), [](auto& G) { G.AutoLapGoal = 2; });
        CheckBlocked(TEXT("Blocked in Qualifying (!UsesFiniteLaps)"), [](auto& G) { G.bUsesFiniteLaps = false; });
        CheckBlocked(TEXT("Blocked for bTest (-TourSmoke)"), [](auto& G) { G.bTest = true; });
        CheckBlocked(TEXT("Blocked for bProbe"), [](auto& G) { G.bProbe = true; });
        CheckBlocked(TEXT("Blocked for bLapTest"), [](auto& G) { G.bLapTest = true; });
        CheckBlocked(TEXT("Blocked for bPhoto"), [](auto& G) { G.bPhoto = true; });
        CheckBlocked(TEXT("Blocked for bStraightTest"), [](auto& G) { G.bStraightTest = true; });
        CheckBlocked(TEXT("Blocked for GUsingNullRHI"), [](auto& G) { G.bNullRHI = true; });
        CheckBlocked(TEXT("Blocked for GIsAutomationTesting"), [](auto& G) { G.bAutomationTesting = true; });
        CheckBlocked(TEXT("Blocked for FApp::IsUnattended()"), [](auto& G) { G.bUnattended = true; });
        CheckBlocked(TEXT("Blocked for -TourSkipFinishCinematics"), [](auto& G) { G.bSkipFinishCinematicsCli = true; });
    }

    // =========================================================================
    // 7. English-Only In-Race HUD Under zh-CN + Bilingual Results & BRAKE Cue Suppression
    // =========================================================================
    {
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

        const FString InRaceStrings[] = {
            TourHudLayout::FormatCheckeredBannerText(false, 1),
            TourHudLayout::FormatCheckeredBannerText(true, 1),
            FormatQualifyingPbBannerText(118.412),
            FString(FormatSpectateLeaderFinishedBannerText()),
            FString(FormatFinishSkipLabel()),
            FString(FormatManualCooldownResultsLabel()),
            FString(FormatManualCooldownTagLabel()),
        };
        for (const FString& Str : InRaceStrings)
        {
            TestFalse(*FString::Printf(TEXT("Zero CJK on in-race HUD under zh-CN: %s"), *Str),
                TourFinishChoreographyTestInternal::ContainsCjkCharacters(Str));
        }

        // Post-race Results overlay MUST remain bilingual zh-CN!
        TestTrue(TEXT("Results headline is zh-CN under zh-CN language"),
            TourFinishChoreographyTestInternal::ContainsCjkCharacters(TourRaceResults::FormatHeadline(false, 1)));
        TestTrue(TEXT("Results RaceAgain button is zh-CN under zh-CN language"),
            TourFinishChoreographyTestInternal::ContainsCjkCharacters(TourRaceResults::ButtonLabel(TourRaceResults::EButton::RaceAgain)));

        // BRAKE cue MUST be suppressed immediately when bFinishSequenceActive == true!
        FTourTelemetry Tel;
        Tel.bHasValidSample = true;
        Tel.SampleStaleS = 0.0;
        Tel.SignedSpeedKph = 240.0;
        TourDrive::FBrakeCue ActiveCue;
        ActiveCue.bBrake = true;
        ActiveCue.Turn = 1;
        ActiveCue.TargetKph = 120.0;
        ActiveCue.MarginM = -8.0;
        ActiveCue.DistanceToCornerM = 50.0;
        const double Ratios[6] = {2.9, 2.1, 1.6, 1.3, 1.05, 0.88};
        const TourUI::FAssistTelemetryView Assists = TourUI::EvaluateAssistTelemetryView(Tel, true);

        const TourUI::FBottomHudV4View RacingView = TourUI::EvaluateBottomHudV4View(
            Tel, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            ActiveCue, 240.0, 0.0f, 0.34, 3.8, Ratios, 8600.0, Assists, /*bFinishSequenceActive=*/false);
        const TourUI::FBottomHudV4View FinishView = TourUI::EvaluateBottomHudV4View(
            Tel, ETourVehicleId::HuracanGt3, true, true, false, true, true,
            ActiveCue, 240.0, 0.0f, 0.34, 3.8, Ratios, 8600.0, Assists, /*bFinishSequenceActive=*/true);
        TestTrue(TEXT("BRAKE cue allowed during Racing"), RacingView.bCueAllowed && RacingView.bCueBraking);
        TestFalse(TEXT("BRAKE cue suppressed immediately during Finish sequence"), FinishView.bCueAllowed || FinishView.bCueBraking);
    }

    // =========================================================================
    // 8. Camera Glory Sweep & Audio CheckeredFlag / NewBestLap / Warm LPF Sanity
    // =========================================================================
    {
        FTourChaseCamera CamBase, CamSweep, CamHood;
        CamBase.SetVehicle(ETourVehicleId::HuracanGt3);
        CamSweep.SetVehicle(ETourVehicleId::HuracanGt3);
        CamHood.SetVehicle(ETourVehicleId::HuracanGt3);
        CamHood.View = FTourChaseCamera::EView::Hood;

        FTourChaseCamera::FContext CtxBase;
        FTourChaseCamera::FContext CtxSweep;
        CtxSweep.FinishSweepAlpha = 1.0;
        CtxSweep.FinishOrbitDeg = 38.0;
        CtxSweep.FinishExtraArmCm = 190.0;
        CtxSweep.FinishExtraHeightCm = 55.0;
        CtxSweep.FinishTargetFovDeg = 62.0;

        CamBase.Update(Dt60, FVector(30., 0., 0.), 0., 0., 0., {}, CtxBase);
        CamSweep.Update(Dt60, FVector(30., 0., 0.), 0., 0., 0., {}, CtxSweep);
        CamHood.Update(Dt60, FVector(30., 0., 0.), 0., 0., 0., {}, CtxSweep);

        TestTrue(TEXT("Finish sweep pulls arm back and lifts camera"),
            CamSweep.Offset.Size() > CamBase.Offset.Size() + 140.0 && CamSweep.Offset.Z > CamBase.Offset.Z + 40.0);
        TestTrue(TEXT("Finish sweep tightens FOV to 62 deg"), FMath::IsNearlyEqual(CamSweep.Fov, 62.0, 0.5));
        TestTrue(TEXT("Finish sweep orbits +38 deg"), FMath::IsNearlyEqual(CamSweep.Aim.Yaw, 38.0, 1.0));
        TestTrue(TEXT("Finish sweep smoothly pulls Hood view behind car"), CamHood.Offset.X < -200.0);

        // Audio: CheckeredFlag & NewBestLap chimes render finite non-zero energy on UIAndRaceSignals,
        // and warm LPF attenuates high-frequency energy smoothly without NaN/Inf.
        TourAudio::FAudioMixerGraph Mixer;
        Mixer.Init(48000.f);
        TourAudio::FStartToneVoice Tone;
        Tone.Init(48000.f);

        auto VerifyToneKind = [&](TourSound::EStartToneKind Kind, const TCHAR* Label)
        {
            TourSound::FStartToneEvent Ev;
            Ev.EventId = 1;
            Ev.Kind = Kind;
            Ev.Gain = 0.9f;
            Tone.Trigger(Ev);
            float Peak = 0.f;
            bool bAllFinite = true;
            for (int32 B = 0; B < 400; ++B)
            {
                Mixer.BeginSubBlock(32);
                Tone.RenderSubBlock(Mixer, 32);
                float Out[64] = {};
                Mixer.MixSubBlock(32, 1.f, 1.f, Out, 0.f);
                for (float Smp : Out)
                {
                    if (!FMath::IsFinite(Smp)) bAllFinite = false;
                    Peak = FMath::Max(Peak, FMath::Abs(Smp));
                }
            }
            TestTrue(FString::Printf(TEXT("%s renders finite non-zero chime"), Label), bAllFinite && Peak > 0.02f && Peak <= 1.0f);
        };
        VerifyToneKind(TourSound::EStartToneKind::CheckeredFlag, TEXT("CheckeredFlag"));
        VerifyToneKind(TourSound::EStartToneKind::NewBestLap, TEXT("NewBestLap"));

        // Verify warm 1st-order LPF at alpha=1.0 (~2.0 kHz) noticeably attenuates an 8 kHz test tone vs alpha=0.0.
        auto MeasureToneRms = [&](float LpfAlpha) -> float
        {
            TourAudio::FAudioMixerGraph M;
            M.Init(48000.f);
            double Phase = 0.0;
            double SumSq = 0.0;
            int32 Samples = 0;
            for (int32 B = 0; B < 100; ++B)
            {
                M.BeginSubBlock(32);
                auto& Ego = M.Bus(TourSound::EAudioBus::EgoPowertrain);
                for (int32 I = 0; I < 32; ++I)
                {
                    const float V = 0.3f * FMath::Sin(float(2.0 * UE_DOUBLE_PI * Phase));
                    Phase += 8000.0 / 48000.0;
                    Ego.BufL[I] = V;
                    Ego.BufR[I] = V;
                }
                float Out[64] = {};
                M.MixSubBlock(32, 1.f, 1.f, Out, LpfAlpha);
                if (B >= 20)
                {
                    for (int32 I = 0; I < 64; ++I) SumSq += double(Out[I]) * double(Out[I]);
                    Samples += 64;
                }
            }
            return FMath::Sqrt(float(SumSq / double(FMath::Max(1, Samples))));
        };
        const float OpenRms = MeasureToneRms(0.0f);
        const float WarmRms = MeasureToneRms(1.0f);
        TestTrue(TEXT("Warm 2.0 kHz LPF strongly attenuates 8 kHz content (> 6 dB)"),
            OpenRms > 0.05f && WarmRms < OpenRms * 0.45f);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
