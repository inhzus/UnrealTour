#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAudioTypes.h"
#include "TourSound.h"
#include "../Rendering/TourExhaustBackfire.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include <type_traits>

#if WITH_DEV_AUTOMATION_TESTS

// Wave 0 GT3 Powertrain Audio Redesign Contract & Zero-Regression Suite (Bot Item 421):
// Verifies:
//  1. Trivially-copyable POD static_asserts & downward-compatible defaults on TourSound::FFrame,
//     TourSound::FRivalFrame, TourSound::FWheelTelemetry, and TourUltra::FOutput.
//  2. Exact 1:1 enum parity between TourSound::EShiftPhase and TourUltra::EShiftAudioPhase.
//  3. All 7 read-only 960 Hz UltraDrive::FOutput powertrain telemetry fields across all 5 GT3 ICE cars
//     (positive drive, start-hold neutral free-rev, overrun engine braking, upshift cut->engage,
//      downshift blip->sync, ShiftEventCounter monotonicity).
//  4. TourExhaustBackfire Option A BackfireEventId strict monotonicity (including rapid-cascade
//     dark-gap blanking metadata & Reset() non-decreasing guarantee) with 0 EV triggers.
//  5. Xiaomi SU7 Ultra EV zero-regression & zero-change invariant across physics, backfire, and audio.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGt3AudioWave0ContractTest, "UnrealTour.Audio.Gt3Wave0Contracts",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGt3AudioWave0ContractTest::RunTest(const FString&)
{
    using namespace TourUltra;

    // 1. POD & Enum Contract Static Assertions
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "TourSound::FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "TourSound::FRivalFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>, "TourSound::FWheelTelemetry must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourUltra::FOutput>, "TourUltra::FOutput must remain trivially copyable");

    static_assert(uint8(TourSound::EShiftPhase::None) == uint8(EShiftAudioPhase::None), "ShiftPhase::None parity");
    static_assert(uint8(TourSound::EShiftPhase::UpshiftCut) == uint8(EShiftAudioPhase::UpshiftCut), "ShiftPhase::UpshiftCut parity");
    static_assert(uint8(TourSound::EShiftPhase::UpshiftEngage) == uint8(EShiftAudioPhase::UpshiftEngage), "ShiftPhase::UpshiftEngage parity");
    static_assert(uint8(TourSound::EShiftPhase::DownshiftBlip) == uint8(EShiftAudioPhase::DownshiftBlip), "ShiftPhase::DownshiftBlip parity");
    static_assert(uint8(TourSound::EShiftPhase::DownshiftSync) == uint8(EShiftAudioPhase::DownshiftSync), "ShiftPhase::DownshiftSync parity");

    // Verify downward-compatible default field values on FFrame & FRivalFrame.
    {
        const TourSound::FFrame DefaultFrame;
        TestEqual(TEXT("FFrame default EngineTorqueNorm == -1 (legacy fallback sentinel)"), DefaultFrame.EngineTorqueNorm, -1.f);
        TestEqual(TEXT("FFrame default SignedDrivelineTorqueNorm == 0"), DefaultFrame.SignedDrivelineTorqueNorm, 0.f);
        TestEqual(TEXT("FFrame default EngineThrottleActual == -1 (legacy fallback sentinel)"), DefaultFrame.EngineThrottleActual, -1.f);
        TestEqual(TEXT("FFrame default ClutchEngagement == 1"), DefaultFrame.ClutchEngagement, 1.f);
        TestEqual(TEXT("FFrame default ShaftRpm == 0"), DefaultFrame.ShaftRpm, 0.f);
        TestEqual(TEXT("FFrame default RpmRatePerSec == 0"), DefaultFrame.RpmRatePerSec, 0.f);
        TestEqual(TEXT("FFrame default ShiftPhase == 0"), DefaultFrame.ShiftPhase, uint8(0u));
        TestEqual(TEXT("FFrame default ShiftPhaseProgress == 0"), DefaultFrame.ShiftPhaseProgress, 0.f);
        TestEqual(TEXT("FFrame default ShiftEventCounter == 0"), DefaultFrame.ShiftEventCounter, 0u);
        TestEqual(TEXT("FFrame default bTcIgnitionCutPulse == 0"), DefaultFrame.bTcIgnitionCutPulse, uint8(0u));
        TestEqual(TEXT("FFrame default TcDriveCut == 0"), DefaultFrame.TcDriveCut, 0.f);
        TestEqual(TEXT("FFrame default BackfireEventId == 0"), DefaultFrame.BackfireEventId, 0u);
        TestEqual(TEXT("FFrame default BackfireTriggerKind == 0"), DefaultFrame.BackfireTriggerKind, uint8(0u));
        TestEqual(TEXT("FFrame default BackfireIntensity == 0"), DefaultFrame.BackfireIntensity, 0.f);

        const TourSound::FRivalFrame DefaultRival;
        TestEqual(TEXT("FRivalFrame default EngineTorqueNorm == -1"), DefaultRival.EngineTorqueNorm, -1.f);
        TestEqual(TEXT("FRivalFrame default ShiftPhase == 0"), DefaultRival.ShiftPhase, uint8(0u));
        TestEqual(TEXT("FRivalFrame default ShiftEventCounter == 0"), DefaultRival.ShiftEventCounter, 0u);
        TestEqual(TEXT("FRivalFrame default BackfireEventId == 0"), DefaultRival.BackfireEventId, 0u);
    }

    auto RunStep = [](FVehicleState& VS, double SpeedMps, double Pedal, double Brake, double Dt) -> FOutput
    {
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{};
            C[I].LoadN = 3300.;
            C[I].SpeedMps = SpeedMps;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].MeanGripN = -1.;
            C[I].Wetness = 0.;
        }
        FBattery Pack;
        return Step(C, SpeedMps, Pedal, Brake, Pack, &VS, Dt);
    };

    // 2. Verify all 7 UltraDrive::FOutput Wave 0 telemetry fields across all 5 GT3 ICE profiles
    const ETourVehicleId AllGt3Ids[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3
    };

    constexpr double Dt960 = 1.0 / 960.0;

    for (ETourVehicleId VehId : AllGt3Ids)
    {
        const FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(VehId));
        const FString Name(TourVehicleRegistry::GetVehicleSpec(VehId).Id);

        // 2a. Positive WOT drive vs neutral start-hold free-rev vs off-throttle overrun
        {
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bManualShiftMode = true;
            VS.Gear = 3;
            VS.PendingGear = 3;
            VS.ClutchEngagement = 1.0;
            const double SpeedMps = 42.0;
            // Compute synchronous shaft RPM for 3rd gear so clutch starts matched.
            const double RearR = Prof.WheelRadiusForCorner(2);
            const double SyncRpm = (SpeedMps / RearR) * Prof.GearRatios[2] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
            VS.EngineRpm = SyncRpm;

            FOutput DriveOut;
            for (int32 K = 0; K < 80; ++K)
            {
                DriveOut = RunStep(VS, SpeedMps, 1.0, 0.0, Dt960);
            }
            TestTrue(FString::Printf(TEXT("%s WOT drive: SignedDrivelineTorqueNm > 100 (%.1f), EngineThrottleActual > 0.85 (%.3f), ShaftRpm > 2000 (%.0f), ShiftPhase == None"),
                *Name, DriveOut.SignedDrivelineTorqueNm, DriveOut.EngineThrottleActual, DriveOut.ShaftRpm),
                FMath::IsFinite(DriveOut.SignedDrivelineTorqueNm) && DriveOut.SignedDrivelineTorqueNm > 100.0
                && FMath::IsFinite(DriveOut.EngineThrottleActual) && DriveOut.EngineThrottleActual > 0.85
                && FMath::IsFinite(DriveOut.ShaftRpm) && DriveOut.ShaftRpm > 2000.0
                && FMath::IsFinite(DriveOut.RpmRatePerSec)
                && DriveOut.ShiftPhase == uint8(EShiftAudioPhase::None)
                && FMath::IsNearlyEqual(DriveOut.ShiftPhaseProgress, 0.f, 1e-6f));

            // Lift off throttle at speed -> signed driveline torque must become strictly negative (engine braking overrun).
            FOutput OverrunOut;
            for (int32 K = 0; K < 120; ++K)
            {
                OverrunOut = RunStep(VS, SpeedMps, 0.0, 0.0, Dt960);
            }
            TestTrue(FString::Printf(TEXT("%s overrun: SignedDrivelineTorqueNm < -10 (%.1f), EngineThrottleActual < 0.05 (%.3f), Clutch > 0.8 (%.2f)"),
                *Name, OverrunOut.SignedDrivelineTorqueNm, OverrunOut.EngineThrottleActual, OverrunOut.ClutchEngagement),
                OverrunOut.SignedDrivelineTorqueNm < -10.0
                && OverrunOut.EngineThrottleActual < 0.05
                && OverrunOut.ClutchEngagement > 0.8
                && OverrunOut.ShiftPhase == uint8(EShiftAudioPhase::None));

            // Standing-start hold free-rev -> clutch open, SignedDrivelineTorqueNm == 0, positive dRPM/dt.
            FVehicleState HoldVS;
            HoldVS.ApplyProfile(Prof);
            HoldVS.bStartHold = true;
            HoldVS.EngineRpm = Prof.IdleRpm + 200.0;
            FOutput HoldOut;
            for (int32 K = 0; K < 40; ++K)
            {
                HoldOut = RunStep(HoldVS, 0.0, 1.0, 0.0, Dt960);
            }
            TestTrue(FString::Printf(TEXT("%s start-hold free-rev: Clutch==0, SignedDrivelineTorqueNm==0, RpmRatePerSec>500 (%.0f), ThrActual>0.6 (%.2f)"),
                *Name, HoldOut.RpmRatePerSec, HoldOut.EngineThrottleActual),
                FMath::IsNearlyEqual(HoldOut.ClutchEngagement, 0.0, 1e-6)
                && FMath::IsNearlyEqual(HoldOut.SignedDrivelineTorqueNm, 0.0, 1e-6)
                && HoldOut.RpmRatePerSec > 500.0
                && HoldOut.EngineThrottleActual > 0.60
                && HoldOut.ShiftPhase == uint8(EShiftAudioPhase::None));
        }

        // 2b. Full Upshift Cut -> UpshiftEngage -> None & Downshift Blip -> DownshiftSync -> None
        {
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bManualShiftMode = true;
            VS.Gear = 3;
            VS.PendingGear = 3;
            VS.ClutchEngagement = 1.0;
            VS.EngineRpm = Prof.UpshiftRpm - 250.0;
            const double RearR = Prof.WheelRadiusForCorner(2);
            const double SpeedUpMps = (VS.EngineRpm * (2.0 * UE_DOUBLE_PI / 60.0)) * RearR / (Prof.GearRatios[2] * Prof.FinalDrive);

            // Warm up throttle briefly
            for (int32 K = 0; K < 30; ++K) RunStep(VS, SpeedUpMps, 1.0, 0.0, Dt960);

            const uint32 CounterBeforeUp = uint32(FMath::Max(0, VS.ShiftEvents));
            VS.PendingShiftRequest = 1;

            bool bSawUpshiftCut = false;
            bool bSawUpshiftEngage = false;
            bool bReturnedToNoneAfterUp = false;
            bool bCutHadZeroDrivelineAndNegRate = false;
            float MaxCutProg = -1.f;
            float MaxEngageProg = -1.f;
            bool bCutProgMonotonic = true;
            bool bEngageProgMonotonic = true;
            uint32 CounterAfterUp = CounterBeforeUp;

            for (int32 K = 0; K < 160; ++K) // ~166 ms @ 960 Hz
            {
                const FOutput O = RunStep(VS, SpeedUpMps, 1.0, 0.0, Dt960);
                if (O.ShiftPhase == uint8(EShiftAudioPhase::UpshiftCut))
                {
                    bSawUpshiftCut = true;
                    if (O.ShiftPhaseProgress + 1e-5f < MaxCutProg) bCutProgMonotonic = false;
                    MaxCutProg = FMath::Max(MaxCutProg, O.ShiftPhaseProgress);
                    if (FMath::IsNearlyEqual(O.SignedDrivelineTorqueNm, 0.0, 1e-6) && O.RpmRatePerSec < -100.0)
                    {
                        bCutHadZeroDrivelineAndNegRate = true;
                    }
                }
                else if (O.ShiftPhase == uint8(EShiftAudioPhase::UpshiftEngage))
                {
                    bSawUpshiftEngage = true;
                    if (O.ShiftPhaseProgress + 1e-5f < MaxEngageProg) bEngageProgMonotonic = false;
                    MaxEngageProg = FMath::Max(MaxEngageProg, O.ShiftPhaseProgress);
                    CounterAfterUp = O.ShiftEventCounter;
                }
                else if (bSawUpshiftEngage && O.ShiftPhase == uint8(EShiftAudioPhase::None))
                {
                    bReturnedToNoneAfterUp = true;
                    CounterAfterUp = O.ShiftEventCounter;
                }
            }

            TestTrue(FString::Printf(TEXT("%s upshift phases: cut=%d(mono=%d,cutPhysics=%d) engage=%d(mono=%d) done=%d counter %u->%u"),
                *Name, bSawUpshiftCut ? 1 : 0, bCutProgMonotonic ? 1 : 0, bCutHadZeroDrivelineAndNegRate ? 1 : 0,
                bSawUpshiftEngage ? 1 : 0, bEngageProgMonotonic ? 1 : 0, bReturnedToNoneAfterUp ? 1 : 0,
                CounterBeforeUp, CounterAfterUp),
                bSawUpshiftCut && bCutProgMonotonic && bCutHadZeroDrivelineAndNegRate
                && bSawUpshiftEngage && bEngageProgMonotonic && bReturnedToNoneAfterUp
                && CounterAfterUp == CounterBeforeUp + 1u);

            // Now safe downshift 4 -> 3 while braking: DownshiftBlip -> DownshiftSync -> None
            VS.ShiftCooldown = 0.0;
            const double SpeedDownMps = SpeedUpMps * 0.65;
            VS.EngineRpm = (SpeedDownMps / RearR) * Prof.GearRatios[3] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
            for (int32 K = 0; K < 20; ++K) RunStep(VS, SpeedDownMps, 0.0, 0.8, Dt960);

            VS.PendingShiftRequest = -1;
            bool bSawDownBlip = false;
            bool bSawDownSync = false;
            bool bReturnedToNoneAfterDown = false;
            bool bBlipHadThrottleAndPosRate = false;
            float MaxSyncProg = -1.f;
            bool bSyncProgMonotonic = true;
            uint32 CounterAfterDown = CounterAfterUp;

            for (int32 K = 0; K < 320; ++K) // ~333 ms @ 960 Hz (covers blip <=88 ms + sync 180 ms)
            {
                const FOutput O = RunStep(VS, SpeedDownMps, 0.0, 0.8, Dt960);
                if (O.ShiftPhase == uint8(EShiftAudioPhase::DownshiftBlip))
                {
                    bSawDownBlip = true;
                    if (O.EngineThrottleActual > 0.15 && O.RpmRatePerSec > 200.0)
                    {
                        bBlipHadThrottleAndPosRate = true;
                    }
                }
                else if (O.ShiftPhase == uint8(EShiftAudioPhase::DownshiftSync))
                {
                    bSawDownSync = true;
                    if (O.ShiftPhaseProgress + 1e-5f < MaxSyncProg) bSyncProgMonotonic = false;
                    MaxSyncProg = FMath::Max(MaxSyncProg, O.ShiftPhaseProgress);
                    CounterAfterDown = O.ShiftEventCounter;
                }
                else if (bSawDownSync && O.ShiftPhase == uint8(EShiftAudioPhase::None))
                {
                    bReturnedToNoneAfterDown = true;
                    CounterAfterDown = O.ShiftEventCounter;
                }
            }

            TestTrue(FString::Printf(TEXT("%s downshift phases: blip=%d(thr+rate=%d) sync=%d(mono=%d) done=%d counter %u->%u"),
                *Name, bSawDownBlip ? 1 : 0, bBlipHadThrottleAndPosRate ? 1 : 0,
                bSawDownSync ? 1 : 0, bSyncProgMonotonic ? 1 : 0, bReturnedToNoneAfterDown ? 1 : 0,
                CounterAfterUp, CounterAfterDown),
                bSawDownBlip && bBlipHadThrottleAndPosRate
                && bSawDownSync && bSyncProgMonotonic && bReturnedToNoneAfterDown
                && CounterAfterDown == CounterAfterUp + 1u);
        }
    }

    // 3. Xiaomi SU7 Ultra EV zero-change & zero-regression invariant
    {
        FVehicleState EvVS;
        EvVS.ApplyProfile(TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::Su7Ultra)));
        FOutput EvWot;
        for (int32 K = 0; K < 60; ++K)
        {
            EvWot = RunStep(EvVS, 30.0, 1.0, 0.0, Dt960);
        }
        FOutput EvRegen;
        for (int32 K = 0; K < 120; ++K)
        {
            EvRegen = RunStep(EvVS, 30.0, 0.0, 0.7, Dt960);
        }

        for (const FOutput* O : { &EvWot, &EvRegen })
        {
            TestEqual(TEXT("EV SignedDrivelineTorqueNm strictly 0"), O->SignedDrivelineTorqueNm, 0.0);
            TestEqual(TEXT("EV EngineThrottleActual strictly 0"), O->EngineThrottleActual, 0.0);
            TestEqual(TEXT("EV ShaftRpm strictly 0"), O->ShaftRpm, 0.0);
            TestEqual(TEXT("EV RpmRatePerSec strictly 0"), O->RpmRatePerSec, 0.0);
            TestEqual(TEXT("EV ShiftPhase strictly 0"), O->ShiftPhase, uint8(0u));
            TestEqual(TEXT("EV ShiftPhaseProgress strictly 0"), O->ShiftPhaseProgress, 0.f);
            TestEqual(TEXT("EV ShiftEventCounter strictly 0"), O->ShiftEventCounter, 0u);
        }
        TestTrue(FString::Printf(TEXT("EV WOT drive (%.1f N) & regen (%.1f N) remain fully active"), EvWot.DriveN, EvRegen.RegenN),
            EvWot.DriveN > 1000.0 && EvRegen.RegenN > 100.0);

        // Verify EV BackfireController never emits BackfireEventId > 0.
        TourExhaustBackfire::FTourExhaustBackfireController EvBf;
        EvBf.Configure(ETourVehicleId::Su7Ultra, 42u);
        EvBf.PreheatExhaust(1.0f);
        TestFalse(TEXT("EV backfire explicit Trigger() returns false"),
            EvBf.Trigger(TourExhaustBackfire::ETriggerKind::DownshiftAutoBlip, 1.0f));
        TourExhaustBackfire::FTourExhaustBackfireTelemetry EvTel;
        EvTel.Rpm = 18000.f; EvTel.RedlineRpm = 27200.f; EvTel.Throttle = 1.f; EvTel.bPhysicsGearbox = false;
        const TourExhaustBackfire::FTourExhaustBackfireEval EvEval = EvBf.Step(EvTel, 0.016f);
        TestEqual(TEXT("EV BackfireEventId strictly 0"), EvBf.GetBackfireEventId(), 0u);
        TestEqual(TEXT("EV Eval.BackfireEventId strictly 0"), EvEval.BackfireEventId, 0u);
        TestEqual(TEXT("EV LastTriggerIntensity strictly 0"), EvBf.GetLastTriggerIntensity(), 0.0f);
    }

    // 4. TourExhaustBackfire Option A BackfireEventId monotonicity & dark-gap event metadata contract
    {
        using namespace TourExhaustBackfire;
        FTourExhaustBackfireController Ctrl;
        Ctrl.Configure(ETourVehicleId::HuracanGt3, 1337u);
        TestEqual(TEXT("Fresh GT3 BackfireEventId starts at 0"), Ctrl.GetBackfireEventId(), 0u);
        TestEqual(TEXT("Fresh GT3 LastTriggerIntensity starts at 0"), Ctrl.GetLastTriggerIntensity(), 0.0f);

        // First trigger -> ID == 1, EventTriggerKind == DownshiftAutoBlip, EventIntensity > 0
        TestTrue(TEXT("First trigger succeeds"), Ctrl.Trigger(ETriggerKind::DownshiftAutoBlip, 1.05f, true));
        const FTourExhaustBackfireEval Eval1 = Ctrl.EvaluateCurrent();
        TestEqual(TEXT("BackfireEventId increments to 1"), Ctrl.GetBackfireEventId(), 1u);
        TestEqual(TEXT("Eval1.BackfireEventId == TriggerCount == 1"), Eval1.BackfireEventId, 1u);
        TestEqual(TEXT("Eval1.EventTriggerKind == DownshiftAutoBlip"), uint8(Eval1.EventTriggerKind), uint8(ETriggerKind::DownshiftAutoBlip));
        TestTrue(TEXT("Eval1.EventIntensity matches LastTriggerIntensity (~1.05)"),
            FMath::IsNearlyEqual(Eval1.EventIntensity, 1.05f, 1e-4f)
            && FMath::IsNearlyEqual(Ctrl.GetLastTriggerIntensity(), 1.05f, 1e-4f));

        // Rapid-cascade second trigger while flash 1 is still luminous (< 160 ms) -> enters -20 ms dark gap
        // (Eval.bActive == false), yet BackfireEventId MUST increment to 2 and preserve kind/intensity!
        TestTrue(TEXT("Rapid-cascade second trigger succeeds"), Ctrl.Trigger(ETriggerKind::UpshiftIgnitionCut, 0.92f, true));
        const FTourExhaustBackfireEval Eval2 = Ctrl.EvaluateCurrent();
        TestFalse(TEXT("Rapid-cascade dark-gap blanks visual flash initially"), Eval2.bActive);
        TestEqual(TEXT("BackfireEventId strictly increments to 2 during dark gap"), Ctrl.GetBackfireEventId(), 2u);
        TestEqual(TEXT("Eval2.BackfireEventId == 2 during dark gap"), Eval2.BackfireEventId, 2u);
        TestEqual(TEXT("Eval2.EventTriggerKind preserved as UpshiftIgnitionCut during dark gap"),
            uint8(Eval2.EventTriggerKind), uint8(ETriggerKind::UpshiftIgnitionCut));
        TestTrue(TEXT("Eval2.EventIntensity preserves damped positive intensity during dark gap"),
            Eval2.EventIntensity > 0.25f && FMath::IsNearlyEqual(Eval2.EventIntensity, Ctrl.GetLastTriggerIntensity(), 1e-4f));

        // Reset() must extinguish active flash and clear LastTriggerKind/Intensity, while keeping BackfireEventId strictly monotonic!
        Ctrl.Reset();
        const FTourExhaustBackfireEval AfterReset = Ctrl.EvaluateCurrent();
        TestFalse(TEXT("Reset extinguishes flash"), AfterReset.bActive);
        TestEqual(TEXT("Reset preserves monotonic BackfireEventId == 2 (never decreases)"), Ctrl.GetBackfireEventId(), 2u);
        TestEqual(TEXT("AfterReset.BackfireEventId == 2"), AfterReset.BackfireEventId, 2u);
        TestEqual(TEXT("Reset clears EventTriggerKind to None"), uint8(AfterReset.EventTriggerKind), uint8(ETriggerKind::None));
        TestEqual(TEXT("Reset clears EventIntensity to 0"), AfterReset.EventIntensity, 0.0f);

        // Trigger after Reset() continues monotonically to 3
        TestTrue(TEXT("Post-reset trigger succeeds"), Ctrl.Trigger(ETriggerKind::LiftOffOverrunPop, 0.80f, false));
        TestEqual(TEXT("Post-reset BackfireEventId increments monotonically to 3"), Ctrl.GetBackfireEventId(), 3u);
    }

    // 5. Audio FVoice zero-regression smoke with Wave 0 populated FFrame (both GT3 ICE and SU7 Ultra EV)
    {
        constexpr float Rate = 48000.f;
        constexpr int32 Block = 512;
        TArray<float> BufA;
        TArray<float> BufB;
        BufA.SetNumZeroed(Block * 2);
        BufB.SetNumZeroed(Block * 2);

        // Verify EV render is bit-identical with default Wave 0 fields.
        TourSound::FVoice EvVoice1(Rate);
        TourSound::FVoice EvVoice2(Rate);
        TourSound::FFrame EvFrame;
        EvFrame.Profile = TourSound::EVehicleProfile::EV_SU7Ultra;
        EvFrame.Master = 1.f; EvFrame.Engine = 1.f;
        EvFrame.SpeedKph = 180.f; EvFrame.Throttle = 0.85f;
        EvFrame.MotorRpm = 14500.f; EvFrame.MotorLoad = 0.78f; EvFrame.RegenLoad = 0.f;
        EvVoice1.Render(EvFrame, BufA.GetData(), Block);
        EvVoice2.Render(EvFrame, BufB.GetData(), Block);
        bool bEvIdentical = true;
        bool bEvFinite = true;
        for (int32 I = 0; I < Block * 2; ++I)
        {
            bEvFinite &= FMath::IsFinite(BufA[I]);
            if (BufA[I] != BufB[I]) bEvIdentical = false;
        }
        TestTrue(TEXT("SU7 Ultra EV FVoice render stays deterministic and finite"), bEvIdentical && bEvFinite);

        // Verify GT3 ICE render stays finite & non-clipping when Wave 0 fields are populated.
        TourSound::FVoice Gt3Voice(Rate);
        TourSound::FFrame Gt3Frame;
        Gt3Frame.Profile = TourSound::EVehicleProfile::GT3_V10;
        Gt3Frame.Master = 1.f; Gt3Frame.Engine = 1.f;
        Gt3Frame.bPhysicsGearbox = true;
        Gt3Frame.Gear = 3; Gt3Frame.Rpm = 7400.f; Gt3Frame.RedlineRpm = 8600.f;
        Gt3Frame.SpeedKph = 165.f; Gt3Frame.Throttle = 1.f;
        Gt3Frame.EngineTorqueNorm = 0.92f;
        Gt3Frame.SignedDrivelineTorqueNorm = 0.88f;
        Gt3Frame.EngineThrottleActual = 0.98f;
        Gt3Frame.ClutchEngagement = 1.f;
        Gt3Frame.ShaftRpm = 7380.f;
        Gt3Frame.RpmRatePerSec = 4200.f;
        Gt3Frame.ShiftPhase = uint8(TourSound::EShiftPhase::None);
        Gt3Frame.ShiftPhaseProgress = 0.f;
        Gt3Frame.ShiftEventCounter = 3u;
        Gt3Frame.bTcIgnitionCutPulse = 1u;
        Gt3Frame.TcDriveCut = 0.25f;
        Gt3Frame.BackfireEventId = 2u;
        Gt3Frame.BackfireTriggerKind = uint8(TourExhaustBackfire::ETriggerKind::UpshiftIgnitionCut);
        Gt3Frame.BackfireIntensity = 0.95f;
        Gt3Voice.Render(Gt3Frame, BufA.GetData(), Block);
        float Peak = 0.f;
        bool bGt3Finite = true;
        for (int32 I = 0; I < Block * 2; ++I)
        {
            bGt3Finite &= FMath::IsFinite(BufA[I]);
            Peak = FMath::Max(Peak, FMath::Abs(BufA[I]));
        }
        TestTrue(FString::Printf(TEXT("GT3 FVoice with Wave 0 fields renders cleanly (finite=%d, peak=%.4f < 0.885)"),
            bGt3Finite ? 1 : 0, Peak),
            bGt3Finite && Peak > 1e-4f && Peak < 0.885f);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
