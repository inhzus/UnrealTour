#include "TourAssists.h"
#include "TourBrakeAero.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourBrakeSurface.h"
#include "TourCollisionModel.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysicsWaveA1Test, "UnrealTour.Drive.PhysicsWaveA1",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysicsWaveA1Test::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR WAVEA1 %s"), *Line);
    };

    const ETourVehicleId AllGt3Ids[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    // =========================================================================
    // 1. [P0-2] Mid-Race Live Settings Update NEVER Calls State.Reset()
    // =========================================================================
    {
        const ETourVehicleId LiveTestIds[3] = {
            ETourVehicleId::Su7Ultra,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::Porsche992Gt3R,
        };
        for (const ETourVehicleId Id : LiveTestIds)
        {
            TourSettings::FTourSettings BaseCfg;
            TourSettings::ResetToDefaults(BaseCfg);
            FVehicleState VS;
            VS.Profile = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Id));
            TourSettings::InitializePhysics(BaseCfg, VS);

            // Populate realistic mid-race dynamic state at ~250 km/h in 5th gear.
            VS.Gear = 5;
            VS.PendingGear = 5;
            VS.EngineRpm = 6850.0;
            VS.TurboBoostNorm = 0.88;
            for (int32 I = 0; I < 4; ++I)
            {
                VS.WheelOmega[I] = 195.0 + double(I);
                VS.WheelDynInitialized[I] = true;
                VS.UnsprungZ[I] = 0.014 - 0.003 * double(I);
                VS.UnsprungVz[I] = 0.35 - 0.10 * double(I);
                VS.UnsprungInitialized[I] = true;
                VS.Thermal3Zone[I].Init(96.0 + double(I), 82.0, VS.Thermal3ZoneParams);
                VS.Tire[I].TreadC = 96.0 + double(I);
                VS.Tire[I].CarcassC = 88.0 + double(I);
                VS.Tire[I].Wear = 0.14 + 0.01 * double(I);
                VS.BrakeControllerState.Thermal[I].DiscBulkC = 480.0 + 10.0 * double(I);
                VS.BrakeControllerState.Thermal[I].DiscSurfaceC = 520.0 + 10.0 * double(I);
                VS.BrakeControllerState.Thermal[I].PadC = 430.0 + 5.0 * double(I);
                VS.BrakeSurfaceState.WheelDebris[I] = 0.35;
            }
            VS.BrakeSurfaceState.Debris = 0.35;

            // Apply live settings change: TC High, Competition ABS, EBD off, ManualShift on.
            TourSettings::FTourSettings LiveCfg = BaseCfg;
            LiveCfg.TcLevel = TourSettings::TcLevelToScalar(TourSettings::ETcLevel::High);
            LiveCfg.AbsMode = TEXT("competition");
            LiveCfg.bEbd = false;
            LiveCfg.bManualShiftMode = true;
            TourSettings::UpdateLivePhysicsSettings(LiveCfg, VS);

            TestTrue(TEXT("P0-2 live update applies new config fields (TC, ABS, EBD, ManualShift)"),
                FMath::IsNearlyEqual(VS.AssistConfig.TcLevel, 0.85, 1e-6) &&
                VS.BrakeControllerConfig.Abs.Mode == TourBrakeController::EAbsMode::Competition &&
                !VS.BrakeControllerConfig.Ebd.bEnabled &&
                VS.bManualShiftMode);

            bool bDynamicPreserved =
                (VS.Gear == 5) &&
                (VS.PendingGear == 5) &&
                FMath::IsNearlyEqual(VS.EngineRpm, 6850.0, 1e-9) &&
                FMath::IsNearlyEqual(VS.TurboBoostNorm, 0.88, 1e-9) &&
                FMath::IsNearlyEqual(VS.BrakeSurfaceState.Debris, 0.35, 1e-9);
            for (int32 I = 0; I < 4; ++I)
            {
                bDynamicPreserved = bDynamicPreserved &&
                    FMath::IsNearlyEqual(VS.WheelOmega[I], 195.0 + double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.UnsprungZ[I], 0.014 - 0.003 * double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.UnsprungVz[I], 0.35 - 0.10 * double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.Thermal3Zone[I].MeanTreadC(), 96.0 + double(I), 1e-6) &&
                    FMath::IsNearlyEqual(VS.Tire[I].Wear, 0.14 + 0.01 * double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.BrakeControllerState.Thermal[I].DiscBulkC, 480.0 + 10.0 * double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.BrakeSurfaceState.WheelDebris[I], 0.35, 1e-9);
            }
            TestTrue(TEXT("P0-2 live settings update preserves Gear, RPM, boost, WheelOmega, Unsprung, Thermal3Zone, Wear, Brakes, Debris"),
                bDynamicPreserved);

            // Contrast: InitializePhysics() (session init / ReturnToGrid) DOES reset dynamic state cleanly.
            TourSettings::InitializePhysics(LiveCfg, VS);
            TestTrue(TEXT("P0-2 InitializePhysics resets Gear=1, TurboBoost=0, WheelOmega=0, Debris=0"),
                VS.Gear == 1 &&
                FMath::IsNearlyZero(VS.TurboBoostNorm, 1e-9) &&
                FMath::IsNearlyZero(VS.WheelOmega[0], 1e-9) &&
                FMath::IsNearlyZero(VS.BrakeSurfaceState.Debris, 1e-9));
        }
    }

    // =========================================================================
    // 2. [P0-3] Working GT3 Reverse Gear Across ALL 5 GT3s
    // =========================================================================
    {
        const double Dt = 1.0 / 120.0;
        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Id));
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bManualShiftMode = false; // Even in Auto mode, manual reverse must work and never be auto-kicked to 1st!

            auto MakeContacts = [&](double V)
            {
                const double StaticF = Prof.MassKg * 9.81 * Prof.StaticFrontShare * 0.5;
                const double StaticR = Prof.MassKg * 9.81 * (1.0 - Prof.StaticFrontShare) * 0.5;
                struct FArr { FContact C[4]; } Arr;
                for (int32 I = 0; I < 4; ++I)
                {
                    Arr.C[I] = FContact{};
                    Arr.C[I].LoadN = (I < 2) ? StaticF : StaticR;
                    Arr.C[I].SpeedMps = V;
                    Arr.C[I].Asphalt = true;
                    Arr.C[I].GripScale = 1.0;
                    Arr.C[I].MeanGripN = -1.0;
                }
                return Arr;
            };

            // (a) Refused at high forward speed (>= ReverseEngageMaxSpeedMps).
            FBattery Pack;
            VS.Gear = 1;
            VS.PendingGear = 1;
            VS.PendingShiftRequest = -1;
            auto HighC = MakeContacts(6.0);
            Step(HighC.C, 6.0, 0.0, 0.0, Pack, &VS, Dt);
            TestTrue(TEXT("P0-3 Reverse shift refused above ReverseEngageMaxSpeedMps"), VS.Gear != -1);

            // (b) Engaged cleanly from 1st at standstill, and from Neutral at 1.5 m/s (< 2.5 m/s).
            VS.ApplyProfile(Prof);
            VS.Gear = 0;
            VS.PendingGear = 0;
            VS.PendingShiftRequest = -1;
            auto SlowC = MakeContacts(1.5);
            Step(SlowC.C, 1.5, 0.0, 0.0, Pack, &VS, Dt);
            TestEqual(TEXT("P0-3 Downshift from Neutral below 2.5 m/s engages Reverse (-1)"), VS.Gear, -1);

            // (c) Auto-1st engages from Neutral on throttle, NEVER from Reverse.
            VS.ApplyProfile(Prof);
            VS.Gear = 0;
            VS.PendingGear = 0;
            VS.ManualShiftHoldTimer = 0.0;
            auto ZeroC = MakeContacts(0.0);
            Step(ZeroC.C, 0.0, 0.5, 0.0, Pack, &VS, Dt);
            TestEqual(TEXT("P0-3 Auto-1st engages from Neutral on throttle"), VS.Gear, 1);

            // (d) Standstill Reverse launch from 1st -> -1, accelerating backward across 1.5 s.
            VS.ApplyProfile(Prof);
            VS.bManualShiftMode = false;
            VS.Gear = 1;
            VS.PendingGear = 1;
            VS.PendingShiftRequest = -1;
            Step(ZeroC.C, 0.0, 0.0, 0.0, Pack, &VS, Dt);
            TestEqual(TEXT("P0-3 Manual downshift from 1st at standstill engages Reverse (-1)"), VS.Gear, -1);
            // Expire manual hold timer so auto-shift logic actively runs during throttle!
            VS.ManualShiftHoldTimer = 0.0;
            VS.ShiftCooldown = 0.0;

            double V = 0.0;
            double PeakNegDriveN = 0.0;
            double PeakNegReqTorqueNm = 0.0;
            double MinRearOmega = 0.0;
            bool bStayedInReverse = true;
            for (int32 K = 0; K < 180; ++K)
            {
                auto C = MakeContacts(V);
                const FOutput O = Step(C.C, V, 1.0, 0.0, Pack, &VS, Dt);
                if (VS.Gear != -1) bStayedInReverse = false;
                double SumFx = 0.0;
                for (int32 I = 0; I < 4; ++I) SumFx += O.Wheel[I].Fx;
                V += (SumFx / Prof.MassKg) * Dt;
                PeakNegDriveN = FMath::Min(PeakNegDriveN, O.DriveN);
                PeakNegReqTorqueNm = FMath::Min(PeakNegReqTorqueNm, VS.WheelDriveTorqueRequestNm[2]);
                MinRearOmega = FMath::Min(MinRearOmega, VS.WheelOmega[2]);
            }
            Print(FString::Printf(TEXT("p0-3 reverse id=%d V=%.2f m/s peakDriveN=%.0f peakReqNm=%.0f minOmega=%.1f"),
                int32(Id), V, PeakNegDriveN, PeakNegReqTorqueNm, MinRearOmega));
            TestTrue(TEXT("P0-3 GT3 Reverse stays in -1 on throttle, outputs negative launch torque/omega and accelerates backward"),
                bStayedInReverse &&
                PeakNegDriveN < -3000.0 &&
                PeakNegReqTorqueNm < -500.0 &&
                MinRearOmega < -5.0 &&
                V < -5.0);

            // (e) Upshift from Reverse back to 1st once slowed below ForwardFromReverseMaxSpeedMps.
            VS.ShiftCooldown = 0.0;
            VS.PendingShiftRequest = 1;
            auto BackSlowC = MakeContacts(-1.0);
            Step(BackSlowC.C, -1.0, 0.0, 0.0, Pack, &VS, Dt);
            TestEqual(TEXT("P0-3 Upshift from Reverse at -1 m/s returns cleanly to 1st"), VS.Gear, 1);
        }
    }

    // =========================================================================
    // 3. [P1-1] GT3 TC Feed-Forward Uses ICE Rear-Wheel Torque (Not SU7 5,851 N*m)
    // =========================================================================
    {
        const FVehicleProfile HurProf = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::HuracanGt3));
        FVehicleState VS;
        VS.ApplyProfile(HurProf);
        VS.Gear = 4;
        VS.PendingGear = 4;
        VS.EngineRpm = 6500.0;
        VS.ClutchEngagement = 1.0;
        VS.AssistConfig.TcLevel = 0.25;
        VS.AssistConfig.Tc2Level = 0.50;

        // 4th gear at 52 m/s: at TcLevel=0.25, IceBaseTarget = Lerp(0.165, 0.065, 0.25) = 0.140.
        // Set measured rear slip = 0.150 (just 0.010 above target). Actual GT3 4th-gear rear-wheel
        // torque is ~1,300 N*m < GripTorque (~2,470 N*m), so feed-forward must be 0.0
        // (NOT +0.27..+0.40 from SU7's 5,851 N*m EV motor!).
        const double V = 52.0;
        const double TestSlip = 0.150;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{};
            C[I].LoadN = (I < 2) ? 3500.0 : 4600.0;
            C[I].SpeedMps = V;
            C[I].Asphalt = true;
            C[I].GripScale = 1.0;
            C[I].MeanGripN = -1.0;
        }
        for (int32 I = 0; I < 4; ++I)
        {
            VS.WheelDynInitialized[I] = true;
            VS.WheelOmega[I] = (I >= 2) ? ((V / HurProf.WheelRadiusM) * (1.0 + TestSlip)) : (V / HurProf.WheelRadiusM);
        }
        FBattery Pack;
        FOutput O;
        for (int32 K = 0; K < 12; ++K)
        {
            VS.WheelOmega[2] = (V / HurProf.WheelRadiusM) * (1.0 + TestSlip);
            VS.WheelOmega[3] = (V / HurProf.WheelRadiusM) * (1.0 + TestSlip);
            O = Step(C, V, 1.0, 0.0, Pack, &VS, 1.0 / 120.0);
        }

        // Compare directly against what TourAssists::Step would cut if SU7's 5,851 N*m leaked in.
        TourAssists::FState LeakState, CleanState;
        TourAssists::FInput LeakIn, CleanIn;
        LeakIn.SpeedMps = CleanIn.SpeedMps = V;
        LeakIn.Throttle = CleanIn.Throttle = 1.0;
        LeakIn.WheelRadiusM = CleanIn.WheelRadiusM = HurProf.WheelRadiusM;
        LeakIn.bUseMeasuredWheelSlip = CleanIn.bUseMeasuredWheelSlip = true;
        LeakIn.Dt = CleanIn.Dt = 1.0 / 120.0;
        for (int32 I = 0; I < 4; ++I)
        {
            LeakIn.bDrivenWheel[I] = CleanIn.bDrivenWheel[I] = (I >= 2);
            LeakIn.WheelSlipRatioMeasured[I] = CleanIn.WheelSlipRatioMeasured[I] = (I >= 2) ? TestSlip : 0.0;
            LeakIn.WheelGripN[I] = CleanIn.WheelGripN[I] = 4600.0 * 1.58;
            LeakIn.WheelDriveTorqueRequestNm[I] = 5851.0;
            CleanIn.WheelDriveTorqueRequestNm[I] = (I >= 2) ? 1300.0 : 0.0;
        }
        TourAssists::FOutput LeakOut, CleanOut;
        for (int32 K = 0; K < 15; ++K)
        {
            LeakOut = TourAssists::Step(LeakState, VS.AssistConfig, LeakIn);
            CleanOut = TourAssists::Step(CleanState, VS.AssistConfig, CleanIn);
        }
        Print(FString::Printf(TEXT("p1-1 tc_ff: gt3_step_cut=%.3f clean_ff=%.3f leaked_su7_ff=%.3f"),
            O.AssistTcCut, CleanOut.TcCut, LeakOut.TcCut));
        TestTrue(TEXT("P1-1 GT3 4th-gear TC activates gently without SU7 5851 Nm feed-forward spike"),
            O.bAssistTcActive &&
            O.AssistTcCut > 0.0 &&
            O.AssistTcCut < 0.25 &&
            O.AssistTcCut + 0.15 < LeakOut.TcCut &&
            CleanOut.TcCut + 0.15 < LeakOut.TcCut);
    }

    // =========================================================================
    // 4. [P1-2] Atomic FVehicleState::ResetForTrackRecovery()
    // =========================================================================
    {
        const ETourVehicleId RecIds[2] = { ETourVehicleId::BmwM4Gt3, ETourVehicleId::Su7Ultra };
        for (const ETourVehicleId Id : RecIds)
        {
            FVehicleState VS;
            VS.ApplyProfile(TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Id)));

            // Dirty every transient field.
            VS.Gear = 4;
            VS.PendingGear = 5;
            VS.PendingShiftRequest = 1;
            VS.AdvisoryShiftRequest = -1;
            VS.EngineRpm = 6400.0;
            VS.EngineThrottle = 0.9;
            VS.ClutchEngagement = 1.0;
            VS.TurboBoostNorm = 0.94;
            VS.LimiterPhase = 0.72;
            VS.bStartHold = true;
            VS.StartHoldVirtualRpm = 8500.0;
            VS.bStartHoldAnchorValid = true;
            VS.StartHoldAnchorM = FVector(10.0, 20.0, 30.0);
            VS.AeroBrakeState.Deploy = 0.85;
            VS.AeroBrakeState.Target = 1.0;
            VS.BrakeControllerState.Pedal.EffectivePedal = 0.95;
            VS.BrakeControllerState.Pedal.bAssistActive = true;
            VS.BrakeControllerState.Ebd.FrontLeftTrim = 0.15;
            VS.BrakeControllerState.Ebd.RearLeftTrim = -0.12;
            VS.BrakeSurfaceState.Debris = 0.85;
            VS.BrakeSurfaceState.Spread = 0.30;
            for (int32 I = 0; I < 4; ++I)
            {
                VS.BrakeControllerState.Abs[I].Scale = 0.25;
                VS.BrakeControllerState.Abs[I].ValveState = 2;
                VS.BrakeControllerState.Abs[I].FilteredSlip = -0.28;
                VS.BrakeControllerState.Abs[I].FilteredWheelDecelMps2 = 35.0;
                VS.BrakeControllerState.Abs[I].bLocked = true;
                VS.BrakeSurfaceState.WheelDebris[I] = 0.85;
                VS.BrakeSurfaceState.LockTime[I] = 0.40;
                VS.WheelOmega[I] = 140.0;
                VS.UnsprungZ[I] = 0.025;
                VS.GravelSinkageM[I] = 0.04;
                VS.Tire[I].RelaxKappa = 0.18;
                VS.Tire[I].RelaxAlpha = 0.14;

                // Long-horizon race state that MUST survive track recovery.
                VS.Tire[I].TreadC = 93.0 + double(I);
                VS.Tire[I].CarcassC = 86.0 + double(I);
                VS.Tire[I].Wear = 0.19;
                VS.Thermal3Zone[I].Init(93.0 + double(I), 80.0, VS.Thermal3ZoneParams);
                VS.BrakeControllerState.Thermal[I].DiscBulkC = 475.0;
                VS.BrakeControllerState.Thermal[I].DiscSurfaceC = 510.0;
                VS.BrakeControllerState.Thermal[I].PadC = 415.0;
                VS.BrakeSurfaceState.Flatspot[I] = 0.12;
            }

            VS.ResetForTrackRecovery();

            bool bTransientsCleared =
                (VS.Gear == 1) && (VS.PendingGear == 1) &&
                FMath::IsNearlyZero(VS.TurboBoostNorm, 1e-9) &&
                FMath::IsNearlyZero(VS.LimiterPhase, 1e-9) &&
                !VS.bStartHold &&
                FMath::IsNearlyZero(VS.StartHoldVirtualRpm, 1e-9) &&
                !VS.bStartHoldAnchorValid &&
                FMath::IsNearlyZero(VS.AeroBrakeState.Deploy, 1e-9) &&
                FMath::IsNearlyZero(VS.BrakeControllerState.Pedal.EffectivePedal, 1e-9) &&
                !VS.BrakeControllerState.Pedal.bAssistActive &&
                FMath::IsNearlyZero(VS.BrakeControllerState.Ebd.FrontLeftTrim, 1e-9) &&
                FMath::IsNearlyZero(VS.BrakeControllerState.Ebd.RearLeftTrim, 1e-9) &&
                FMath::IsNearlyZero(VS.BrakeSurfaceState.Debris, 1e-9);
            bool bRaceStatePreserved = true;
            for (int32 I = 0; I < 4; ++I)
            {
                bTransientsCleared = bTransientsCleared &&
                    FMath::IsNearlyEqual(VS.BrakeControllerState.Abs[I].Scale, 1.0, 1e-9) &&
                    (VS.BrakeControllerState.Abs[I].ValveState == 0) &&
                    !VS.BrakeControllerState.Abs[I].bLocked &&
                    FMath::IsNearlyZero(VS.BrakeControllerState.Abs[I].FilteredSlip, 1e-9) &&
                    FMath::IsNearlyZero(VS.BrakeControllerState.Abs[I].FilteredWheelDecelMps2, 1e-9) &&
                    FMath::IsNearlyZero(VS.BrakeSurfaceState.WheelDebris[I], 1e-9) &&
                    FMath::IsNearlyZero(VS.BrakeSurfaceState.LockTime[I], 1e-9) &&
                    FMath::IsNearlyZero(VS.WheelOmega[I], 1e-9) &&
                    FMath::IsNearlyZero(VS.UnsprungZ[I], 1e-9) &&
                    FMath::IsNearlyZero(VS.GravelSinkageM[I], 1e-9);

                bRaceStatePreserved = bRaceStatePreserved &&
                    FMath::IsNearlyEqual(VS.Tire[I].TreadC, 93.0 + double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.Tire[I].CarcassC, 86.0 + double(I), 1e-9) &&
                    FMath::IsNearlyEqual(VS.Tire[I].Wear, 0.19, 1e-9) &&
                    FMath::IsNearlyEqual(VS.Thermal3Zone[I].MeanTreadC(), 93.0 + double(I), 1e-6) &&
                    FMath::IsNearlyEqual(VS.BrakeControllerState.Thermal[I].DiscBulkC, 475.0, 1e-9) &&
                    FMath::IsNearlyEqual(VS.BrakeControllerState.Thermal[I].PadC, 415.0, 1e-9) &&
                    FMath::IsNearlyEqual(VS.BrakeSurfaceState.Flatspot[I], 0.12, 1e-9);
            }
            TestTrue(TEXT("P1-2 ResetForTrackRecovery clears all transient boost/ABS/airbrake/debris/limiter/startHold state"),
                bTransientsCleared);
            TestTrue(TEXT("P1-2 ResetForTrackRecovery preserves tire temps/wear, 3-zone thermal, rotor temps, and flatspots"),
                bRaceStatePreserved);
        }
    }

    // =========================================================================
    // 5. [P1-3] Per-Vehicle AutoDownFirstGearRpm in FShiftTuning
    // =========================================================================
    {
        const FShiftTuning HurT = FShiftTuning::ForVehicle(ETourVehicleId::HuracanGt3);
        const FShiftTuning P992T = FShiftTuning::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        const FShiftTuning AmgT = FShiftTuning::ForVehicle(ETourVehicleId::MercedesAmgGt3Evo);
        const FShiftTuning BmwT = FShiftTuning::ForVehicle(ETourVehicleId::BmwM4Gt3);
        const FShiftTuning MacT = FShiftTuning::ForVehicle(ETourVehicleId::McLaren720SGt3);

        TestTrue(TEXT("P1-3 per-GT3 AutoDownFirstGearRpm matches redline/ratio calibration and stays above AutoDownPowerLugRpm"),
            FMath::IsNearlyEqual(P992T.AutoDownFirstGearRpm, Porsche992AutoDownFirstGearRpm, 1e-6) &&
            FMath::IsNearlyEqual(HurT.AutoDownFirstGearRpm, AutoDownFirstGearRpm, 1e-6) &&
            FMath::IsNearlyEqual(AmgT.AutoDownFirstGearRpm, MercedesAmgAutoDownFirstGearRpm, 1e-6) &&
            FMath::IsNearlyEqual(BmwT.AutoDownFirstGearRpm, BmwM4AutoDownFirstGearRpm, 1e-6) &&
            FMath::IsNearlyEqual(MacT.AutoDownFirstGearRpm, McLaren720SAutoDownFirstGearRpm, 1e-6) &&
            P992T.AutoDownFirstGearRpm > P992T.AutoDownPowerLugRpm &&
            HurT.AutoDownFirstGearRpm > HurT.AutoDownPowerLugRpm &&
            AmgT.AutoDownFirstGearRpm > AmgT.AutoDownPowerLugRpm &&
            BmwT.AutoDownFirstGearRpm > BmwT.AutoDownPowerLugRpm &&
            MacT.AutoDownFirstGearRpm > MacT.AutoDownPowerLugRpm);

        auto RunAutoDown2nd = [](ETourVehicleId Id, double Rpm, double Brake) -> int32
        {
            const FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Id));
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.Gear = 2;
            VS.PendingGear = 2;
            VS.ClutchEngagement = 1.0;
            VS.EngineRpm = Rpm;
            const double SpeedMps = (Rpm / 60.0) * (2.0 * UE_DOUBLE_PI * Prof.WheelRadiusM)
                / (Prof.GearRatios[1] * Prof.FinalDrive);
            FContact C[4];
            for (int32 I = 0; I < 4; ++I) C[I] = {3500.0, SpeedMps, 0.0, true, 1.0, -1.0};
            FBattery Pack;
            for (int32 K = 0; K < 12; ++K) Step(C, SpeedMps, 0.0, Brake, Pack, &VS, 1.0 / 120.0);
            return VS.PendingGear;
        };

        // Porsche 992 at 3800 RPM (~50.4 km/h) must downshift 2->1 cleanly (never trapped below 4100).
        TestEqual(TEXT("P1-3 Porsche 992 downshifts 2->1 at 3800 RPM (below 4100 threshold)"),
            RunAutoDown2nd(ETourVehicleId::Porsche992Gt3R, 3800.0, 0.40), 1);
        // AMG GT3 Evo at 3300 RPM (~59.3 km/h) must hold 2nd (above 3050 threshold), and downshift at 2900 RPM.
        TestEqual(TEXT("P1-3 AMG GT3 holds 2nd at 3300 RPM (no premature 62.8 kph kickdown)"),
            RunAutoDown2nd(ETourVehicleId::MercedesAmgGt3Evo, 3300.0, 0.40), 2);
        TestEqual(TEXT("P1-3 AMG GT3 downshifts 2->1 at 2900 RPM (below 3050 threshold)"),
            RunAutoDown2nd(ETourVehicleId::MercedesAmgGt3Evo, 2900.0, 0.40), 1);
    }

    // =========================================================================
    // 6. [P1-6] ApplyCliAssistOverrides() Preserves Per-GT3 Geometry & Hardware
    // =========================================================================
    {
        struct FExpectedGt3Hardware { ETourVehicleId Id; double CutPeriodS; };
        const FExpectedGt3Hardware Expected[5] = {
            { ETourVehicleId::HuracanGt3,        TourAssists::Constants::IceIgnitionCutPeriodS },
            { ETourVehicleId::Porsche992Gt3R,    Porsche992TcIgnitionCutPeriodS },
            { ETourVehicleId::MercedesAmgGt3Evo, MercedesAmgTcIgnitionCutPeriodS },
            { ETourVehicleId::BmwM4Gt3,          BmwM4TcIgnitionCutPeriodS },
            { ETourVehicleId::McLaren720SGt3,    McLaren720STcIgnitionCutPeriodS },
        };
        TourSettings::FTourSettings Defaults;
        TourSettings::ResetToDefaults(Defaults);
        const TourSettings::FCliOverrides Cli = TourSettings::ParseCommandLine(TEXT("-TourAssistPreset=race"));
        const TourSettings::FTourSettings Resolved = TourSettings::Resolve(Defaults, Defaults, Cli);

        for (const FExpectedGt3Hardware& Ex : Expected)
        {
            const FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Ex.Id));
            FVehicleState VS;
            VS.Profile = Prof;
            TourSettings::InitializePhysics(Resolved, VS);
            TourSettings::ApplyCliAssistOverrides(Cli, Resolved, VS);
            TestTrue(TEXT("P1-6 CLI -TourAssistPreset preserves per-GT3 WheelbaseM, TrackM, TcIgnitionCutPeriodS, bUseWheelSlipSensor"),
                FMath::IsNearlyEqual(VS.AssistConfig.WheelbaseM, Prof.WheelbaseM, 1e-6) &&
                FMath::IsNearlyEqual(VS.AssistConfig.TrackM, Prof.TrackM, 1e-6) &&
                FMath::IsNearlyEqual(VS.AssistConfig.TcIgnitionCutPeriodS, Ex.CutPeriodS, 1e-6) &&
                VS.AssistConfig.bUseWheelSlipSensor &&
                VS.AssistConfig.bIceIgnitionCut);
        }
    }

    // =========================================================================
    // 7. [P1-7] SU7 Ultra Profile Populated Unconditionally (CG = 0.45 m, Aero = 0.40)
    // =========================================================================
    {
        const FVehicleProfile Su7Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::Su7Ultra));
        const FVehicleProfile HurProf = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(ETourVehicleId::HuracanGt3));
        FVehicleState Su7State;
        Su7State.Profile = Su7Prof;
        TourSettings::FTourSettings Defaults;
        TourSettings::ResetToDefaults(Defaults);
        TourSettings::InitializePhysics(Defaults, Su7State);

        const double Su7CgOffsetCm = TourCollisionModel::ComputePhysicalCgOffsetCm(Su7State.Profile.CgHeightM);
        TestTrue(TEXT("P1-7 SU7 Profile has CgHeightM=0.45 (-5 cm CG offset), BaseCdA=0.72, BaseClA=0.48, FrontAeroBalance=0.40"),
            FMath::IsNearlyEqual(Su7State.Profile.CgHeightM, Su7CgHeightM, 1e-6) &&
            FMath::IsNearlyEqual(Su7CgOffsetCm, -5.0, 1e-6) &&
            FMath::IsNearlyEqual(Su7State.Profile.BaseCdA, FSpec::CdA, 1e-6) &&
            FMath::IsNearlyEqual(Su7State.Profile.BaseClA, FSpec::DownArea, 1e-6) &&
            FMath::IsNearlyEqual(Su7State.Profile.FrontAeroBalance, Su7FrontAeroBalance, 1e-6));
        TestTrue(TEXT("P1-7 Huracan GT3 retains CgHeightM=0.42 and FrontAeroBalance=0.39"),
            FMath::IsNearlyEqual(HurProf.CgHeightM, 0.42, 1e-6) &&
            FMath::IsNearlyEqual(HurProf.FrontAeroBalance, 0.39, 1e-6));
    }

    // =========================================================================
    // 8. [P1-9] Authentic Vented FIA GT3 Cast-Iron Rotors + Master FrontShare Sync
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);
            const double FrontMassKg = Cfg.Hardware.Front.Disc.MassKg();
            const double RearMassKg = Cfg.Hardware.Rear.Disc.MassKg();
            Print(FString::Printf(TEXT("p1-9 rotor id=%d frontMass=%.2f kg rearMass=%.2f kg frontShare=%.3f"),
                int32(Id), FrontMassKg, RearMassKg, Cfg.Hardware.Master.FrontShare));
            TestTrue(TEXT("P1-9 GT3 vented cast-iron rotor dimensions, realistic mass & synced Master.FrontShare"),
                Cfg.Hardware.Front.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
                Cfg.Hardware.Rear.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Disc.ThicknessM, TourBrakeController::Constants::Gt3CastIronFrontThicknessM, 1e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Rear.Disc.ThicknessM, TourBrakeController::Constants::Gt3CastIronRearThicknessM, 1e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Front.Disc.VentilationFactor, TourBrakeController::Constants::Gt3CastIronVentilationFactor, 1e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Rear.Disc.VentilationFactor, TourBrakeController::Constants::Gt3CastIronVentilationFactor, 1e-9) &&
                FrontMassKg > 10.0 && FrontMassKg < 17.0 &&
                RearMassKg > 8.0 && RearMassKg < FrontMassKg &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.FrontShare, Cfg.Ebd.BaseFrontShare, 1e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.EbdMinShare, Cfg.Ebd.MinFrontShare, 1e-9) &&
                FMath::IsNearlyEqual(Cfg.Hardware.Master.EbdMaxShare, Cfg.Ebd.MaxFrontShare, 1e-9));
        }

        // Verify direct 4-arg TourBrakeHardware::EvaluateCorner honors synced per-vehicle FrontShare
        // (Porsche 992 57.5% front bias gives higher rear/front torque ratio than AMG 64.5%).
        const auto P992Cfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::Porsche992Gt3R);
        const auto AmgCfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::MercedesAmgGt3Evo);
        const TourBrakeHardware::FThermalContext WarmCtx{300.0, 300.0, 60.0};
        const auto P992F = TourBrakeHardware::EvaluateCorner(P992Cfg.Hardware, true, 1.0, WarmCtx);
        const auto P992R = TourBrakeHardware::EvaluateCorner(P992Cfg.Hardware, false, 1.0, WarmCtx);
        const auto AmgF = TourBrakeHardware::EvaluateCorner(AmgCfg.Hardware, true, 1.0, WarmCtx);
        const auto AmgR = TourBrakeHardware::EvaluateCorner(AmgCfg.Hardware, false, 1.0, WarmCtx);
        const double P992Share = P992F.TorqueAtPressureNm / FMath::Max(1.0, P992F.TorqueAtPressureNm + P992R.TorqueAtPressureNm);
        const double AmgShare = AmgF.TorqueAtPressureNm / FMath::Max(1.0, AmgF.TorqueAtPressureNm + AmgR.TorqueAtPressureNm);
        Print(FString::Printf(TEXT("p1-9 eval_share: p992=%.3f amg=%.3f"), P992Share, AmgShare));
        TestTrue(TEXT("P1-9 direct EvaluateCorner reflects synced per-vehicle Master.FrontShare (AMG > Porsche 992, not stale 0.668)"),
            AmgShare > P992Share + 0.05 &&
            P992Share < 0.60 &&
            FMath::IsNearlyEqual(P992Share, P992Cfg.Ebd.BaseFrontShare, 0.015) &&
            FMath::IsNearlyEqual(AmgShare, AmgCfg.Ebd.BaseFrontShare, 0.01));

        // Verify vented cast-iron disc heats up ~2x faster than the old overweight solid 44 mm disc.
        TourBrakeController::FControllerConfig SolidOldCfg = P992Cfg;
        SolidOldCfg.Hardware.Front.Disc.ThicknessM = 0.044;
        SolidOldCfg.Hardware.Front.Disc.VentilationFactor = 1.0;
        TourBrakeController::FControllerState VentedSt, SolidSt;
        TourBrakeController::ResetState(VentedSt, P992Cfg, 110.0);
        TourBrakeController::ResetState(SolidSt, SolidOldCfg, 110.0);
        TourBrakeController::FControllerInput In;
        In.Pedal = 1.0;
        In.SpeedMps = 60.0;
        In.WheelRadiusM = 0.340;
        In.Dt = 1.0 / 120.0;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 60.0;
            In.TireCapacityN[I] = 9000.0;
            In.TireLoadN[I] = 5000.0;
            In.SlipRatio[I] = -0.05;
        }
        for (int32 K = 0; K < 240; ++K)
        {
            TourBrakeController::Step(VentedSt, P992Cfg, In);
            TourBrakeController::Step(SolidSt, SolidOldCfg, In);
        }
        const double VentedRiseC = VentedSt.Thermal[0].DiscBulkC - 110.0;
        const double SolidRiseC = SolidSt.Thermal[0].DiscBulkC - 110.0;
        Print(FString::Printf(TEXT("p1-9 thermal warm-up: vented=+%.1f C vs old_solid=+%.1f C"),
            VentedRiseC, SolidRiseC));
        TestTrue(TEXT("P1-9 vented cast-iron rotor warms up ~1.7x-2.3x faster than old 30.7 kg solid rotor"),
            VentedRiseC > SolidRiseC * 1.6);
    }

    return true;
}

#endif
