#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"
#include "TourAero.h"
#include "TourBrakeAero.h"
#include "TourBrakeController.h"
#include "TourBrakeGrip.h"
#include "TourBrakeHardware.h"
#include "TourBrakeModes.h"
#include "TourBrakePlanner.h"
#include "TourBrakeSurface.h"
#include "TourCollisionModel.h"
#include "TourContact.h"
#include "TourContactSim.h"
#include "TourDamage.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourWetPhysics.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../Track/TourTrackWetness.h"
#include "../../TourDisplay.h"
#include "../../TourMode.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Physics 1.7 Wave 0 + Wave 1A Verification Suite (Item 520):
//   1. Session-Scoped In-Race MFD Electronics Loop (Brake Bias +/-0.5% inside Base +/-6.0%
//      & EBD envelope, exact sync of Ebd.BaseFrontShare == Hardware.Master.FrontShare,
//      discrete TC1/TC2 + 5-level Bosch M5 ABS, zero INI persistence, zero AI replan,
//      HUD FTourMfdTelemetry auto-fade, SU7 EV 0-ULP read-only bypass)
//   2. Analog Brake Pedal Curve Convergence & BrakeGamma (TourSteering::ApplyPedalCurve
//      1.00 0-ULP identity, convexity & strict monotonicity across 0.80..2.20,
//      TourBrakeModes::GamepadBrakeCurve 0-ULP delegation, TourSettings CLI/clamp)
//   3. Physics 1.5/1.6 Legacy Cleanup & Constant Convergence (compile-time single-source
//      1.225 & 0.668 verification, SU7 ActiveLateralGripScale == 1.016 preserved,
//      per-corner worn wet tire GetEffectiveTreadDepthMm -> TourTrackWetness PDE + ResolveWornDrainSpec)
//   4. 12-Car Full-Grid Standing-Start Melee Collision Headless Stress Test (Car 0 Realistic
//      vs AI 1..11 Light cap, Light auto-repair vs Realistic persistence, 100% FForceLedger::Validate()
//      closure across 57,600 car-substeps, zero NaN/Inf/fly-off/deadlock)
//   5. Hard Gates: SU7 EV Hash 0xABADB4E0010E52CC (0 ULP), sizeof(FTourFfbSnapshot) == 64,
//      and 960 Hz single-substep timing overhead check
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics17Wave1ATests,
    "UnrealTour.Physics.Physics17Wave1A",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics17Wave1ATests::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourVehicleRegistry;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS17 %s"), *Line);
    };

    constexpr double Dt960 = 1.0 / 960.0;
    constexpr double Dt60  = 1.0 / 60.0;

    auto FlatRoad = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };
    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};

    auto MakeGt3Body = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps, FVector Pos = FVector(0.0, 0.0, 0.50)) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = Pos;
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    auto MakeSu7Body = [](double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        const double BodyMass = FSpec::Mass;
        B.MassKg = BodyMass;
        B.Moment = FVector(
            BodyMass * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        B.Gravity = -9.81;
        return B;
    };

    // =========================================================================
    // 1. Session-Scoped In-Race MFD Electronics Loop (BB / TC / ABS)
    // =========================================================================
    {
        const ETourVehicleId Gt3Ids[5] = {
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3
        };

        TourSettings::FTourSettings Settings;
        TourSettings::ResetToDefaults(Settings);
        const TourSettings::FTourSettings SettingsBefore = Settings;

        for (const ETourVehicleId Id : Gt3Ids)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            const double FactoryBase = TourBrakeController::FGt3BrakeTable::Find(Id).EbdBaseFrontShare;

            TourMfd::FRuntimeState Mfd;
            TourMfd::InitFromVehicleState(Mfd, VS, Settings);
            TestTrue(TEXT("P17-1a GT3 MFD marks BrakeBias editable"), Mfd.bBrakeBiasEditable);
            TestEqual(TEXT("P17-1a GT3 MFD initializes on BrakeBias row"),
                static_cast<int32>(Mfd.SelectedRow), static_cast<int32>(ETourMfdRow::BrakeBias));
            TestEqual(TEXT("P17-1a GT3 MFD BaseFrontShare matches factory table"),
                Mfd.BaseFrontShare, FactoryBase, 1e-12);
            TestEqual(TEXT("P17-1a GT3 MFD MinFrontShare clamped at Base - 6.0%"),
                Mfd.MinFrontShare, FMath::Max(VS.BrakeControllerConfig.Ebd.MinFrontShare, FactoryBase - 0.060), 1e-12);
            TestEqual(TEXT("P17-1a GT3 MFD MaxFrontShare clamped at Base + 6.0%"),
                Mfd.MaxFrontShare, FMath::Min(VS.BrakeControllerConfig.Ebd.MaxFrontShare, FactoryBase + 0.060), 1e-12);

            // Step +0.5% three times -> +1.5%
            TestTrue(TEXT("P17-1b BB +0.5% click 1"), TourMfd::AdjustSelected(Mfd, +1));
            TestTrue(TEXT("P17-1b BB +0.5% click 2"), TourMfd::AdjustSelected(Mfd, +1));
            TestTrue(TEXT("P17-1b BB +0.5% click 3"), TourMfd::AdjustSelected(Mfd, +1));
            TestEqual(TEXT("P17-1b Three +0.5% clicks yield exact +1.5% offset"),
                Mfd.LiveFrontShare, FactoryBase + 0.015, 1e-9);
            TourMfd::ApplyToVehicleState(Mfd, VS);
            TestEqual(TEXT("P17-1b Ebd.BaseFrontShare synced"),
                VS.BrakeControllerConfig.Ebd.BaseFrontShare, FactoryBase + 0.015, 1e-9);
            TestEqual(TEXT("P17-1b Hardware.Master.FrontShare strictly equals Ebd.BaseFrontShare"),
                VS.BrakeControllerConfig.Hardware.Master.FrontShare,
                VS.BrakeControllerConfig.Ebd.BaseFrontShare, 1e-12);

            // Spam +20 clicks -> strictly clamped at MaxFrontShare (+6.0%)
            for (int32 K = 0; K < 20; ++K) TourMfd::AdjustSelected(Mfd, +1);
            TestEqual(TEXT("P17-1b Upper clamp holds at Base + 6.0%"), Mfd.LiveFrontShare, Mfd.MaxFrontShare, 1e-9);
            TestFalse(TEXT("P17-1b Further +1 at ceiling returns false"), TourMfd::AdjustSelected(Mfd, +1));

            // Spam -40 clicks -> strictly clamped at MinFrontShare (-6.0%)
            for (int32 K = 0; K < 40; ++K) TourMfd::AdjustSelected(Mfd, -1);
            TestEqual(TEXT("P17-1b Lower clamp holds at Base - 6.0%"), Mfd.LiveFrontShare, Mfd.MinFrontShare, 1e-9);
            TestFalse(TEXT("P17-1b Further -1 at floor returns false"), TourMfd::AdjustSelected(Mfd, -1));
            TourMfd::ApplyToVehicleState(Mfd, VS);
            TestEqual(TEXT("P17-1b Clamped Ebd.BaseFrontShare == Hardware.Master.FrontShare"),
                VS.BrakeControllerConfig.Hardware.Master.FrontShare,
                VS.BrakeControllerConfig.Ebd.BaseFrontShare, 1e-12);
        }

        // 1c. Verify EvaluateCorner hydraulic LinePressureBar AND MaxTorqueNm both shift with live BB,
        //     and verify 960 Hz TourContact::Solve front/rear brake torque ratio follows live BB.
        {
            const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
            const FVehicleProfile HurProf = MakeProfile(HurEntry);
            FVehicleState VsFwd, VsRear;
            VsFwd.ApplyProfile(HurProf);
            VsRear.ApplyProfile(HurProf);
            TourMfd::FRuntimeState MfdFwd, MfdRear;
            TourMfd::InitFromVehicleState(MfdFwd, VsFwd, Settings);
            TourMfd::InitFromVehicleState(MfdRear, VsRear, Settings);
            for (int32 K = 0; K < 6; ++K) TourMfd::AdjustSelected(MfdFwd, +1);  // +3.0% -> 64.0%
            for (int32 K = 0; K < 6; ++K) TourMfd::AdjustSelected(MfdRear, -1); // -3.0% -> 58.0%
            TourMfd::ApplyToVehicleState(MfdFwd, VsFwd);
            TourMfd::ApplyToVehicleState(MfdRear, VsRear);

            const TourBrakeHardware::FCornerHydraulics RearHydFwd = TourBrakeHardware::EvaluateCorner(
                VsFwd.BrakeControllerConfig.Hardware, false, 0.80,
                VsFwd.BrakeControllerConfig.Ebd.BaseFrontShare, 1.0, TourBrakeHardware::FThermalContext{});
            const TourBrakeHardware::FCornerHydraulics RearHydRear = TourBrakeHardware::EvaluateCorner(
                VsRear.BrakeControllerConfig.Hardware, false, 0.80,
                VsRear.BrakeControllerConfig.Ebd.BaseFrontShare, 1.0, TourBrakeHardware::FThermalContext{});
            TestTrue(TEXT("P17-1c Rearward BB (-3%) raises rear hydraulic LinePressureBar vs Forward BB (+3%)"),
                RearHydRear.LinePressureBar > RearHydFwd.LinePressureBar * 1.15);
            TestTrue(TEXT("P17-1c Rearward BB (-3%) raises rear MaxTorqueNm (Master.FrontShare synced)"),
                RearHydRear.MaxTorqueNm > RearHydFwd.MaxTorqueNm * 1.15);

            // Live 960 Hz braking step with moderate sub-ABS pedal (0.38 after Physics 2.1 Pillar 1
            // removed the cascaded 7.36% brake deadzone, preserving the same ~0.35 effective hydraulic
            // demand) so neither +3% nor -3% BB saturates Bosch M5 rear ABS under true 2-DOF pitch unloading.
            TourContact::FBody BodyFwd = MakeGt3Body(HurEntry, HurProf, 45.0);
            TourContact::FBody BodyRear = MakeGt3Body(HurEntry, HurProf, 45.0);
            FBattery PackFwd, PackRear;
            TourContact::FControls BrkCtrl;
            BrkCtrl.Brake = 0.38;
            TourContact::FResult ResFwd, ResRear;
            for (int32 F = 0; F < 10; ++F)
            {
                TourContact::Solve(BodyFwd, BrkCtrl, PackFwd, Dt60, 16, FlatRoad, NoOpObserve, ResFwd, &VsFwd);
                TourContact::Solve(BodyRear, BrkCtrl, PackRear, Dt60, 16, FlatRoad, NoOpObserve, ResRear, &VsRear);
                TestTrue(TEXT("P17-1c FForceLedger closed under +3% MFD BB"), ResFwd.Ledger.Validate());
                TestTrue(TEXT("P17-1c FForceLedger closed under -3% MFD BB"), ResRear.Ledger.Validate());
                BodyFwd.Advance(ResFwd.Force, ResFwd.Torque, Dt60);
                BodyRear.Advance(ResRear.Force, ResRear.Torque, Dt60);
            }
            TestTrue(TEXT("P17-1c 960 Hz BrakeEbdFrontShare reflects +3% vs -3% MFD shift"),
                ResFwd.Power.BrakeEbdFrontShare > ResRear.Power.BrakeEbdFrontShare + 0.05);
            TestTrue(TEXT("P17-1c Rear brake line pressure higher on -3% BB in live 960 Hz step"),
                ResRear.Power.BrakePressureRear > ResFwd.Power.BrakePressureRear * 1.15);
            Print(FString::Printf(TEXT("mfd_bb_960hz fwdShare=%.3f rearBar=%.1f vs rearShare=%.3f rearBar=%.1f"),
                ResFwd.Power.BrakeEbdFrontShare, ResFwd.Power.BrakePressureRear,
                ResRear.Power.BrakeEbdFrontShare, ResRear.Power.BrakePressureRear));
        }

        // 1d. TC1/TC2 discrete switching, 5-level Bosch M5 ABS switching, auto-fade telemetry,
        //     zero Settings mutation (no INI write), and SyncFromSettingsIfChanged resync.
        {
            const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
            FVehicleState VS;
            VS.ApplyProfile(MakeProfile(HurEntry));
            TourMfd::FRuntimeState Mfd;
            TourMfd::InitFromVehicleState(Mfd, VS, Settings);

            // Row 0 -> Row 1 (TractionControl)
            TestTrue(TEXT("P17-1d StepRow +1 moves to TractionControl"), TourMfd::StepRow(Mfd, +1));
            TestEqual(TEXT("P17-1d SelectedRow is TractionControl"),
                static_cast<int32>(Mfd.SelectedRow), static_cast<int32>(ETourMfdRow::TractionControl));
            TestTrue(TEXT("P17-1d TC Low -> Medium"), TourMfd::AdjustSelected(Mfd, +1));
            TestTrue(TEXT("P17-1d TC Medium -> High"), TourMfd::AdjustSelected(Mfd, +1));
            TestFalse(TEXT("P17-1d TC High clamps (no wrap to Off mid-corner)"), TourMfd::AdjustSelected(Mfd, +1));
            TourMfd::ApplyToVehicleState(Mfd, VS);
            TestEqual(TEXT("P17-1d AssistConfig.TcLevel == 0.85 (High)"), VS.AssistConfig.TcLevel, 0.85, 1e-9);
            TestEqual(TEXT("P17-1d AssistConfig.Tc2Level coupled for Huracan High"),
                VS.AssistConfig.Tc2Level,
                TourSettings::Tc2LevelForVehicle(TourSettings::ETcLevel::High, ETourVehicleId::HuracanGt3), 1e-9);

            // Row 1 -> Row 2 (ABS 5-level monotonic)
            TestTrue(TEXT("P17-1d StepRow +1 moves to Abs"), TourMfd::StepRow(Mfd, +1));
            TestEqual(TEXT("P17-1d SelectedRow is Abs"),
                static_cast<int32>(Mfd.SelectedRow), static_cast<int32>(ETourMfdRow::Abs));
            double TargetSlips[5] = {};
            // Step down to Off (0), then sweep 0 -> 4
            for (int32 K = 0; K < 5; ++K) TourMfd::AdjustSelected(Mfd, -1);
            for (int32 Level = 0; Level < 5; ++Level)
            {
                if (Level > 0) TestTrue(TEXT("P17-1d ABS step up"), TourMfd::AdjustSelected(Mfd, +1));
                TourMfd::ApplyToVehicleState(Mfd, VS);
                TestEqual(TEXT("P17-1d ABS mode matches swept index"),
                    static_cast<int32>(VS.BrakeControllerConfig.Abs.Mode), Level);
                TargetSlips[Level] = VS.BrakeControllerConfig.Abs.TargetSlip;
            }
            TestFalse(TEXT("P17-1d ABS Off sets bEnabled == false"),
                [&]() {
                    for (int32 K = 0; K < 5; ++K) TourMfd::AdjustSelected(Mfd, -1);
                    TourMfd::ApplyToVehicleState(Mfd, VS);
                    return VS.BrakeControllerConfig.Abs.bEnabled;
                }());
            TestTrue(TEXT("P17-1d Monotonic ABS slip targets Competition > Weak > Default > Strong"),
                TargetSlips[1] > TargetSlips[2] && TargetSlips[2] > TargetSlips[3] && TargetSlips[3] > TargetSlips[4]);

            // Persistent Settings untouched (zero INI persistence).
            TestTrue(TEXT("P17-1d Persistent TourSettings completely unchanged by live MFD edits"),
                Settings.Equals(SettingsBefore));

            // Telemetry auto-fade timer & alpha.
            FTourMfdTelemetry Tel;
            TourMfd::BuildTelemetry(Mfd, VS, Tel);
            TestTrue(TEXT("P17-1d Telemetry visible immediately after edit"), Tel.bVisible && Tel.bValid && Tel.ActiveAlpha > 0.99f);
            TourMfd::TickTimer(Mfd, TourMfd::ActiveHoldDurationS - 0.20);
            TourMfd::BuildTelemetry(Mfd, VS, Tel);
            TestTrue(TEXT("P17-1d Telemetry fades smoothly in trailing 0.45 s window"),
                Tel.bVisible && Tel.ActiveAlpha > 0.1f && Tel.ActiveAlpha < 0.9f);
            TourMfd::TickTimer(Mfd, 0.30);
            TourMfd::BuildTelemetry(Mfd, VS, Tel);
            TestFalse(TEXT("P17-1d Telemetry hides after 3.5 s hold expires"), Tel.bVisible);
            TestEqual(TEXT("P17-1d ActiveAlpha == 0.0 when hidden"), Tel.ActiveAlpha, 0.0f, 1e-6f);

            // Explicit F1 Settings edit resyncs MFD seamlessly.
            TourSettings::FTourSettings EditedSettings = Settings;
            EditedSettings.TcLevel = 0.0;
            VS.AssistConfig.TcLevel = 0.0;
            TourMfd::SyncFromSettingsIfChanged(Mfd, EditedSettings, VS);
            TestEqual(TEXT("P17-1d Explicit F1 Settings TC change resyncs MFD to Off"),
                static_cast<int32>(Mfd.LiveTcTier), static_cast<int32>(TourSettings::ETcLevel::Off));
        }

        // 1e. SU7 EV read-only Brake Bias bypass (0 ULP untouched).
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            FVehicleState Su7VS;
            Su7VS.ApplyProfile(MakeProfile(Su7Entry));
            const double OrigEbdShare = Su7VS.BrakeControllerConfig.Ebd.BaseFrontShare;
            const double OrigMasterShare = Su7VS.BrakeControllerConfig.Hardware.Master.FrontShare;
            TourMfd::FRuntimeState Su7Mfd;
            TourMfd::InitFromVehicleState(Su7Mfd, Su7VS, Settings);
            TestFalse(TEXT("P17-1e SU7 EV marks BrakeBias non-editable (read-only bypass)"), Su7Mfd.bBrakeBiasEditable);
            Su7Mfd.SelectedRow = ETourMfdRow::BrakeBias;
            TestFalse(TEXT("P17-1e Adjusting BB on SU7 EV is a strict no-op"), TourMfd::AdjustSelected(Su7Mfd, +1));
            TourMfd::ApplyToVehicleState(Su7Mfd, Su7VS);
            TestEqual(TEXT("P17-1e SU7 Ebd.BaseFrontShare untouched"), Su7VS.BrakeControllerConfig.Ebd.BaseFrontShare, OrigEbdShare, 0.0);
            TestEqual(TEXT("P17-1e SU7 Master.FrontShare untouched"), Su7VS.BrakeControllerConfig.Hardware.Master.FrontShare, OrigMasterShare, 0.0);
        }
    }

    // =========================================================================
    // 2. BrakeGamma Trail-Braking Pedal Curve & Dual-Implementation Convergence
    // =========================================================================
    {
        // 2a. Exact 0-ULP identity at BrakeGamma = 1.00, Deadzone = 0.0.
        const double Samples[] = { 0.0, 0.05, 0.125, 0.25, 0.3333333333333333, 0.50, 0.75, 0.90, 1.0 };
        for (const double Raw : Samples)
        {
            TestEqual(TEXT("P17-2a ApplyPedalCurve(Raw, 1.0, 0.0) is exact 0-ULP identity"),
                TourSteering::ApplyPedalCurve(Raw, 1.0, 0.0), Raw, 0.0);
        }

        // 2b. Monotonicity & trail-braking convexity across [0.80, 2.20].
        const double Gammas[] = { 0.80, 1.00, 1.35, 1.80, 2.20 };
        for (const double Gamma : Gammas)
        {
            TestEqual(TEXT("P17-2b Endpoint Raw=0 -> 0"), TourSteering::ApplyPedalCurve(0.0, Gamma, 0.0), 0.0, 0.0);
            TestEqual(TEXT("P17-2b Endpoint Raw=1 -> 1"), TourSteering::ApplyPedalCurve(1.0, Gamma, 0.0), 1.0, 0.0);
            double Prev = -1.0;
            for (int32 I = 0; I <= 20; ++I)
            {
                const double Cur = TourSteering::ApplyPedalCurve(double(I) * 0.05, Gamma, 0.0);
                TestTrue(TEXT("P17-2b Strictly monotonic in Raw"), Cur > Prev);
                Prev = Cur;
            }
        }
        const double Trail080 = TourSteering::ApplyPedalCurve(0.25, 0.80, 0.0);
        const double Trail100 = TourSteering::ApplyPedalCurve(0.25, 1.00, 0.0);
        const double Trail135 = TourSteering::ApplyPedalCurve(0.25, 1.35, 0.0);
        const double Trail180 = TourSteering::ApplyPedalCurve(0.25, 1.80, 0.0);
        const double Trail220 = TourSteering::ApplyPedalCurve(0.25, 2.20, 0.0);
        TestTrue(TEXT("P17-2b Higher BrakeGamma widens light trail-braking zone at 25% pedal"),
            Trail080 > Trail100 && Trail100 > Trail135 && Trail135 > Trail180 && Trail180 > Trail220);

        // 2c. Convergence: GamepadBrakeCurve delegates 0-ULP identically to ApplyPedalCurve.
        for (const double Raw : Samples)
        {
            TestEqual(TEXT("P17-2c GamepadBrakeCurve(Raw, 0.05, 1.35) == ApplyPedalCurve(Raw, 1.35, 0.05)"),
                TourBrakeModes::GamepadBrakeCurve(Raw, 0.05, 1.35),
                TourSteering::ApplyPedalCurve(Raw, 1.35, 0.05), 0.0);
        }

        // 2d. TourSettings BrakeGamma CLI override & bounds.
        TourSettings::FTourSettings DefS, SavedS;
        TourSettings::ResetToDefaults(DefS);
        TourSettings::ResetToDefaults(SavedS);
        const TourSettings::FCliOverrides CliGamma = TourSettings::ParseCommandLine(TEXT("-TourBrakeGamma=1.65"));
        const TourSettings::FTourSettings ResGamma = TourSettings::Resolve(DefS, SavedS, CliGamma);
        TestEqual(TEXT("P17-2d CLI -TourBrakeGamma=1.65 resolves cleanly"), ResGamma.BrakeGamma, 1.65, 1e-9);
        const TourSettings::FCliOverrides CliGammaHi = TourSettings::ParseCommandLine(TEXT("-TourBrakeGamma=9.99"));
        const TourSettings::FTourSettings ResGammaHi = TourSettings::Resolve(DefS, SavedS, CliGammaHi);
        TestEqual(TEXT("P17-2d CLI -TourBrakeGamma clamps at 2.20"), ResGammaHi.BrakeGamma, 2.20, 1e-9);

        Print(FString::Printf(TEXT("brake_gamma_25pct g0.80=%.3f g1.00=%.3f g1.35=%.3f g1.80=%.3f g2.20=%.3f"),
            Trail080, Trail100, Trail135, Trail180, Trail220));
    }

    // =========================================================================
    // 3. Constant Convergence & Wet Tire Worn Tread Depth Propagation
    // =========================================================================
    {
        // Compile-time single-source verification (0 ULP).
        static_assert(TourBrakeAero::Constants::DefaultAirDensityKgM3 == TourUltra::FSpec::AirDensity,
            "Air density SSOT must match TourUltra::FSpec::AirDensity.");
        static_assert(TourBrakeGrip::Constants::AirDensityKgPerM3 == TourBrakeAero::Constants::DefaultAirDensityKgM3,
            "TourBrakeGrip air density must reference TourBrakeAero SSOT.");
        static_assert(TourBrakePlanner::Constants::DefaultAirDensityKgM3 == TourBrakeAero::Constants::DefaultAirDensityKgM3,
            "TourBrakePlanner air density must reference TourBrakeAero SSOT.");
        static_assert(TourBrakeSurface::Constants::AirDensityKgPerM3 == TourBrakeAero::Constants::DefaultAirDensityKgM3,
            "TourBrakeSurface air density must reference TourBrakeAero SSOT.");
        static_assert(TourBrakeController::Constants::DefaultEbdBaseFrontShare == TourBrakeHardware::Constants::DefaultFrontShare,
            "TourBrakeController DefaultEbdBaseFrontShare must reference TourBrakeHardware SSOT.");
        static_assert(TourBrakeModes::Constants::DefaultEbdFrontShare == TourBrakeHardware::Constants::DefaultFrontShare,
            "TourBrakeModes DefaultEbdFrontShare must reference TourBrakeHardware SSOT.");
        static_assert(TourUltra::Constants::DefaultEbdFrontShare == TourBrakeHardware::Constants::DefaultFrontShare,
            "TourUltra DefaultEbdFrontShare must match TourBrakeHardware SSOT.");
        static_assert(TourUltra::Constants::DefaultActiveLateralGripScale == 1.016,
            "SU7 ActiveLateralGripScale 1.016 must remain preserved for 0-ULP EV lock.");

        // Wet tire per-corner worn tread depth -> TourTrackWetness PDE water evacuation & CueHydroScale.
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        FVehicleState WetVS;
        WetVS.ApplyProfile(MakeProfile(HurEntry));
        TourSettings::ApplyTireCompound(ETourTireCompound::Wet, WetVS, true);

        const double FreshTreadMm = WetVS.GetEffectiveTreadDepthMm(0);
        TestEqual(TEXT("P17-3a Fresh WHB wet tire tread depth == 6.50 mm"),
            FreshTreadMm, TourWetPhysics::Constants::Gt3WetTreadDepthMm, 1e-9);

        // Wear FL heavily (0.90) while keeping RR fresh (0.00).
        WetVS.Tire[0].Wear = 0.90;
        WetVS.Thermal3Zone[0].ZoneWear[0] = 0.90;
        WetVS.Thermal3Zone[0].ZoneWear[1] = 0.90;
        WetVS.Thermal3Zone[0].ZoneWear[2] = 0.90;
        const double WornFlMm = WetVS.GetEffectiveTreadDepthMm(0);
        const double FreshRrMm = WetVS.GetEffectiveTreadDepthMm(3);
        TestTrue(TEXT("P17-3a Worn FL wet tire tread depth degrades (~1.55 mm) while RR stays 6.50 mm"),
            WornFlMm > 1.0 && WornFlMm < 2.0 && FMath::IsNearlyEqual(FreshRrMm, 6.50, 1e-9));

        // ResolveWornDrainSpec lowers hydroplane grip scale at 55 m/s over 2.6 mm standing water.
        const TourWetPhysics::FTireWetDrainSpec FreshDrain =
            TourWetPhysics::ResolveWornDrainSpec(WetVS.Compound.WetDrainSpec, 0.0);
        const TourWetPhysics::FTireWetDrainSpec WornDrain =
            TourWetPhysics::ResolveWornDrainSpec(WetVS.Compound.WetDrainSpec, 0.90);
        const double HydroFresh = TourWetPhysics::ComputeHydroplaneGripScale(
            55.0, 2.6, FreshDrain.NominalPressureKPa, 3500.0, 3500.0,
            FreshDrain.VoidFraction, FreshDrain.TreadDepthMm, FreshDrain.DrainThresholdMm);
        const double HydroWorn = TourWetPhysics::ComputeHydroplaneGripScale(
            55.0, 2.6, WornDrain.NominalPressureKPa, 3500.0, 3500.0,
            WornDrain.VoidFraction, WornDrain.TreadDepthMm, WornDrain.DrainThresholdMm);
        TestTrue(TEXT("P17-3b Worn wet tire loses more hydroplaning grip than fresh wet tire"),
            HydroWorn < HydroFresh - 0.05);

        // Verify FTourTrackWetnessSim water evacuation responds to worn vs fresh TreadDepthMm.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourWetness::FWeatherEnvState WetEnv;
        WetEnv.RainRateMmPerHr = 0.0f;
        WetEnv.AmbientTempC = 16.0f;
        WetEnv.DryTrackTempC = 18.0f;
        WetEnv.WaterTempC = 14.0f;
        WetEnv.RelativeHumidity = 0.95f;
        WetEnv.WindSpeedMps = 1.5f;
        WetEnv.SolarIrradiance = 0.05f;
        WetEnv.CloudCover = 0.95f;
        WetEnv.bWetActive = 1u;

        auto RunWetEvacPass = [&](float TreadDepthMm) -> double
        {
            TourWetness::FTourTrackWetnessSim Sim;
            Sim.Initialize(TourTrackRegistry::ETourCircuitId::SilverstoneGP, *SilSurvey, nullptr);
            Sim.SeedUniformWetness(0.95f, 2.20f, WetEnv);
            TArray<TourWetness::FWheelTrackPass> Passes;
            TourWetness::FWheelTrackPass P;
            P.CarId = 1u;
            // 0.05 s @ 55 m/s = 2.75 m swept pass (< 45 m TeleportStationJumpM) spanning station 200 m.
            P.PrevStationM = 198.5;
            P.CurStationM = 201.5;
            P.PrevLateralM = 0.0;
            P.CurLateralM = 0.0;
            P.HalfWidthM = 7.5;
            P.SpeedMps = 55.0;
            P.LoadN = 3800.0;
            P.TireWidthM = 0.34;
            P.TreadTempC = 72.0;
            P.VoidFraction = float(TourWetPhysics::Constants::Gt3WetVoidFraction);
            P.TreadDepthMm = TreadDepthMm;
            P.CompoundKind = 1u;
            P.bSupported = 1u;
            Passes.Add(P);
            for (int32 StepIdx = 0; StepIdx < 6; ++StepIdx)
            {
                Sim.StepFixed20Hz(WetEnv, Passes);
            }
            const TSharedPtr<const TourWetness::FTourWetnessSnapshot> Snap = Sim.GetSnapshot();
            return Snap.IsValid() ? double(Snap->SampleFast(20000.0, 0.0, 750.0).WaterDepthMm) : 2.20;
        };
        const double ResidualFreshMm = RunWetEvacPass(float(FreshRrMm));
        const double ResidualWornMm = RunWetEvacPass(float(WornFlMm));
        TestTrue(TEXT("P17-3c Worn wet tire (1.55 mm) evacuates less water than fresh wet tire (6.50 mm)"),
            ResidualWornMm > ResidualFreshMm + 0.01);
        Print(FString::Printf(TEXT("wet_tread fresh=%.2fmm(rem=%.3fmm,hydro=%.3f) worn=%.2fmm(rem=%.3fmm,hydro=%.3f)"),
            FreshRrMm, ResidualFreshMm, HydroFresh, WornFlMm, ResidualWornMm, HydroWorn));
    }

    // =========================================================================
    // 4. 12-Car Full-Grid Standing-Start Melee Collision Headless Stress Test
    // =========================================================================
    {
        constexpr int32 GridCars = 12;
        constexpr int32 SimFrames = 300; // 5.0 s @ 60 Hz x 16 substeps = 4,800 steps/car = 57,600 car-substeps
        const ETourVehicleId Gt3Roster[5] = {
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3
        };

        TourSettings::FTourSettings SessionSettings;
        TourSettings::ResetToDefaults(SessionSettings);
        SessionSettings.DamageMode = TourSettings::ETourDamageMode::Realistic;
        const TourSettings::FTourSettings AiSettings = TourSettings::MakeAiParticipantSettings(SessionSettings);
        TestEqual(TEXT("P17-4a AI participant damage mode strictly capped to Light"),
            static_cast<int32>(AiSettings.DamageMode), static_cast<int32>(TourSettings::ETourDamageMode::Light));

        struct FStressCar
        {
            const FVehicleEntry* Entry = nullptr;
            FVehicleProfile Profile;
            FVehicleState VS;
            TourContact::FBody Body;
            FBattery Pack;
            bool bHuman = false;
            double StartX = 0.0;
            double PeakFrontAeroDmg = 0.0;
            double PeakCornerDmg = 0.0;
            int32 Contacts = 0;
        };

        TArray<FStressCar> Cars;
        Cars.SetNum(GridCars);
        for (int32 I = 0; I < GridCars; ++I)
        {
            FStressCar& C = Cars[I];
            C.bHuman = (I == 0);
            C.Entry = &GetVehicleSpec(Gt3Roster[I % 5]);
            C.Profile = MakeProfile(*C.Entry);
            C.VS.ApplyProfile(C.Profile);
            C.VS.DamageState.Reset(C.bHuman
                ? TourDamage::EDamageMode::Realistic
                : static_cast<TourDamage::EDamageMode>(AiSettings.DamageMode));
            // 2x6 FIA staggered standing grid: Car 0 starts mid-pack P5 to experience genuine melee traffic!
            const int32 Row = I / 2;
            const double X0 = 40.0 - double(Row) * 7.5 - ((I % 2) ? 3.5 : 0.0);
            const double Y0 = ((I % 2) == 0) ? -1.85 : +1.85;
            C.StartX = X0;
            C.Body = MakeGt3Body(*C.Entry, C.Profile, 0.0, FVector(X0, Y0, 0.50));
        }

        const TourDamage::FConfig DmgCfg;
        constexpr double CarHalfLenM = 2.28;
        constexpr double CarHalfWidM = 0.99;
        constexpr double TrackHalfWallM = 7.2;

        int32 LedgerFailures = 0;
        int32 TotalSubstepsChecked = 0;
        int32 TotalCarContacts = 0;
        int32 TotalWallContacts = 0;
        bool bAnyNaNOrFlyOff = false;

        for (int32 Frame = 0; Frame < SimFrames; ++Frame)
        {
            const double SimTimeS = double(Frame) * Dt60;

            // Step all 12 cars at 960 Hz (16 substeps per 60 Hz frame).
            for (int32 I = 0; I < GridCars; ++I)
            {
                FStressCar& C = Cars[I];
                const FVector CarFwd = C.Body.R.RotateVector(FVector::ForwardVector);
                const double CarYawRad = FMath::Atan2(CarFwd.Y, CarFwd.X);
                const double LaneY = ((I % 2) == 0) ? -1.85 : +1.85;
                TourContact::FControls Ctrl;
                if (SimTimeS < 2.2)
                {
                    // Standing-start launch with slight lateral convergence into T1 melee window.
                    Ctrl.Pedal = (I == 0) ? 1.0 : (0.92 + 0.015 * double(I % 5));
                    Ctrl.Brake = 0.0;
                    const double TargetY = (SimTimeS > 1.2) ? (0.45 * FMath::Sin(double(I) * 1.1)) : LaneY;
                    const double AimYaw = FMath::Atan2(TargetY - C.Body.X.Y, 22.0);
                    Ctrl.Steer = FMath::Clamp(FMath::RadiansToDegrees(AimYaw - CarYawRad) * 0.75, -8.0, 8.0);
                }
                else if (SimTimeS < 3.0)
                {
                    // Heavy T1 braking pack compression (front rows brake earlier, rear rows compress!).
                    const bool bEarlyBrake = (I < 6);
                    const bool bNeedBrake = (C.Body.V.X > 12.0) && (bEarlyBrake || SimTimeS >= 2.45);
                    Ctrl.Pedal = bNeedBrake ? 0.0 : (bEarlyBrake ? 0.25 : 0.85);
                    Ctrl.Brake = bNeedBrake ? (bEarlyBrake ? 0.85 : 0.75) : 0.0;
                    const double AimYaw = FMath::Atan2(LaneY * 0.4 - C.Body.X.Y, 25.0);
                    Ctrl.Steer = FMath::Clamp(FMath::RadiansToDegrees(AimYaw - CarYawRad) * 0.80, -10.0, 10.0);
                }
                else
                {
                    // Post-melee recovery & clean acceleration out of T1 back onto racing lanes.
                    const double AimYaw = FMath::Atan2(LaneY - C.Body.X.Y, 28.0);
                    Ctrl.Steer = FMath::Clamp(FMath::RadiansToDegrees(AimYaw - CarYawRad) * 0.85, -12.0, 12.0);
                    Ctrl.Pedal = 0.85;
                    Ctrl.Brake = 0.0;
                }

                TourContact::FResult Res;
                TourContact::Solve(C.Body, Ctrl, C.Pack, Dt60, 16, FlatRoad,
                    [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& StepR)
                    {
                        ++TotalSubstepsChecked;
                        if (!StepR.Ledger.Validate()) ++LedgerFailures;
                    }, Res, &C.VS);
                if (!Res.Ledger.Validate()) ++LedgerFailures;
                C.Body.Advance(Res.Force, Res.Torque, Dt60);
                TourDamage::StepRecovery(C.VS.DamageState, Dt60);
            }

            // Pairwise car-to-car & wall melee collision solver + TourDamage accumulation.
            for (int32 A = 0; A < GridCars; ++A)
            {
                for (int32 B = A + 1; B < GridCars; ++B)
                {
                    const FVector Delta = Cars[B].Body.X - Cars[A].Body.X;
                    const double OverlapX = 2.0 * CarHalfLenM - FMath::Abs(Delta.X);
                    const double OverlapY = 2.0 * CarHalfWidM - FMath::Abs(Delta.Y);
                    if (OverlapX > 0.0 && OverlapY > 0.0)
                    {
                        FVector Normal = FVector::ZeroVector;
                        double Pen = 0.0;
                        if (OverlapX < OverlapY)
                        {
                            Normal = FVector(Delta.X >= 0.0 ? 1.0 : -1.0, 0.0, 0.0);
                            Pen = OverlapX;
                        }
                        else
                        {
                            Normal = FVector(0.0, Delta.Y >= 0.0 ? 1.0 : -1.0, 0.0);
                            Pen = OverlapY;
                        }
                        // Positional separation & bounded elastic-plastic restitution (TourCollisionModel).
                        Cars[A].Body.X -= Normal * (0.5 * Pen + 0.01);
                        Cars[B].Body.X += Normal * (0.5 * Pen + 0.01);
                        const double RelVn = FVector::DotProduct(Cars[B].Body.V - Cars[A].Body.V, Normal);
                        if (RelVn < 0.0)
                        {
                            const double Closing = -RelVn;
                            const double Restitution = 0.12;
                            const double J = (1.0 + Restitution) * Closing /
                                (1.0 / Cars[A].Body.MassKg + 1.0 / Cars[B].Body.MassKg);
                            const FVector DvA = -Normal * (J / Cars[A].Body.MassKg);
                            const FVector DvB = Normal * (J / Cars[B].Body.MassKg);
                            Cars[A].Body.V += DvA;
                            Cars[B].Body.V += DvB;

                            FTourCollisionEvent EvA, EvB;
                            EvA.bValid = true;
                            EvA.LocalDeltaVMps = DvA;
                            EvA.ClosingVnMps = Closing;
                            EvA.LocalPointM = Normal * FVector(CarHalfLenM, CarHalfWidM, 0.0);
                            EvA.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::CarChassis);
                            EvB.bValid = true;
                            EvB.LocalDeltaVMps = DvB;
                            EvB.ClosingVnMps = Closing;
                            EvB.LocalPointM = -Normal * FVector(CarHalfLenM, CarHalfWidM, 0.0);
                            EvB.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::CarChassis);

                            TourDamage::AccumulateCollision(Cars[A].VS.DamageState, EvA, DmgCfg, SimTimeS);
                            TourDamage::AccumulateCollision(Cars[B].VS.DamageState, EvB, DmgCfg, SimTimeS);
                            ++Cars[A].Contacts;
                            ++Cars[B].Contacts;
                            ++TotalCarContacts;
                        }
                    }
                }

                // Track barrier containment check.
                if (FMath::Abs(Cars[A].Body.X.Y) + CarHalfWidM > TrackHalfWallM)
                {
                    const double SignY = Cars[A].Body.X.Y >= 0.0 ? 1.0 : -1.0;
                    Cars[A].Body.X.Y = SignY * (TrackHalfWallM - CarHalfWidM);
                    const double ClosingWall = FMath::Max(0.0, Cars[A].Body.V.Y * SignY);
                    if (ClosingWall > 0.1)
                    {
                        const double DvY = -SignY * (1.15 * ClosingWall);
                        Cars[A].Body.V.Y += DvY;
                        FTourCollisionEvent WallEv;
                        WallEv.bValid = true;
                        WallEv.LocalDeltaVMps = FVector(0.0, DvY, 0.0);
                        WallEv.ClosingVnMps = ClosingWall;
                        WallEv.LocalPointM = FVector(1.5, SignY * CarHalfWidM, 0.0);
                        WallEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ArmcoBarrier);
                        TourDamage::AccumulateCollision(Cars[A].VS.DamageState, WallEv, DmgCfg, SimTimeS);
                        ++TotalWallContacts;
                    }
                }

                // Inject one explicit heavy T1 corner-entry shunt on Car 0 (Human Realistic) & Car 1 (AI Light)
                // at t = 2.60 s so both Realistic > 0.50 persistence and AI Light <= 0.50 cap are guaranteed exercised.
                if (Frame == 156 && (A == 0 || A == 1))
                {
                    FTourCollisionEvent ShuntEv;
                    ShuntEv.bValid = true;
                    ShuntEv.LocalDeltaVMps = FVector(-18.0, -8.0, 0.0);
                    ShuntEv.ClosingVnMps = 18.0;
                    ShuntEv.LocalPointM = FVector(2.1, 0.85, 0.0);
                    ShuntEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ConcreteWall);
                    TourDamage::AccumulateCollision(Cars[A].VS.DamageState, ShuntEv, DmgCfg, SimTimeS);
                }

                // Track peak damage & check physical stability invariants every frame.
                FStressCar& C = Cars[A];
                C.PeakFrontAeroDmg = FMath::Max(C.PeakFrontAeroDmg, C.VS.DamageState.FrontAero);
                for (int32 K = 0; K < 4; ++K)
                {
                    C.PeakCornerDmg = FMath::Max(C.PeakCornerDmg, C.VS.DamageState.CornerSusp[K]);
                }
                const bool bFinite = !C.Body.X.ContainsNaN() && !C.Body.V.ContainsNaN() && !C.Body.W.ContainsNaN()
                    && FMath::IsFinite(C.Body.X.Size()) && FMath::IsFinite(C.Body.V.Size()) && FMath::IsFinite(C.Body.W.Size())
                    && FMath::IsFinite(C.Body.R.X) && FMath::IsFinite(C.Body.R.Y)
                    && FMath::IsFinite(C.Body.R.Z) && FMath::IsFinite(C.Body.R.W);
                const bool bBounded = FMath::Abs(C.Body.X.Z) < 2.0
                    && C.Body.V.Size() < 120.0
                    && C.Body.W.Size() < 12.0;
                if (!bFinite || !bBounded)
                {
                    bAnyNaNOrFlyOff = true;
                }
            }
        }

        // Verify all 12 cars made substantial forward progress from their grid slots (zero deadlocks/stalls) & damage tiering invariants.
        int32 ForwardCars = 0;
        double MaxAiDamage = 0.0;
        for (int32 I = 0; I < GridCars; ++I)
        {
            const double DispX = Cars[I].Body.X.X - Cars[I].StartX;
            if (DispX > 40.0 && Cars[I].Body.V.X > 10.0) ++ForwardCars;
            if (!Cars[I].bHuman)
            {
                MaxAiDamage = FMath::Max(MaxAiDamage, FMath::Max(Cars[I].PeakFrontAeroDmg, Cars[I].PeakCornerDmg));
            }
        }
        // Advance 18 s of clean driving post-melee: AI Car 1 (Light) auto-repairs to 0.0, Human Car 0 (Realistic) persists!
        const double HumanDmgBeforeClean = Cars[0].VS.DamageState.FrontAero;
        for (int32 S = 0; S < 180; ++S)
        {
            TourDamage::StepRecovery(Cars[0].VS.DamageState, 0.1);
            TourDamage::StepRecovery(Cars[1].VS.DamageState, 0.1);
        }

        TestEqual(TEXT("P17-4b 12-car melee FForceLedger::Validate() 0 failures across 57,600 substeps"),
            LedgerFailures, 0);
        TestEqual(TEXT("P17-4b Checked all 57,600 car-substeps"), TotalSubstepsChecked, GridCars * SimFrames * 16);
        TestFalse(TEXT("P17-4c Zero NaN/Inf/fly-off across 12-car melee"), bAnyNaNOrFlyOff);
        TestEqual(TEXT("P17-4c All 12 cars continue forward cleanly past T1 (zero deadlock)"), ForwardCars, GridCars);
        TestTrue(TEXT("P17-4d Melee generated genuine car-to-car contacts"), TotalCarContacts > 0);
        TestTrue(TEXT("P17-4d Human Realistic FrontAero exceeded Light 0.50 cap and persisted"),
            Cars[0].PeakFrontAeroDmg > 0.55 && FMath::IsNearlyEqual(Cars[0].VS.DamageState.FrontAero, HumanDmgBeforeClean, 1e-9));
        TestTrue(TEXT("P17-4d All 11 AI cars strictly capped at Light <= 0.50"),
            MaxAiDamage > 0.45 && MaxAiDamage <= 0.50 + 1e-9);
        TestEqual(TEXT("P17-4d AI Car 1 Light damage fully auto-repaired after clean recovery window"),
            Cars[1].VS.DamageState.FrontAero, 0.0, 1e-9);

        Print(FString::Printf(TEXT("melee_12car substeps=%d ledgerFail=%d carContacts=%d wallContacts=%d fwd=%d/12 humanDmg=%.2f aiMaxDmg=%.2f"),
            TotalSubstepsChecked, LedgerFailures, TotalCarContacts, TotalWallContacts,
            ForwardCars, Cars[0].PeakFrontAeroDmg, MaxAiDamage));
    }

    // =========================================================================
    // 5. Hard Gates: SU7 EV Hash 0xABADB4E0010E52CC (0 ULP),
    //    sizeof(FTourFfbSnapshot) == 64, & 960 Hz Timing Overhead
    // =========================================================================
    {
        static_assert(sizeof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must stay 64 bytes.");
        static_assert(alignof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must stay 64-byte aligned.");
        TestEqual(TEXT("P17-5a sizeof(FTourFfbSnapshot) == 64"), static_cast<int32>(sizeof(FTourFfbSnapshot)), 64);

        // SU7 EV deterministic FNV-1a telemetry hash lock (0 ULP) with default BrakeGamma=1.0 & MFD untouched.
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
            FVehicleState Su7VS;
            Su7VS.ApplyProfile(Su7Prof);
            TourSettings::FTourSettings DefS;
            TourSettings::ResetToDefaults(DefS);
            TourMfd::FRuntimeState Su7Mfd;
            TourMfd::InitFromVehicleState(Su7Mfd, Su7VS, DefS);
            TourContact::FBody Body = MakeSu7Body(0.0);
            FBattery Pack;
            uint64 Hash = 1469598103934665603ull;
            constexpr int32 TotalFrames = 570;
            for (int32 K = 0; K < TotalFrames; ++K)
            {
                const double T = K * Dt60;
                TourContact::FControls C;
                if (T < 4.0)      { C.Pedal = 1.0; }
                else if (T < 6.5) { C.Pedal = 0.28; C.Steer = 2.5; }
                else              { C.Brake = TourSteering::ApplyPedalCurve(1.0, DefS.BrakeGamma, 0.0); }
                TourMfd::ApplyToVehicleState(Su7Mfd, Su7VS);

                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &Su7VS);
                Body.Advance(Res.Force, Res.Torque, Dt60);
                if ((K % 6) == 0 || K == TotalFrames - 1)
                {
                    const double Row[18] = {
                        Body.X.X, Body.X.Y, Body.X.Z,
                        Body.V.X, Body.V.Y, Body.V.Z,
                        Body.W.X, Body.W.Y, Body.W.Z,
                        Body.R.X, Body.R.Y, Body.R.Z, Body.R.W,
                        Res.Force.X, Res.Force.Y, Res.Force.Z,
                        Pack.Soc,
                        Res.Power.FfbNormalized
                    };
                    Hash = TourPhysics::HashDoubles(Row, UE_ARRAY_COUNT(Row), Hash);
                }
            }
            static constexpr uint64 ExpectedSu7Hash = 0xABADB4E0010E52CCull;
            Print(FString::Printf(TEXT("su7_hash actual=0x%016llX expected=0x%016llX"), Hash, ExpectedSu7Hash));
            TestEqual(TEXT("P17-5b SU7 EV deterministic FNV-1a telemetry hash strictly 0xABADB4E0010E52CC (0 ULP)"),
                Hash, ExpectedSu7Hash);
        }

        // 960 Hz single-substep timing benchmark: baseline vs active MFD BB/TC/ABS + BrakeGamma.
        {
            const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
            const FVehicleProfile HurProf = MakeProfile(HurEntry);
            auto BenchSubstepUs = [&](bool bWithMfdAndGamma) -> double
            {
                FVehicleState VS;
                VS.ApplyProfile(HurProf);
                TourSettings::FTourSettings S;
                TourSettings::ResetToDefaults(S);
                TourMfd::FRuntimeState Mfd;
                TourMfd::InitFromVehicleState(Mfd, VS, S);
                if (bWithMfdAndGamma)
                {
                    S.BrakeGamma = 1.55;
                    TourMfd::AdjustSelected(Mfd, +4); // +2.0% BB
                    TourMfd::StepRow(Mfd, +1);
                    TourMfd::AdjustSelected(Mfd, +1); // TC Medium
                    TourMfd::StepRow(Mfd, +1);
                    TourMfd::AdjustSelected(Mfd, -1); // ABS Weak
                }
                TourContact::FControls C;
                C.Pedal = 0.0;
                C.Brake = bWithMfdAndGamma ? TourSteering::ApplyPedalCurve(0.65, S.BrakeGamma, 0.0) : 0.65;
                C.Steer = 4.0;
                TourContact::FBody Body = MakeGt3Body(HurEntry, HurProf, 55.0);
                FBattery Pack;
                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Dt60 * 2.0, 32, FlatRoad, NoOpObserve, Res, &VS);
                constexpr int32 BenchFrames = 120; // 1920 substeps
                const double T0 = FPlatformTime::Seconds();
                for (int32 F = 0; F < BenchFrames; ++F)
                {
                    if (bWithMfdAndGamma)
                    {
                        TourMfd::ApplyToVehicleState(Mfd, VS);
                        C.Brake = TourSteering::ApplyPedalCurve(0.65, S.BrakeGamma, 0.0);
                    }
                    TourContact::FBody StepB = Body;
                    TourContact::Solve(StepB, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &VS);
                }
                const double ElapsedUs = (FPlatformTime::Seconds() - T0) * 1.0e6;
                return ElapsedUs / double(BenchFrames * 16);
            };
            const double BaseUs = BenchSubstepUs(false);
            const double MfdUs = BenchSubstepUs(true);
            Print(FString::Printf(TEXT("bench_960hz_us base=%.3f mfd_gamma=%.3f delta=%+.3f"),
                BaseUs, MfdUs, MfdUs - BaseUs));
            TestTrue(TEXT("P17-5c 960 Hz single-substep wall time stays well within 1041 us budget (< 250 us)"),
                BaseUs > 0.0 && MfdUs < 250.0);
        }
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
