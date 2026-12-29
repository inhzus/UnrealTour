#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeGrip.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSuspensionGeometry.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 461 — Physics 1.3 Pillar 2 Dedicated Acceptance & Verification Suite:
//   1. Dry Pirelli DHE 3-Phase C1 endurance wear curve (exact 1.000 for Wear <= 8%,
//      0.920 plateau at 65%, C1 Hermite soft cliff to 0.750 at 100%; SU7/WHB linear lock).
//   2. Dry Pirelli DHE >108 C overheat wear acceleration (2.08x @ 125 C, 2.40x @ >=130 C)
//      + irreversible bounded thermal blistering cap (<= 8% playable ceiling).
//   3. 3-Zone asymmetric wear (ZoneWear[0..2]) + tread-thinning thermal capacitance coupling
//      (up to -30% at full wear, >= 70% floor, unconditionally stable at 960 Hz) + track cold pressure table.
//   4. Cellasto microcellular polyurethane viscoelastic hysteresis (eta=0.18, v_ref=0.12 m/s)
//      on GT3 bump stops & heave packers (exact static match at v=0, ~35.9% rebound dissipation).
//   5. C-infinity smooth digressive damper blow-off valve (GT3 opt-in; SU7 DamperForceBase 0-ULP)
//      with exact analytical derivative in DamperTangentSpec.
//   6. Per-car axle-split Gt3UnsprungTable[5] + ResolveAxleUnsprungParams(VehicleId, bFront, bFullWet)
//      wired into 960 Hz TourContact::Solve while preserving legacy constants & SU7 EV isolation.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics13StintSuspTest,
    "UnrealTour.Physics.Physics13StintSusp",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics13StintSuspTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS13_P2 %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    auto FlatRoad = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };

    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};

    auto MakeGt3Body = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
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

    // =========================================================================
    // 1. Dry Pirelli DHE 3-Phase C1 Endurance Wear Curve & Isolation Locks
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            FVehicleState VS;
            VS.ApplyProfile(Prof);

            TestTrue(FString::Printf(TEXT("P2A %s enables 3-phase dry DHE wear curve"), Entry.Id),
                VS.Params.bUseThreePhaseGt3WearCurve);

            auto EvalAtWear = [&](double W) -> double
            {
                TourTire::FTireState TS;
                TourTire::InitState(TS, VS.Params, 88.0);
                TS.Wear = W;
                return TourTire::WearGripScale(TS, VS.Params);
            };

            // Phase I [0, 8%]: exact 1.000 zero regression
            TestEqual(FString::Printf(TEXT("P2A %s Wear=0.000 exact 1.0"), Entry.Id), EvalAtWear(0.000), 1.0, 1.e-12);
            TestEqual(FString::Printf(TEXT("P2A %s Wear=0.022 (Lap 2) exact 1.0"), Entry.Id), EvalAtWear(0.022), 1.0, 1.e-12);
            TestEqual(FString::Printf(TEXT("P2A %s Wear=0.056 (Lap 5) exact 1.0"), Entry.Id), EvalAtWear(0.056), 1.0, 1.e-12);
            TestEqual(FString::Printf(TEXT("P2A %s Wear=0.080 sweet-spot edge exact 1.0"), Entry.Id), EvalAtWear(0.080), 1.0, 1.e-12);

            // Phase II [8%, 65%]: predictable steady plateau to 0.920
            const double W112 = EvalAtWear(0.112);
            const double W650 = EvalAtWear(0.650);
            TestTrue(FString::Printf(TEXT("P2A %s Wear=0.112 plateau=%.5f near 0.9955"), Entry.Id, W112),
                FMath::IsNearlyEqual(W112, 0.99550877, 1.e-4));
            TestEqual(FString::Printf(TEXT("P2A %s Wear=0.650 knee exact 0.920"), Entry.Id), W650, 0.920, 1.e-12);

            // Phase III [65%, 100%]: C1 continuity across 0.650 knee & smooth cliff to 0.750
            constexpr double Dw = 1.e-4;
            const double SlopeLeft = (EvalAtWear(0.650) - EvalAtWear(0.650 - Dw)) / Dw;
            const double SlopeRight = (EvalAtWear(0.650 + Dw) - EvalAtWear(0.650)) / Dw;
            const double W900 = EvalAtWear(0.900);
            const double W100 = EvalAtWear(1.000);
            TestTrue(FString::Printf(TEXT("P2A %s C1 slope match at Wear=0.650: left=%.4f right=%.4f"), Entry.Id, SlopeLeft, SlopeRight),
                FMath::Abs(SlopeLeft - SlopeRight) < 2.e-3);
            TestTrue(FString::Printf(TEXT("P2A %s Wear=0.900 soft cliff=%.4f in [0.77..0.80]"), Entry.Id, W900),
                W900 >= 0.77 && W900 <= 0.80);
            TestEqual(FString::Printf(TEXT("P2A %s Wear=1.000 exact 0.750"), Entry.Id), W100, 0.750, 1.e-12);

            // Strict monotonicity across 101 samples
            bool bMonotonic = true;
            double Prev = EvalAtWear(0.0);
            for (int32 K = 1; K <= 100; ++K)
            {
                const double Cur = EvalAtWear(0.01 * K);
                if (Cur > Prev + 1.e-12)
                {
                    bMonotonic = false;
                }
                Prev = Cur;
            }
            TestTrue(FString::Printf(TEXT("P2A %s 3-phase wear curve strictly monotonic"), Entry.Id), bMonotonic);
        }

        // Isolation: SU7 EV & WHB Full-Wet keep linear wear curve (bUseThreePhaseGt3WearCurve == false)
        {
            const FVehicleProfile Su7Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra));
            FVehicleState Su7State;
            Su7State.ApplyProfile(Su7Prof);
            TestFalse(TEXT("P2A SU7 EV keeps linear wear curve"), Su7State.Params.bUseThreePhaseGt3WearCurve);

            const FVehicleProfile Gt3Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::HuracanGt3));
            FVehicleState WetState;
            WetState.ApplyProfile(Gt3Prof);
            TourSettings::ApplyTireCompound(ETourTireCompound::Wet, WetState, true);
            TestFalse(TEXT("P2A WHB Full-Wet keeps linear wear curve"), WetState.Params.bUseThreePhaseGt3WearCurve);
        }
    }

    // =========================================================================
    // 2. Dry DHE >108 C Overheat Wear Acceleration & Bounded Blistering (<= 8%)
    // =========================================================================
    {
        const TourTireMF62::FThermal3ZoneParams DheThP{};
        const double Mult90 = TourTireMF62::EvaluateOverheatWearMultiplier(90.0, DheThP);
        const double Mult108 = TourTireMF62::EvaluateOverheatWearMultiplier(108.0, DheThP);
        const double Mult125 = TourTireMF62::EvaluateOverheatWearMultiplier(125.0, DheThP);
        const double Mult130 = TourTireMF62::EvaluateOverheatWearMultiplier(130.0, DheThP);
        const double Mult150 = TourTireMF62::EvaluateOverheatWearMultiplier(150.0, DheThP);

        Print(FString::Printf(TEXT("dhe_oh_mult m90=%.3f m108=%.3f m125=%.3f m130=%.3f m150=%.3f"),
            Mult90, Mult108, Mult125, Mult130, Mult150));

        TestEqual(TEXT("P2A Dry DHE overheat mult @ 90 C == 1.0"), Mult90, 1.0, 1.e-12);
        TestEqual(TEXT("P2A Dry DHE overheat mult @ 108 C == 1.0"), Mult108, 1.0, 1.e-12);
        TestTrue(FString::Printf(TEXT("P2A Dry DHE overheat mult @ 125 C == %.3f in [2.05..2.12]"), Mult125),
            Mult125 >= 2.05 && Mult125 <= 2.12);
        TestEqual(TEXT("P2A Dry DHE overheat mult @ 130 C == 2.40"), Mult130, 2.40, 1.e-12);
        TestEqual(TEXT("P2A Dry DHE overheat mult @ 150 C == 2.40"), Mult150, 2.40, 1.e-12);

        // StepConditionOnly smooth overheat acceleration check on DHE params
        TourTire::FParams DheP;
        TourBrakeGrip::ApplyCompound(TourBrakeGrip::FCompoundSpec::PirelliDheGT3(), DheP);
        DheP.WearRatePerMJ = 0.0045;

        TourTire::FTireState OptS, HotS;
        TourTire::InitState(OptS, DheP, 90.0);
        TourTire::InitState(HotS, DheP, 125.0);
        TourTire::StepConditionOnly(OptS, 10000.0, 90.0, DheP, 100.0, 1.0);  // 1.0 MJ @ 90 C
        TourTire::StepConditionOnly(HotS, 10000.0, 125.0, DheP, 100.0, 2.4); // 1.0 MJ @ 125 C
        const double CondRatio = HotS.Wear / FMath::Max(1.e-9, OptS.Wear);
        TestTrue(FString::Printf(TEXT("P2A StepConditionOnly 125 C / 90 C wear ratio=%.3fx in [2.05..2.12]"), CondRatio),
            CondRatio >= 2.05 && CondRatio <= 2.12);

        // Thermal blistering: zero below 118 C or <= 2500 W; irreversible growth above 118 C; bounded <= 8%
        TourTireMF62::FThermal3ZoneState CoolSt, LowPowerSt, AbuseSt;
        CoolSt.Init(95.0, 75.0, DheThP);
        LowPowerSt.Init(125.0, 80.0, DheThP);
        AbuseSt.Init(128.0, 85.0, DheThP);

        TourTireMF62::FThermal3ZoneInput NormalIn;
        NormalIn.SlipPowerW = 8000.0;
        NormalIn.ForwardSpeedMps = 55.0;
        NormalIn.BrakeRotorTempC = 200.0;
        for (int32 K = 0; K < 100; ++K)
        {
            TourTireMF62::StepThermal3Zone(CoolSt, NormalIn, DheThP, 0.1);
        }
        TestEqual(TEXT("P2A Optimal-window stint accumulates exact 0.0 blister"), CoolSt.Blister, 0.0, 1.e-12);

        TourTireMF62::FThermal3ZoneInput LowPwrIn;
        LowPwrIn.SlipPowerW = 2000.0; // <= 2500 W threshold
        LowPwrIn.ForwardSpeedMps = 35.0;
        LowPwrIn.BrakeRotorTempC = 250.0;
        TourTireMF62::StepThermal3Zone(LowPowerSt, LowPwrIn, DheThP, 2.0);
        TestEqual(TEXT("P2A SlipPowerW <= 2500 W accumulates exact 0.0 blister even at 125 C"), LowPowerSt.Blister, 0.0, 1.e-12);

        // Sustained severe overheat abuse -> Blister grows & stays irreversible after cooling
        TourTireMF62::FThermal3ZoneInput AbuseIn;
        AbuseIn.SlipPowerW = 35000.0;
        AbuseIn.ForwardSpeedMps = 50.0;
        AbuseIn.BrakeRotorTempC = 450.0;
        for (int32 K = 0; K < 600; ++K) // 60 s extreme overheat (2.1 MJ)
        {
            TourTireMF62::StepThermal3Zone(AbuseSt, AbuseIn, DheThP, 0.1);
        }
        const double BlisterAfterAbuse = AbuseSt.Blister;
        TestTrue(FString::Printf(TEXT("P2A Sustained >118 C abuse grows Blister=%.3f in (0.15..1.0]"), BlisterAfterAbuse),
            BlisterAfterAbuse > 0.15 && BlisterAfterAbuse <= 1.0);

        // Cool back into optimal 88 C window -> blister must NOT heal and grip penalty must stay <= 8%
        TourTireMF62::FThermal3ZoneInput RecoveryIn;
        RecoveryIn.SlipPowerW = 200.0;
        RecoveryIn.ForwardSpeedMps = 70.0;
        RecoveryIn.BrakeRotorTempC = 120.0;
        for (int32 K = 0; K < 100; ++K)
        {
            TourTireMF62::StepThermal3Zone(AbuseSt, RecoveryIn, DheThP, 0.1);
        }
        TestEqual(TEXT("P2A Thermal blistering is irreversible after cool-down"), AbuseSt.Blister, BlisterAfterAbuse, 1.e-12);

        // Extreme blister saturation ceiling check (Blister == 1.0 inside optimal window -> exact 8.0% loss)
        TourTireMF62::FThermal3ZoneState MaxBlisterSt;
        MaxBlisterSt.Init(88.0, 75.0, DheThP);
        const double FreshOptGrip = TourTireMF62::EvaluateThermal3ZoneGripScale(MaxBlisterSt, DheThP);
        MaxBlisterSt.Blister = 1.0;
        const double BlisteredOptGrip = TourTireMF62::EvaluateThermal3ZoneGripScale(MaxBlisterSt, DheThP);
        const double BlisterLoss = FreshOptGrip - BlisteredOptGrip;
        Print(FString::Printf(TEXT("dhe_blister abuse=%.3f freshOpt=%.4f maxBlisterOpt=%.4f loss=%.4f"),
            BlisterAfterAbuse, FreshOptGrip, BlisteredOptGrip, BlisterLoss));
        TestTrue(FString::Printf(TEXT("P2A Max blistering grip loss=%.4f bounded strictly <= 0.08 (playable ceiling)"), BlisterLoss),
            BlisterLoss > 0.075 && BlisterLoss <= 0.0800001);
    }

    // =========================================================================
    // 3. 3-Zone Asymmetric Wear, Tread-Thinning Heat Capacity & Track Cold Pressures
    // =========================================================================
    {
        const TourTireMF62::FThermal3ZoneParams TP{};
        TourTireMF62::FThermal3ZoneState CamberSt;
        CamberSt.Init(88.0, 72.0, TP);
        TourTireMF62::FThermal3ZoneInput CamberIn;
        CamberIn.SlipPowerW = 18000.0;
        CamberIn.ForwardSpeedMps = 50.0;
        CamberIn.InwardCamberRad = FMath::DegreesToRadians(3.0);
        CamberIn.BrakeRotorTempC = 220.0;
        for (int32 K = 0; K < 300; ++K)
        {
            TourTireMF62::StepThermal3Zone(CamberSt, CamberIn, TP, 0.1);
        }
        TestTrue(FString::Printf(TEXT("P2A -3 deg camber yields asymmetric ZoneWear: Inner(%.5f) > Mid(%.5f) > Outer(%.5f)"),
                CamberSt.ZoneWear[0], CamberSt.ZoneWear[1], CamberSt.ZoneWear[2]),
            CamberSt.ZoneWear[0] > CamberSt.ZoneWear[1] &&
            CamberSt.ZoneWear[1] > CamberSt.ZoneWear[2] &&
            CamberSt.ZoneWear[2] > 0.0);

        // Tread-thinning capacitance scale bounds: 1.0 at wear=0, 0.70 at wear=1.0
        TourTireMF62::FThermal3ZoneState FreshCap, WornCap;
        FreshCap.Init(85.0, 70.0, TP);
        WornCap.Init(85.0, 70.0, TP);
        for (int32 Z = 0; Z < 3; ++Z) WornCap.ZoneWear[Z] = 1.0;
        TestEqual(TEXT("P2A Fresh tread capacitance scale == 1.00"), FreshCap.ZoneHeatCapacityScale(0, TP), 1.0, 1.e-12);
        TestEqual(TEXT("P2A Fully worn tread capacitance scale == 0.70 (-30%)"), WornCap.ZoneHeatCapacityScale(0, TP), 0.70, 1.e-12);

        // 960 Hz heating & cooling response: worn tread heats faster on burst and cools faster on straight
        constexpr double Dt960 = 1.0 / 960.0;
        TourTireMF62::FThermal3ZoneState Fresh960, Worn960;
        Fresh960.Init(85.0, 70.0, TP);
        Worn960.Init(85.0, 70.0, TP);
        for (int32 Z = 0; Z < 3; ++Z) Worn960.ZoneWear[Z] = 0.85;

        TourTireMF62::FThermal3ZoneInput BurstIn;
        BurstIn.SlipPowerW = 28000.0;
        BurstIn.ForwardSpeedMps = 45.0;
        BurstIn.BrakeRotorTempC = 300.0;
        bool bAllFinite960 = true;
        for (int32 K = 0; K < 960 * 5; ++K) // 5 s burst at 960 Hz
        {
            TourTireMF62::StepThermal3Zone(Fresh960, BurstIn, TP, Dt960);
            TourTireMF62::StepThermal3Zone(Worn960, BurstIn, TP, Dt960);
            if (!FMath::IsFinite(Worn960.MeanTreadC()) || !FMath::IsFinite(Worn960.MeanFlashC()))
            {
                bAllFinite960 = false;
                break;
            }
        }
        const double FreshHeatDelta = Fresh960.MeanTreadC() - 85.0;
        const double WornHeatDelta = Worn960.MeanTreadC() - 85.0;

        // Equalize start temperature at 105 C and compare straight-line cooling rate
        Fresh960.Init(105.0, 75.0, TP);
        Worn960.Init(105.0, 75.0, TP);
        for (int32 Z = 0; Z < 3; ++Z) Worn960.ZoneWear[Z] = 0.85;
        TourTireMF62::FThermal3ZoneInput StraightCoolIn;
        StraightCoolIn.SlipPowerW = 0.0;
        StraightCoolIn.ForwardSpeedMps = 75.0;
        StraightCoolIn.BrakeRotorTempC = 120.0;
        for (int32 K = 0; K < 960 * 5; ++K) // 5 s straight cooling at 960 Hz
        {
            TourTireMF62::StepThermal3Zone(Fresh960, StraightCoolIn, TP, Dt960);
            TourTireMF62::StepThermal3Zone(Worn960, StraightCoolIn, TP, Dt960);
        }
        const double FreshCoolDrop = 105.0 - Fresh960.MeanTreadC();
        const double WornCoolDrop = 105.0 - Worn960.MeanTreadC();

        Print(FString::Printf(TEXT("tread_thin_960hz heatFresh=+%.2fC heatWorn=+%.2fC coolFresh=-%.2fC coolWorn=-%.2fC"),
            FreshHeatDelta, WornHeatDelta, FreshCoolDrop, WornCoolDrop));
        TestTrue(TEXT("P2A 960 Hz tread-thinning finite, worn tread heats faster AND cools faster"),
            bAllFinite960 &&
            WornHeatDelta > FreshHeatDelta * 1.15 &&
            WornCoolDrop > FreshCoolDrop * 1.15);

        // Track-aware cold pressure POD table
        for (int32 C = 0; C < 4; ++C)
        {
            TestEqual(TEXT("P2A Silverstone cold pressure exact 155.0 kPa (0 ULP)"),
                TourTireMF62::ResolveGt3TrackColdPressureKPa(0, C), TourTireMF62::Constants::Gt3ColdPressureKPa, 1.e-12);
        }
        for (int32 Track = 0; Track < 4; ++Track)
        {
            for (int32 C = 0; C < 4; ++C)
            {
                const double P = TourTireMF62::ResolveGt3TrackColdPressureKPa(Track, C);
                TestTrue(FString::Printf(TEXT("P2A Track[%d] corner[%d] cold pressure %.1f kPa within 155+-3 kPa"), Track, C, P),
                    P >= 152.0 && P <= 158.0);
            }
        }
        TestTrue(TEXT("P2A Suzuka left cold pressure < right; Monza front > Silverstone"),
            TourTireMF62::ResolveGt3TrackColdPressureKPa(2, 0) < TourTireMF62::ResolveGt3TrackColdPressureKPa(2, 1) &&
            TourTireMF62::ResolveGt3TrackColdPressureKPa(3, 0) > TourTireMF62::ResolveGt3TrackColdPressureKPa(0, 0));
    }

    // =========================================================================
    // 4. Cellasto Viscoelastic Hysteresis Bump-Stops & Heave Packers
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);

            TestTrue(FString::Printf(TEXT("P2B %s enables Cellasto hysteresis (eta=0.18, v_ref=0.12)"), Entry.Id),
                Spec.bCellastoHysteresis &&
                FMath::IsNearlyEqual(Spec.CellastoHysteresisEta, 0.18, 1.e-12) &&
                FMath::IsNearlyEqual(Spec.CellastoRefSpeedMps, 0.12, 1.e-12));

            // Exact static match at v = 0 for both bump stop and heave packer
            const double StaticBumpDefault = TourVehicle::BumpStopForceSpec(Spec, 0.055);
            const double StaticBumpZeroV = TourVehicle::BumpStopForceSpec(Spec, 0.055, 0.0);
            const double CompBump = TourVehicle::BumpStopForceSpec(Spec, 0.055, +0.40);
            const double RebBump = TourVehicle::BumpStopForceSpec(Spec, 0.055, -0.40);
            const double BumpDissPct = 100.0 * (CompBump - RebBump) / FMath::Max(1.e-6, StaticBumpDefault);

            TestEqual(FString::Printf(TEXT("P2B %s BumpStop static v=0 exact match"), Entry.Id),
                StaticBumpDefault, StaticBumpZeroV, 1.e-12);
            TestTrue(FString::Printf(TEXT("P2B %s BumpStop hysteresis Comp(%.1f) > Static(%.1f) > Reb(%.1f), diss=%.2f%%"),
                    Entry.Id, CompBump, StaticBumpDefault, RebBump, BumpDissPct),
                CompBump > StaticBumpDefault * 1.17 &&
                RebBump < StaticBumpDefault * 0.83 &&
                RebBump > 0.0 &&
                BumpDissPct > 35.0 && BumpDissPct < 36.5);

            // Symmetric 35 mm front heave packer check
            const double Travel[4] = { 0.035, 0.035, 0.0, 0.0 };
            const double VZero[4] = { 0.0, 0.0, 0.0, 0.0 };
            const double VComp[4] = { +0.40, +0.40, 0.0, 0.0 };
            const double VReb[4] = { -0.40, -0.40, 0.0, 0.0 };
            double LNull[4] = { 4000., 4000., 4000., 4000. }, ANull[4] = {};
            double LZero[4] = { 4000., 4000., 4000., 4000. }, AZero[4] = {};
            double LComp[4] = { 4000., 4000., 4000., 4000. }, AComp[4] = {};
            double LReb[4] = { 4000., 4000., 4000., 4000. }, AReb[4] = {};
            TourVehicle::AntiRollSpec(Spec, Travel, LNull, ANull);
            TourVehicle::AntiRollSpec(Spec, Travel, LZero, AZero, VZero);
            TourVehicle::AntiRollSpec(Spec, Travel, LComp, AComp, VComp);
            TourVehicle::AntiRollSpec(Spec, Travel, LReb, AReb, VReb);

            const double PStatic = LNull[0] - 4000.0;
            const double PComp = LComp[0] - 4000.0;
            const double PReb = LReb[0] - 4000.0;
            const double PackerDissPct = 100.0 * (PComp - PReb) / FMath::Max(1.e-6, PStatic);

            TestEqual(FString::Printf(TEXT("P2B %s HeavePacker static nullptr vs v=0 exact match"), Entry.Id),
                LNull[0], LZero[0], 1.e-12);
            TestTrue(FString::Printf(TEXT("P2B %s HeavePacker @35mm: static=%.1fN comp=%.1fN reb=%.1fN diss=%.2f%%"),
                    Entry.Id, PStatic, PComp, PReb, PackerDissPct),
                PComp > PStatic * 1.17 &&
                PReb < PStatic * 0.83 &&
                PackerDissPct > 35.0 && PackerDissPct < 36.5);
        }
    }

    // =========================================================================
    // 5. C-Infinity Smooth Digressive Damper Blow-Off Valve & Analytical Tangent
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);
            TestTrue(FString::Printf(TEXT("P2B %s enables C-infinity smooth digressive damper knee"), Entry.Id),
                Spec.bSmoothDigressiveKnee);

            for (int32 Axle = 0; Axle < 2; ++Axle)
            {
                const bool bFront = (Axle == 0);
                const double Vk = Spec.DamperKneeMps;
                const double TanBelow = TourVehicle::DamperTangentSpec(Spec, Vk - 0.002, bFront);
                const double TanAbove = TourVehicle::DamperTangentSpec(Spec, Vk + 0.002, bFront);
                const double JumpPct = 100.0 * FMath::Abs(TanAbove - TanBelow) / FMath::Max(1.e-6, TanBelow);
                const double TanTightBelow = TourVehicle::DamperTangentSpec(Spec, Vk - 1.e-4, bFront);
                const double TanTightAbove = TourVehicle::DamperTangentSpec(Spec, Vk + 1.e-4, bFront);
                const double TightJumpPct = 100.0 * FMath::Abs(TanTightAbove - TanTightBelow) / FMath::Max(1.e-6, TanTightBelow);

                TestTrue(FString::Printf(TEXT("P2B %s %s knee derivative C-infinity continuous (4mm/s=%.2f%% < 20%%, 0.2mm/s=%.3f%% < 1.5%% vs legacy 65%% cliff)"),
                        Entry.Id, bFront ? TEXT("F") : TEXT("R"), JumpPct, TightJumpPct),
                    JumpPct < 20.0 && TightJumpPct < 1.5);

                // Exact analytical derivative verification across [-0.90, +0.90] m/s (excluding v=0 asymmetry point)
                constexpr double Eps = 1.e-5;
                double MaxRelErrPct = 0.0;
                double PrevF = -1.e12;
                bool bMonotonic = true;
                for (int32 K = -45; K <= 45; ++K)
                {
                    const double V = K * 0.02;
                    const double F = TourVehicle::DamperForceSpec(Spec, V, bFront);
                    if (K > -45 && F < PrevF - 1.e-9) bMonotonic = false;
                    PrevF = F;
                    if (K == 0) continue;
                    const double Fd = (TourVehicle::DamperForceSpec(Spec, V + Eps, bFront)
                        - TourVehicle::DamperForceSpec(Spec, V - Eps, bFront)) / (2.0 * Eps);
                    const double Ana = TourVehicle::DamperTangentSpec(Spec, V, bFront);
                    const double RelPct = 100.0 * FMath::Abs(Fd - Ana) / FMath::Max(1.e-6, Ana);
                    MaxRelErrPct = FMath::Max(MaxRelErrPct, RelPct);
                }
                TestTrue(FString::Printf(TEXT("P2B %s %s damper monotonic=%d, max analytical tangent err=%.5f%% < 0.02%%"),
                        Entry.Id, bFront ? TEXT("F") : TEXT("R"), bMonotonic ? 1 : 0, MaxRelErrPct),
                    bMonotonic && MaxRelErrPct < 0.02);
            }
        }

        // SU7 EV legacy DamperForceBase & default FSuspensionSpec{} isolation
        const TourVehicle::FSuspensionSpec Su7Spec = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::Su7Ultra);
        TestFalse(TEXT("P2B SU7 FSuspensionSpec leaves bSmoothDigressiveKnee == false"), Su7Spec.bSmoothDigressiveKnee);
        TestFalse(TEXT("P2B SU7 FSuspensionSpec leaves bCellastoHysteresis == false"), Su7Spec.bCellastoHysteresis);
        TestEqual(TEXT("P2B Legacy DamperForceBase(0.10) exact 0-ULP"),
            TourVehicle::DamperForceBase(0.10), TourVehicle::DamperBumpBase * 0.10, 1.e-12);
        TestEqual(TEXT("P2B Legacy DamperForceBase(0.30) exact piecewise blow-off"),
            TourVehicle::DamperForceBase(0.30),
            TourVehicle::DamperBumpBase * TourVehicle::DamperKnee +
            TourVehicle::DamperBumpHigh * TourVehicle::DamperBumpBase * (0.30 - TourVehicle::DamperKnee),
            1.e-12);
    }

    // =========================================================================
    // 6. Per-Car Axle-Split Gt3UnsprungTable[5] + ResolveAxleUnsprungParams
    // =========================================================================
    {
        using namespace TourVehicle::Unsprung;
        TestEqual(TEXT("P2B Legacy Unsprung::MassKg == 45.0 preserved"), MassKg, 45.0, 1.e-12);
        TestEqual(TEXT("P2B Legacy Unsprung::TireRateNPerM == 220000.0 preserved"), TireRateNPerM, 220000.0, 1.e-12);

        const FAxleUnsprungParams Su7F = ResolveAxleUnsprungParams(ETourVehicleId::Su7Ultra, true, false);
        const FAxleUnsprungParams Su7R = ResolveAxleUnsprungParams(ETourVehicleId::Su7Ultra, false, true);
        TestTrue(TEXT("P2B SU7 ResolveAxleUnsprungParams returns exact legacy scalars"),
            Su7F.MassKg == 45.0 && Su7F.TireRateNPerM == 220000.0 && Su7F.TireDampNsPerM == 650.0 &&
            Su7R.MassKg == 45.0 && Su7R.TireRateNPerM == 220000.0 && Su7R.TireDampNsPerM == 650.0);

        constexpr double Dt60 = 1.0 / 60.0;
        constexpr int32 Sub960From60 = 16;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);

            const FAxleUnsprungParams DryF = ResolveAxleUnsprungParams(Id, true, false);
            const FAxleUnsprungParams DryR = ResolveAxleUnsprungParams(Id, false, false);
            const FAxleUnsprungParams WetF = ResolveAxleUnsprungParams(Id, true, true);
            const FAxleUnsprungParams WetR = ResolveAxleUnsprungParams(Id, false, true);

            const double FHopDryF = FMath::Sqrt((DryF.TireRateNPerM + Spec.FrontWheelRateNPerM) / DryF.MassKg) / UE_DOUBLE_TWO_PI;
            const double FHopDryR = FMath::Sqrt((DryR.TireRateNPerM + Spec.RearWheelRateNPerM) / DryR.MassKg) / UE_DOUBLE_TWO_PI;
            const double FHopWetF = FMath::Sqrt((WetF.TireRateNPerM + Spec.FrontWheelRateNPerM) / WetF.MassKg) / UE_DOUBLE_TWO_PI;
            const double FHopWetR = FMath::Sqrt((WetR.TireRateNPerM + Spec.RearWheelRateNPerM) / WetR.MassKg) / UE_DOUBLE_TWO_PI;

            Print(FString::Printf(
                TEXT("unsprung_axle car=%s mF=%.1fkg kF=%.0f(%.2fHz) mR=%.1fkg kR=%.0f(%.2fHz) wetF=%.0f(%.2fHz) wetR=%.0f(%.2fHz)"),
                Entry.Id, DryF.MassKg, DryF.TireRateNPerM, FHopDryF,
                DryR.MassKg, DryR.TireRateNPerM, FHopDryR,
                WetF.TireRateNPerM, FHopWetF, WetR.TireRateNPerM, FHopWetR));

            TestTrue(FString::Printf(TEXT("P2B %s axle-split mass/rate ordering & FIA 12.5-15.0 Hz wheel-hop band"), Entry.Id),
                DryF.MassKg >= 39.5 && DryF.MassKg <= 42.5 &&
                DryR.MassKg >= 44.5 && DryR.MassKg <= 47.5 &&
                DryF.MassKg < DryR.MassKg &&
                DryF.TireRateNPerM >= 245000.0 && DryF.TireRateNPerM <= 260000.0 &&
                DryR.TireRateNPerM >= 265000.0 && DryR.TireRateNPerM <= 280000.0 &&
                DryF.TireRateNPerM < DryR.TireRateNPerM &&
                WetF.TireRateNPerM < DryF.TireRateNPerM &&
                WetR.TireRateNPerM < DryR.TireRateNPerM &&
                FHopDryF >= 12.5 && FHopDryF <= 15.0 &&
                FHopDryR >= 12.5 && FHopDryR <= 15.0 &&
                FHopWetF >= 12.5 && FHopWetF <= 15.0 &&
                FHopWetR >= 12.5 && FHopWetR <= 15.0);

            // Closed-loop 960 Hz contact solve with axle-split unsprung & Cellasto packers (dry + wet WHB)
            for (int32 WetMode = 0; WetMode < 2; ++WetMode)
            {
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                if (WetMode == 1)
                {
                    TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
                }
                TourContact::FBody B = MakeGt3Body(Entry, Prof, 40.0);
                FBattery Pack;
                bool bLedOk = true;
                for (int32 K = 0; K < 30; ++K)
                {
                    TourContact::FControls C;
                    C.Pedal = 0.4;
                    C.Wetness = (WetMode == 1) ? 1.0 : 0.0;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedOk = bLedOk && Res.Ledger.Validate();
                }
                TestTrue(FString::Printf(TEXT("P2B %s %s 960 Hz axle-split unsprung solve ledger closure"),
                        Entry.Id, WetMode == 1 ? TEXT("WHB") : TEXT("DHE")),
                    bLedOk && FMath::IsFinite(B.X.Z) && B.V.X > 30.0);
            }
        }
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
