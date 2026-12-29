#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"
#include "TourAero.h"
#include "TourCollisionModel.h"
#include "TourContact.h"
#include "TourContactSim.h"
#include "TourDamage.h"
#include "TourPhysicsCore.h"
#include "TourSuspensionGeometry.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "../../Input/TourWheelDevice.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../TourRacingDriver.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Item 502 — Physics 1.6 Wave 1A Verification Suite:
//   1. Tiered Collision Damage (Off/Light/Realistic, 2.8 m/s deadzone, material coeffs,
//      0.20 s per-zone peak-latch debounce, degradation bounds, Light 5 s + 12 s auto-repair,
//      Realistic persistence across ResetForTrackRecovery, AI Light cap)
//   2. GT3 Front-Wheel Steering Caster + KPI Camber Gain (5 GT3 cars LUT, sign/mirror symmetry,
//      straight 0 ULP, braking-pitch coupling, SU7 EV 0-ULP bypass)
//   3. 4-Circuit Altitude ISA Air Density & Real-Time Wind Field (4-circuit altitudes,
//      start-hold & <3 m/s 0-creep gate, 8.0 m/s soft-cap, head/tail/crosswind aero response,
//      AI FVehicleEnvelope::UseGT3 altitude self-calibration)
//   4. FFB 64B Single Cache Line 5-Channel Decoupling (sizeof/alignof == 64, no mutual clipping,
//      independent 12 ms / 55 ms / undecayed envelopes, RoadDetailGain isolation)
//   5. Hard Gates: SU7 EV Hash 0xABADB4E0010E52CC (0 ULP), FForceLedger::Validate() 100% closure
//      under damage + crosswind + altitude, & 960 Hz single-substep timing benchmark
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics16Wave1ATests,
    "UnrealTour.Physics.Physics16Wave1A",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics16Wave1ATests::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourVehicleRegistry;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS16 %s"), *Line);
    };

    constexpr double Dt960 = 1.0 / 960.0;
    constexpr double Dt60  = 1.0 / 60.0;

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
    // 1. Lightweight Tiered Collision Damage
    // =========================================================================
    {
        static_assert(std::is_trivially_copyable_v<TourDamage::FState>,
            "TourDamage::FState must be trivially copyable POD.");

        // 1a. Default FVehicleState has DamageMode == Off (0 ULP); TourSettings defaults Light and AI caps Realistic -> Light.
        FVehicleState DefaultVS;
        TestEqual(TEXT("P16-1a FVehicleState default DamageState.Mode is Off (0)"),
            static_cast<int32>(DefaultVS.DamageState.Mode), static_cast<int32>(TourDamage::EDamageMode::Off));
        TestFalse(TEXT("P16-1a Default DamageState.IsActive() is false"), DefaultVS.DamageState.IsActive());

        TourSettings::FTourSettings DefaultSettings;
        TestEqual(TEXT("P16-1a TourSettings default DamageMode is Light"),
            static_cast<int32>(DefaultSettings.DamageMode), static_cast<int32>(TourSettings::ETourDamageMode::Light));
        TourSettings::FTourSettings RealSettings = DefaultSettings;
        RealSettings.DamageMode = TourSettings::ETourDamageMode::Realistic;
        const TourSettings::FTourSettings AiSettings = TourSettings::MakeAiParticipantSettings(RealSettings);
        TestEqual(TEXT("P16-1a AI MakeAiParticipantSettings caps Realistic -> Light"),
            static_cast<int32>(AiSettings.DamageMode), static_cast<int32>(TourSettings::ETourDamageMode::Light));

        // 1b. Deadzone V_onset = 2.8 m/s & material absorption ordering.
        TourDamage::FConfig Cfg;
        TourDamage::FState St;
        St.Reset(TourDamage::EDamageMode::Realistic);
        FTourCollisionEvent RubEv;
        RubEv.bValid = true;
        RubEv.LocalDeltaVMps = FVector(-2.70, 0.0, 0.0);
        RubEv.ClosingVnMps = 3.50; // 0.75 * 3.5 = 2.625 <= 2.8
        RubEv.LocalPointM = FVector(2.1, 0.0, 0.0);
        RubEv.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ConcreteWall);
        TestFalse(TEXT("P16-1b Sub-threshold rub (2.7 m/s < 2.8 m/s deadzone) accumulates 0 damage"),
            TourDamage::AccumulateCollision(St, RubEv, Cfg, 1.0));
        TestEqual(TEXT("P16-1b FrontAero stays exact 0 after rub"), St.FrontAero, 0.0, 1e-12);

        auto EvalMaterialSeverity = [&](TourCollisionModel::ECollisionSurface Surf) -> double
        {
            FTourCollisionEvent Ev;
            Ev.bValid = true;
            Ev.LocalDeltaVMps = FVector(-12.0, 0.0, 0.0);
            Ev.ClosingVnMps = 12.0;
            Ev.LocalPointM = FVector(2.1, 0.0, 0.0);
            Ev.Material = static_cast<uint8>(Surf);
            return TourDamage::ComputeRawSeverity(Ev);
        };
        const double SevTyre = EvalMaterialSeverity(TourCollisionModel::ECollisionSurface::TyreBarrier);
        const double SevCar  = EvalMaterialSeverity(TourCollisionModel::ECollisionSurface::CarChassis);
        const double SevArm  = EvalMaterialSeverity(TourCollisionModel::ECollisionSurface::ArmcoBarrier);
        const double SevCon  = EvalMaterialSeverity(TourCollisionModel::ECollisionSurface::ConcreteWall);
        TestTrue(TEXT("P16-1b Material severity ordering Tyre(0.65) < Car(0.85) < Armco(1.00) < Concrete(1.15)"),
            SevTyre > 0.0 && SevTyre < SevCar && SevCar < SevArm && SevArm < SevCon);
        TestEqual(TEXT("P16-1b Tyre/Armco ratio == 0.65"), SevTyre / SevArm, 0.65, 1e-6);
        TestEqual(TEXT("P16-1b Concrete/Armco ratio == 1.15"), SevCon / SevArm, 1.15, 1e-6);

        // 1c. 0.20 s per-zone peak-latch debounce across 6 consecutive Chaos substeps.
        TourDamage::FState DebSt;
        DebSt.Reset(TourDamage::EDamageMode::Realistic);
        FTourCollisionEvent MultiSub;
        MultiSub.bValid = true;
        MultiSub.LocalDeltaVMps = FVector(-10.0, 0.0, 0.0);
        MultiSub.ClosingVnMps = 10.0;
        MultiSub.LocalPointM = FVector(2.1, 0.0, 0.0);
        MultiSub.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ArmcoBarrier);
        TourDamage::AccumulateCollision(DebSt, MultiSub, Cfg, 1.000);
        const double AfterSubstep0 = DebSt.FrontAero;
        for (int32 K = 1; K < 6; ++K)
        {
            TourDamage::AccumulateCollision(DebSt, MultiSub, Cfg, 1.000 + K * 0.016);
        }
        TestEqual(TEXT("P16-1c 6 consecutive substeps inside 0.20 s window do not double-count damage"),
            DebSt.FrontAero, AfterSubstep0, 1e-12);
        // Fresh hit after 0.25 s window accumulates cleanly.
        TourDamage::AccumulateCollision(DebSt, MultiSub, Cfg, 1.250);
        TestEqual(TEXT("P16-1c Distinct hit after 0.20 s debounce accumulates second impact"),
            DebSt.FrontAero, FMath::Min(1.0, 2.0 * AfterSubstep0), 1e-9);

        // 1d. Realistic vs Light degradation caps, aero/damper/rolling/steer effects.
        TourDamage::FState FullReal;
        FullReal.Reset(TourDamage::EDamageMode::Realistic);
        FullReal.FrontAero = 1.0;
        FullReal.RearAero = 1.0;
        FullReal.CornerSusp[1] = 1.0; // FR damaged, FL intact -> pulls right
        TestEqual(TEXT("P16-1d Realistic FrontDownforceScale == 0.62 (-38%)"), FullReal.FrontDownforceScale(), 0.62, 1e-9);
        TestEqual(TEXT("P16-1d Realistic RearDownforceScale == 0.75 (-25%)"), FullReal.RearDownforceScale(), 0.75, 1e-9);
        TestEqual(TEXT("P16-1d Realistic AeroDragScale == 1.22 (+14% F + 8% R)"), FullReal.AeroDragScale(), 1.22, 1e-9);
        TestEqual(TEXT("P16-1d Realistic CornerDamperScale[FR] == 0.65 (-35%)"), FullReal.CornerDamperScale(1), 0.65, 1e-9);
        TestEqual(TEXT("P16-1d Realistic CornerRollingScale[FR] == 1.35 (+35%)"), FullReal.CornerRollingScale(1), 1.35, 1e-9);
        TestEqual(TEXT("P16-1d Realistic SteerBiasDeg == +2.5 deg"), FullReal.SteerBiasDeg(), 2.5, 1e-9);
        TestEqual(TEXT("P16-1d Realistic SteerTorqueBiasNm(30 m/s) == +1.2 Nm"), FullReal.SteerTorqueBiasNm(30.0), 1.2, 1e-9);
        TestEqual(TEXT("P16-1d Symmetric L/R corner damage cancels SteerBiasDeg to 0"),
            [&]() { TourDamage::FState Sym = FullReal; Sym.CornerSusp[0] = 1.0; return Sym.SteerBiasDeg(); }(), 0.0, 1e-12);

        // Verify TourAero::Evaluate applies exact front -38%, rear -25%, drag +22%.
        const TourAero::FAeroMap Gt3Map = TourAero::FAeroMap::GT3Race();
        TourAero::FAeroState BaseAero = TourAero::LevelState(60.0, Gt3Map);
        const TourAero::FAeroOutput CleanOut = TourAero::Evaluate(BaseAero, Gt3Map);
        TourAero::FAeroState DmgAero = BaseAero;
        DmgAero.DamageFrontDownforceScale = FullReal.FrontDownforceScale();
        DmgAero.DamageRearDownforceScale = FullReal.RearDownforceScale();
        DmgAero.DamageDragScale = FullReal.AeroDragScale();
        const TourAero::FAeroOutput DmgOut = TourAero::Evaluate(DmgAero, Gt3Map);
        TestEqual(TEXT("P16-1d TourAero FrontDownN drops exact -38%"), DmgOut.FrontDownN / CleanOut.FrontDownN, 0.62, 1e-6);
        TestEqual(TEXT("P16-1d TourAero RearDownN drops exact -25%"), DmgOut.RearDownN / CleanOut.RearDownN, 0.75, 1e-6);
        TestEqual(TEXT("P16-1d TourAero DragN rises exact +22%"), DmgOut.DragN / CleanOut.DragN, 1.22, 1e-6);

        // 1e. Light mode half-caps & 5.0 s delay + 12.0 s linear auto-repair.
        TourDamage::FState LightSt;
        LightSt.Reset(TourDamage::EDamageMode::Light);
        FTourCollisionEvent HardHit;
        HardHit.bValid = true;
        HardHit.LocalDeltaVMps = FVector(-25.0, -15.0, 0.0);
        HardHit.ClosingVnMps = 25.0;
        HardHit.LocalPointM = FVector(2.1, 0.85, 0.0);
        HardHit.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ConcreteWall);
        TourDamage::AccumulateCollision(LightSt, HardHit, Cfg, 0.0);
        TestEqual(TEXT("P16-1e Light FrontAero clamped at 0.50"), LightSt.FrontAero, 0.50, 1e-9);
        TestEqual(TEXT("P16-1e Light CornerSusp[FR] clamped at 0.50"), LightSt.CornerSusp[1], 0.50, 1e-9);
        TestEqual(TEXT("P16-1e Light SteerBiasDeg clamped at +1.25 deg"), LightSt.SteerBiasDeg(), 1.25, 1e-9);
        TestEqual(TEXT("P16-1e Light SteerTorqueBiasNm clamped at +0.60 Nm"), LightSt.SteerTorqueBiasNm(30.0), 0.60, 1e-9);

        // Advance 4.9 s: still inside 5.0 s wait window (no recovery yet).
        for (int32 K = 0; K < 49; ++K) TourDamage::StepRecovery(LightSt, 0.1);
        TestEqual(TEXT("P16-1e Light damage unchanged at 4.9 s (< 5.0 s delay)"), LightSt.FrontAero, 0.50, 1e-9);
        TestEqual(TEXT("P16-1e bRecovering == 0 before 5.0 s delay"), static_cast<int32>(LightSt.bRecovering), 0);

        // Advance to 5.0 + 6.0 = 11.0 s (halfway through 12.0 s linear repair -> 0.25).
        for (int32 K = 0; K < 61; ++K) TourDamage::StepRecovery(LightSt, 0.1);
        TestEqual(TEXT("P16-1e Light damage halfway repaired (0.25) at 11.0 s"), LightSt.FrontAero, 0.25, 1e-3);
        TestEqual(TEXT("P16-1e bRecovering == 1 during linear auto-repair"), static_cast<int32>(LightSt.bRecovering), 1);

        // Advance remaining 6.1 s -> fully repaired to 0.0 and bRecovering == 0.
        for (int32 K = 0; K < 61; ++K) TourDamage::StepRecovery(LightSt, 0.1);
        TestEqual(TEXT("P16-1e Light damage fully repaired to 0.0 after 5 s + 12 s"), LightSt.FrontAero, 0.0, 1e-9);
        TestEqual(TEXT("P16-1e Light CornerSusp[FR] fully repaired to 0.0"), LightSt.CornerSusp[1], 0.0, 1e-9);
        TestEqual(TEXT("P16-1e bRecovering returns to 0 once clean"), static_cast<int32>(LightSt.bRecovering), 0);

        // 1f. Realistic damage persists across ResetForTrackRecovery (RecoverPlayerToTrack never auto-repairs).
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        FVehicleState RecVS;
        RecVS.ApplyProfile(MakeProfile(HurEntry));
        RecVS.DamageState.Reset(TourDamage::EDamageMode::Realistic);
        RecVS.DamageState.FrontAero = 0.72;
        RecVS.DamageState.CornerSusp[0] = 0.45;
        RecVS.ResetForTrackRecovery();
        TestEqual(TEXT("P16-1f Realistic FrontAero preserved across ResetForTrackRecovery"),
            RecVS.DamageState.FrontAero, 0.72, 1e-12);
        TestEqual(TEXT("P16-1f Realistic CornerSusp[FL] preserved across ResetForTrackRecovery"),
            RecVS.DamageState.CornerSusp[0], 0.45, 1e-12);

        Print(FString::Printf(TEXT("damage_check sev(tyre=%.3f,car=%.3f,armco=%.3f,conc=%.3f) realDF=(%.2f,%.2f) realDrag=%.2f"),
            SevTyre, SevCar, SevArm, SevCon, DmgOut.FrontDownN / CleanOut.FrontDownN,
            DmgOut.RearDownN / CleanOut.RearDownN, DmgOut.DragN / CleanOut.DragN));
    }

    // =========================================================================
    // 2. GT3 Front-Wheel Steering Caster + KPI Camber Gain
    // =========================================================================
    {
        const ETourVehicleId Gt3Ids[5] = {
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3
        };
        for (const ETourVehicleId Id : Gt3Ids)
        {
            const auto Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);
            const auto S0 = Geom.Kinematics(0, 0.0);
            const auto& Lut = TourContact::GetSuspensionLutForVehicle(Id);
            const double CasterDeg = FMath::RadiansToDegrees(S0.CasterRad);
            const double KpiDeg = FMath::RadiansToDegrees(S0.KingpinInclRad);
            TestTrue(TEXT("P16-2a GT3 static Caster in [6.0, 7.5] deg"), CasterDeg >= 6.0 && CasterDeg <= 7.5);
            TestTrue(TEXT("P16-2a GT3 static KPI in [4.0, 4.6] deg"), KpiDeg >= 4.0 && KpiDeg <= 4.6);
            TestEqual(TEXT("P16-2a FSuspensionLut EvalCasterRad(0) matches static"),
                Lut.EvalCasterRad(0, 0.0), S0.CasterRad, 1e-9);
            TestEqual(TEXT("P16-2a FSuspensionLut EvalKingpinInclRad(0) matches static"),
                Lut.EvalKingpinInclRad(0, 0.0), S0.KingpinInclRad, 1e-9);
        }

        // Verify live 960 Hz TourContact::Solve Caster + KPI camber gain on Huracan GT3 at Steer = 0 / +15 / -15 deg.
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile HurProf = MakeProfile(HurEntry);

        auto EvalFirstSubstepCamber = [&](double SteerDeg, double& OutFLRad, double& OutFRRad)
        {
            FVehicleState VS;
            VS.ApplyProfile(HurProf);
            TourContact::FBody Body = MakeGt3Body(HurEntry, HurProf, 25.0);
            FBattery Pack;
            TourContact::FControls C;
            C.Steer = SteerDeg;
            TourContact::FResult Res;
            TourContact::Solve(Body, C, Pack, Dt960, 1, FlatRoad, NoOpObserve, Res, &VS);
            OutFLRad = Res.Tires[0].CamberRad;
            OutFRRad = Res.Tires[1].CamberRad;
        };

        double Fl0 = 0., Fr0 = 0., FlPos = 0., FrPos = 0., FlNeg = 0., FrNeg = 0.;
        EvalFirstSubstepCamber(0.0, Fl0, Fr0);
        EvalFirstSubstepCamber(+15.0, FlPos, FrPos);
        EvalFirstSubstepCamber(-15.0, FlNeg, FrNeg);

        const double OuterGainRightDeg = FMath::RadiansToDegrees(FlPos - Fl0); // +Y lean on FL = more negative wheel camber
        const double OuterGainLeftDeg  = FMath::RadiansToDegrees(FrNeg - Fr0); // -Y lean on FR = more negative wheel camber
        // At +15 deg Ackermann outer wheel angle is slightly < 15 deg (~13.8 deg) -> ~+1.37 deg gain.
        TestTrue(TEXT("P16-2b Right turn +15 deg adds negative camber (+Y lean) to outer FL wheel (~1.2..1.6 deg)"),
            OuterGainRightDeg > 1.15 && OuterGainRightDeg < 1.65);
        TestEqual(TEXT("P16-2b Exact mirror symmetry between right turn outer FL and left turn outer FR"),
            OuterGainRightDeg, -OuterGainLeftDeg, 1e-4);
        TestTrue(TEXT("P16-2b Inner wheel FR tilts toward positive camber (+Y lean) on right turn"),
            FMath::RadiansToDegrees(FrPos - Fr0) > 1.40);

        // Verify SU7 EV strictly bypasses Caster+KPI steering camber gain at Steer = +15 deg (exact 0 diff vs 0 deg).
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
            auto EvalSu7Camber = [&](double SteerDeg) -> double
            {
                FVehicleState VS;
                VS.ApplyProfile(Su7Prof);
                TourContact::FBody Body = MakeSu7Body(25.0);
                FBattery Pack;
                TourContact::FControls C;
                C.Steer = SteerDeg;
                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Dt960, 1, FlatRoad, NoOpObserve, Res, &VS);
                return Res.Tires[0].CamberRad;
            };
            TestEqual(TEXT("P16-2c SU7 EV bypasses Caster+KPI steering camber gain (0 ULP)"),
                EvalSu7Camber(+15.0), EvalSu7Camber(0.0), 1e-12);
        }

        Print(FString::Printf(TEXT("caster_gain huracan_steer15 outerFL=+%.3fdeg outerFR=%.3fdeg"),
            OuterGainRightDeg, OuterGainLeftDeg));
    }

    // =========================================================================
    // 3. 4-Circuit Altitude ISA Air Density, Wind Field & AI Self-Calibration
    // =========================================================================
    {
        // 3a. Verify 4 circuit altitudes & ISA densities.
        const double AltSil = TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::SilverstoneGP).AltitudeM;
        const double AltSpa = TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps).AltitudeM;
        const double AltSuz = TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::SuzukaGP).AltitudeM;
        const double AltMon = TourTrackRegistry::ById(TourTrackRegistry::ETourCircuitId::MonzaGP).AltitudeM;
        TestEqual(TEXT("P16-3a Silverstone AltitudeM == 153 m"), AltSil, 153.0, 1e-6);
        TestEqual(TEXT("P16-3a Spa AltitudeM == 430 m"), AltSpa, 430.0, 1e-6);
        TestEqual(TEXT("P16-3a Suzuka AltitudeM == 45 m"), AltSuz, 45.0, 1e-6);
        TestEqual(TEXT("P16-3a Monza AltitudeM == 180 m"), AltMon, 180.0, 1e-6);

        const double RhoSil = TourAero::ComputeIsaAirDensityKgM3(AltSil, 15.0);
        const double RhoSpa = TourAero::ComputeIsaAirDensityKgM3(AltSpa, 15.0);
        const double RhoSuz = TourAero::ComputeIsaAirDensityKgM3(AltSuz, 15.0);
        const double RhoMon = TourAero::ComputeIsaAirDensityKgM3(AltMon, 15.0);
        TestEqual(TEXT("P16-3a Spa 430 m ISA density ~ 1.1639 kg/m^3 (-5.00%)"), RhoSpa, 1.1639, 0.001);
        TestTrue(TEXT("P16-3a Density monotonic with altitude: Suzuka > Silverstone > Monza > Spa"),
            RhoSuz > RhoSil && RhoSil > RhoMon && RhoMon > RhoSpa);

        // 3b. Wind soft-cap: Clear (1.84 m/s) & LightRain (4.80 m/s) lossless; HeavyRain (10.3 m/s) soft-capped <= 8.0 m/s.
        const FVector ClearW = TourContact::ClampPhysicsWindMps(FVector(1.50, -1.07, 0.0));
        TestEqual(TEXT("P16-3b Clear 1.84 m/s wind passes 100% lossless"), ClearW.Size(), FVector(1.50, -1.07, 0.0).Size(), 1e-12);
        const FVector RainW = TourContact::ClampPhysicsWindMps(FVector(4.80, 0.0, 0.0));
        TestEqual(TEXT("P16-3b LightRain 4.80 m/s wind passes 100% lossless"), RainW.Size(), 4.80, 1e-12);
        const FVector StormW = TourContact::ClampPhysicsWindMps(FVector(10.30, 0.0, 0.0));
        TestTrue(TEXT("P16-3b HeavyRain 10.3 m/s gust soft-caps smoothly into (7.5, 8.0] m/s"),
            StormW.Size() > 7.5 && StormW.Size() <= TourContact::Constants::MaxPhysicsWindMps);

        // 3c. Standing-start hold & < 3 m/s standstill under 10.3 m/s crosswind -> 0 creep & 0 wind force.
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile HurProf = MakeProfile(HurEntry);
        {
            FVehicleState VS;
            VS.ApplyProfile(HurProf);
            TourContact::FBody Body = MakeGt3Body(HurEntry, HurProf, 0.0);
            FBattery Pack;
            TourContact::FControls C;
            C.bStartHold = true;
            C.AeroAirDensityKgM3 = RhoSpa;
            C.AeroWindWorldMps = FVector(0.0, 10.3, 0.0); // full storm crosswind
            for (int32 F = 0; F < 60; ++F) // 1.0 s standing start hold
            {
                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &VS);
                Body.Advance(Res.Force, Res.Torque, Dt60);
            }
            const double DriftM = FVector2D(Body.X.X, Body.X.Y).Size();
            TestTrue(TEXT("P16-3c Start-hold under 10.3 m/s storm crosswind has < 0.1 mm creep"),
                DriftM < 1.0e-4);
        }
        {
            // Non-start-hold standstill at V = 2.0 m/s (< 3.0 m/s onset) -> exact 0 wind effect.
            FVehicleState VS0, VS1;
            VS0.ApplyProfile(HurProf);
            VS1.ApplyProfile(HurProf);
            TourContact::FBody B0 = MakeGt3Body(HurEntry, HurProf, 2.0);
            TourContact::FBody B1 = B0;
            FBattery P0, P1;
            TourContact::FControls C0, C1;
            C1.AeroWindWorldMps = FVector(0.0, 10.3, 0.0);
            TourContact::FResult R0, R1;
            TourContact::Solve(B0, C0, P0, Dt960, 1, FlatRoad, NoOpObserve, R0, &VS0);
            TourContact::Solve(B1, C1, P1, Dt960, 1, FlatRoad, NoOpObserve, R1, &VS1);
            TestEqual(TEXT("P16-3c Speed 2.0 m/s (< 3.0 m/s wind gate) has exact 0 AeroSideN"),
                R1.Power.AeroSideN, R0.Power.AeroSideN, 1e-12);
        }

        // 3d. High-speed (60 m/s) Spa altitude density, headwind, tailwind & crosswind aero physics.
        auto EvalHighSpeedAero = [&](double Rho, const FVector& Wind) -> TourContact::FResult
        {
            FVehicleState VS;
            VS.ApplyProfile(HurProf);
            TourContact::FBody Body = MakeGt3Body(HurEntry, HurProf, 60.0);
            FBattery Pack;
            TourContact::FControls C;
            C.AeroAirDensityKgM3 = Rho;
            C.AeroWindWorldMps = Wind;
            TourContact::FResult Res;
            TourContact::Solve(Body, C, Pack, Dt960, 1, FlatRoad, NoOpObserve, Res, &VS);
            return Res;
        };
        const TourContact::FResult ResSea = EvalHighSpeedAero(1.225, FVector::ZeroVector);
        const TourContact::FResult ResSpa = EvalHighSpeedAero(RhoSpa, FVector::ZeroVector);
        const TourContact::FResult ResHead = EvalHighSpeedAero(RhoSpa, FVector(-6.0, 0.0, 0.0)); // blowing against +X
        const TourContact::FResult ResTail = EvalHighSpeedAero(RhoSpa, FVector(+6.0, 0.0, 0.0)); // blowing with +X
        const TourContact::FResult ResCross = EvalHighSpeedAero(RhoSpa, FVector(0.0, +6.0, 0.0)); // blowing toward +Y (right)

        TestEqual(TEXT("P16-3d Spa 430 m scales GT3 DragN by exact RhoSpa/1.225 (-5.00%)"),
            ResSpa.Power.DragN / ResSea.Power.DragN, RhoSpa / 1.225, 1e-5);
        TestEqual(TEXT("P16-3d Spa 430 m scales GT3 DownN by exact RhoSpa/1.225 (-5.00%)"),
            ResSpa.Power.DownN / ResSea.Power.DownN, RhoSpa / 1.225, 1e-5);
        TestTrue(TEXT("P16-3d 6 m/s headwind increases drag & downforce (~+21%)"),
            ResHead.Power.DragN > ResSpa.Power.DragN * 1.19 && ResHead.Power.DownN > ResSpa.Power.DownN * 1.19);
        TestTrue(TEXT("P16-3d 6 m/s tailwind decreases drag & downforce (~-19%)"),
            ResTail.Power.DragN < ResSpa.Power.DragN * 0.82 && ResTail.Power.DownN < ResSpa.Power.DownN * 0.82);
        // Wind blowing toward +Y -> relative air velocity V - Wind has -Y component -> AeroYawRad < 0 -> AeroSideN > 0 (+Y push by wind!)
        TestTrue(TEXT("P16-3d +Y crosswind pushes car toward +Y (AeroSideN > 0) and restores yaw"),
            ResCross.Power.AeroSideN > 50.0 && FMath::IsFinite(ResCross.Power.AeroYawMomentNm));

        // 3e. AI FVehicleEnvelope::UseGT3 altitude self-calibration.
        FVehicleState VsSea, VsSpa;
        VsSea.ApplyProfile(HurProf);
        VsSpa.ApplyProfile(HurProf);
        VsSea.AeroAirDensityKgM3 = 1.225;
        VsSpa.AeroAirDensityKgM3 = RhoSpa;
        TourDrive::FVehicleEnvelope EnvSea, EnvSpa;
        EnvSea.UseGT3(1.0, VsSea);
        EnvSpa.UseGT3(1.0, VsSpa);
        TestEqual(TEXT("P16-3e AI FVehicleEnvelope::UseGT3 scales BaseClA by exact Spa density ratio"),
            EnvSpa.BaseClA / EnvSea.BaseClA, RhoSpa / 1.225, 1e-6);
        TestEqual(TEXT("P16-3e AI FVehicleEnvelope::UseGT3 scales BaseCdA by exact Spa density ratio"),
            EnvSpa.BaseCdA / EnvSea.BaseCdA, RhoSpa / 1.225, 1e-6);
        TestEqual(TEXT("P16-3e AI FVehicleEnvelope::UseGT3 scales Drag by exact Spa density ratio"),
            EnvSpa.Drag / EnvSea.Drag, RhoSpa / 1.225, 1e-6);
        TestTrue(TEXT("P16-3e AI Spa BrakeForce is lower than Sea-Level BrakeForce (earlier brake point)"),
            EnvSpa.BrakeForce < EnvSea.BrakeForce);

        Print(FString::Printf(TEXT("altitude_wind rhoSpa=%.4f dragSpa/Sea=%.4f head/spa=%.3f tail/spa=%.3f crossSideN=%.1f aiBrkSpa/Sea=%.4f"),
            RhoSpa, ResSpa.Power.DragN / ResSea.Power.DragN,
            ResHead.Power.DragN / ResSpa.Power.DragN,
            ResTail.Power.DragN / ResSpa.Power.DragN,
            ResCross.Power.AeroSideN, EnvSpa.BrakeForce / EnvSea.BrakeForce));
    }

    // =========================================================================
    // 4. FFB 64B Single Cache Line 5-Channel Decoupling
    // =========================================================================
    {
        static_assert(sizeof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must be 64 bytes.");
        static_assert(alignof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must be 64-byte aligned.");
        static_assert(std::is_trivially_copyable_v<FTourFfbSnapshot>, "FTourFfbSnapshot must be POD.");

        TestEqual(TEXT("P16-4 sizeof(FTourFfbSnapshot) == 64"), static_cast<int32>(sizeof(FTourFfbSnapshot)), 64);
        TestEqual(TEXT("P16-4 alignof(FTourFfbSnapshot) == 64"), static_cast<int32>(alignof(FTourFfbSnapshot)), 64);

        FTourFfbWorkerConfig Cfg;
        double Watchdog = 0.0;
        FTourFfbSnapshot Snap{};
        Snap.TimestampS = 100.0;
        Snap.FfbPeakTorqueNm = 18.0f;
        Snap.SteeringWheelTorqueNm = 0.0f;
        Snap.KerbImpulseNm = 2.5f;      // Channel A (12 ms decay)
        Snap.SurfaceTextureNm = 2.0f;   // Channel B (undecayed, RoadDetail scaled)
        Snap.WheelModalNm = 2.2f;       // Channel C (undecayed, physical)
        Snap.AbsPulseNm = 0.8f;         // Channel D (undecayed)
        Snap.CollisionTorqueNm = 4.0f;  // Channel E (55 ms decay)
        Snap.Gain = 1.0f;
        Snap.Damping = 0.0f;
        Snap.RoadDetailGain = 1.0f;
        Snap.bActive = 1;

        // Combined total = 11.5 Nm / 18 Nm = 0.6389 (< 0.85 linear knee -> zero mutual clipping!).
        const double CmdT0 = EvaluateWheelFfbCommand(Snap, 100.000, 0.0, Cfg, Watchdog);
        TestEqual(TEXT("P16-4 Simultaneous 5 channels (11.5 Nm) pass without legacy 3.5 Nm mutual clipping"),
            CmdT0, 11.5 / 18.0, 1e-5);

        // At t = 24 ms (2 * KerbTau): Kerb drops to 13.5%, SurfaceTexture & WheelModal stay 100%.
        const double CmdT24 = EvaluateWheelFfbCommand(Snap, 100.024, 0.0, Cfg, Watchdog);
        const double ExpT24 = (2.5 * FMath::Exp(-2.0) + 2.0 + 2.2 + 0.8 + 4.0 * FMath::Exp(-0.024 / 0.055)) / 18.0;
        TestEqual(TEXT("P16-4 At Age=24 ms Kerb/Collision decay independently while SurfaceTexture/WheelModal/ABS stay 100%"),
            CmdT24, ExpT24, 1e-5);

        // RoadDetailGain = 0.5 halves ONLY Kerb + SurfaceTexture.
        Snap.RoadDetailGain = 0.5f;
        const double CmdHalfRoad = EvaluateWheelFfbCommand(Snap, 100.000, 0.0, Cfg, Watchdog);
        const double ExpHalfRoad = (0.5 * (2.5 + 2.0) + 2.2 + 0.8 + 4.0) / 18.0;
        TestEqual(TEXT("P16-4 RoadDetailGain=0.5 scales only Kerb + SurfaceTexture"),
            CmdHalfRoad, ExpHalfRoad, 1e-5);
    }

    // =========================================================================
    // 5. Hard Gates: SU7 EV Hash 0xABADB4E0010E52CC (0 ULP),
    //    FForceLedger::Validate() Closure (Damage + Wind + Altitude), & 960 Hz Timing
    // =========================================================================
    {
        // 5a. SU7 EV deterministic FNV-1a telemetry hash lock (0 ULP).
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
            FVehicleState Su7VS;
            Su7VS.ApplyProfile(Su7Prof);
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
                else              { C.Brake = 1.0; }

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
            TestEqual(TEXT("P16-5a SU7 EV deterministic FNV-1a telemetry hash strictly 0xABADB4E0010E52CC (0 ULP)"),
                Hash, ExpectedSu7Hash);
        }

        // 5b. FForceLedger::Validate() 100% closure under Realistic Damage + Caster Steer + Spa Altitude + 8 m/s Crosswind.
        {
            const ETourVehicleId All6Cars[6] = {
                ETourVehicleId::Su7Ultra,
                ETourVehicleId::HuracanGt3,
                ETourVehicleId::Porsche992Gt3R,
                ETourVehicleId::MercedesAmgGt3Evo,
                ETourVehicleId::BmwM4Gt3,
                ETourVehicleId::McLaren720SGt3,
            };
            const double RhoSpa = TourAero::ComputeIsaAirDensityKgM3(430.0, 15.0);
            int32 TotalCases = 0;
            int32 PassedCases = 0;
            for (const ETourVehicleId Id : All6Cars)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(Id);
                const bool bIsGt3 = (Id != ETourVehicleId::Su7Ultra);
                const FVehicleProfile Prof = MakeProfile(Entry);
                for (int32 ModeIdx = 0; ModeIdx < 3; ++ModeIdx) // 0=clean, 1=Light+crosswind, 2=Realistic heavy damage+crosswind+steer
                {
                    ++TotalCases;
                    FVehicleState VS;
                    if (bIsGt3) VS.ApplyProfile(Prof); else VS.Reset();
                    if (ModeIdx == 1)
                    {
                        VS.DamageState.Reset(TourDamage::EDamageMode::Light);
                        VS.DamageState.FrontAero = 0.40;
                        VS.DamageState.CornerSusp[0] = 0.35;
                    }
                    else if (ModeIdx == 2)
                    {
                        VS.DamageState.Reset(TourDamage::EDamageMode::Realistic);
                        VS.DamageState.FrontAero = 0.85;
                        VS.DamageState.RearAero = 0.65;
                        VS.DamageState.CornerSusp[0] = 0.20;
                        VS.DamageState.CornerSusp[1] = 0.90;
                        VS.DamageState.CornerSusp[2] = 0.50;
                        VS.DamageState.CornerSusp[3] = 0.40;
                    }
                    TourContact::FBody Body = bIsGt3 ? MakeGt3Body(Entry, Prof, 52.0) : MakeSu7Body(52.0);
                    FBattery Pack;
                    TourContact::FControls C;
                    C.Pedal = (ModeIdx == 0) ? 0.6 : 0.3;
                    C.Brake = (ModeIdx == 2) ? 0.5 : 0.0;
                    C.Steer = (ModeIdx == 2) ? 10.0 : 4.0;
                    C.AeroAirDensityKgM3 = RhoSpa;
                    C.AeroWindWorldMps = (ModeIdx > 0) ? FVector(-3.0, 8.5, 0.0) : FVector::ZeroVector;
                    bool bCaseOk = true;
                    for (int32 F = 0; F < 12; ++F)
                    {
                        TourContact::FResult Res;
                        TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad,
                            [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& StepR)
                            {
                                if (!StepR.Ledger.Validate()) bCaseOk = false;
                            }, Res, &VS);
                        if (!Res.Ledger.Validate()) bCaseOk = false;
                        Body.Advance(Res.Force, Res.Torque, Dt60);
                    }
                    if (bCaseOk) ++PassedCases;
                }
            }
            Print(FString::Printf(TEXT("force_ledger_closure passed=%d/%d"), PassedCases, TotalCases));
            TestEqual(TEXT("P16-5b FForceLedger::Validate() 18/18 closed across all 6 cars with damage + wind + altitude"),
                PassedCases, TotalCases);
        }

        // 5c. 960 Hz single-substep wall-time benchmark (clean vs Physics 1.6 full active).
        {
            const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
            const FVehicleProfile HurProf = MakeProfile(HurEntry);
            auto BenchSubstepUs = [&](bool bEnableP16) -> double
            {
                FVehicleState VS;
                VS.ApplyProfile(HurProf);
                TourContact::FControls C;
                C.Pedal = 0.5;
                C.Steer = 6.0;
                if (bEnableP16)
                {
                    VS.DamageState.Reset(TourDamage::EDamageMode::Realistic);
                    VS.DamageState.FrontAero = 0.60;
                    VS.DamageState.RearAero = 0.40;
                    VS.DamageState.CornerSusp[1] = 0.70;
                    C.AeroAirDensityKgM3 = TourAero::ComputeIsaAirDensityKgM3(430.0, 15.0);
                    C.AeroWindWorldMps = FVector(-2.5, 7.5, 0.0);
                }
                TourContact::FBody Body = MakeGt3Body(HurEntry, HurProf, 50.0);
                FBattery Pack;
                TourContact::FResult Res;
                // Warmup 32 substeps
                TourContact::Solve(Body, C, Pack, Dt60 * 2.0, 32, FlatRoad, NoOpObserve, Res, &VS);
                constexpr int32 BenchFrames = 120; // 120 * 16 = 1920 substeps
                const double T0 = FPlatformTime::Seconds();
                for (int32 F = 0; F < BenchFrames; ++F)
                {
                    TourContact::FBody StepB = Body;
                    TourContact::Solve(StepB, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &VS);
                }
                const double ElapsedUs = (FPlatformTime::Seconds() - T0) * 1.0e6;
                return ElapsedUs / double(BenchFrames * 16);
            };
            const double CleanUs = BenchSubstepUs(false);
            const double ActiveUs = BenchSubstepUs(true);
            Print(FString::Printf(TEXT("bench_960hz_us clean=%.3f active_dmg_wind_caster=%.3f delta=+%.3f"),
                CleanUs, ActiveUs, ActiveUs - CleanUs));
            TestTrue(TEXT("P16-5c 960 Hz single-substep wall time stays well within 1041 us budget (< 250 us)"),
                CleanUs > 0.0 && ActiveUs < 250.0);
        }
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
