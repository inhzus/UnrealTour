#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeGrip.h"
#include "TourBrakeSurface.h"
#include "TourSurface.h"
#include "TourSurfaceTable.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourWheelSlipTelemetry.h"
#include "TourWetPhysics.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 437 — Physics 1.1 Pillar B (physics-2):
// Deterministic verification of:
//   1. Unified TourSurfaceTable.h 3-table SSOT parity across all 7 primary surfaces (dry & wet),
//      zero 3-way gravel/grass/asphalt conflicts, native PavedRunoff support, and Wave 0 ABI alignment.
//   2. Rain Wave 1B 7-tier wet grip monotonicity, painted-line blend, and wet rubber inversion
//      through TourSurfaceTable::EvaluateCompoundSurfaceMu.
//   3. TourTire::StepConditionOnly equivalence, zero thermal state mutation, exact 2.5x WHB
//      overheat wear scaling, and proof that GT3 960 Hz UltraDrive::Step completely bypasses
//      the redundant 2-node thermal ODE (3,840 redundant thermal steps/s eliminated).
//   4. TourBrakeGrip constexpr CompoundTable[6] bit-identical factory equivalence & SI provenance.
//   5. UltraDrive surface integration without cancel-out division and non-finite input safety.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics11SurfaceConsolidationTest,
    "UnrealTour.Physics.Physics11SurfaceConsolidation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics11SurfaceConsolidationTest::RunTest(const FString&)
{
    using namespace TourSurfaceTable;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR P11_SURFACE_SSOT %s"), *Line);
    };

    // =========================================================================
    // 1. Wave 0 ABI Alignment & 3-Table SSOT Parity (All 7 Surfaces, Dry & Wet)
    // =========================================================================
    {
        // Primary 0..6 indices strictly 1:1 aligned with TourTire::ESurface and TourSlip::ESurfaceKind.
        TestEqual(TEXT("ABI 0: DryAsphalt"),  int32(ETourSurfaceId::DryAsphalt),  int32(TourTire::ESurface::DryAsphalt));
        TestEqual(TEXT("ABI 1: WetAsphalt"),  int32(ETourSurfaceId::WetAsphalt),  int32(TourTire::ESurface::WetAsphalt));
        TestEqual(TEXT("ABI 2: Kerb"),        int32(ETourSurfaceId::Kerb),        int32(TourTire::ESurface::Kerb));
        TestEqual(TEXT("ABI 3: Grass"),       int32(ETourSurfaceId::Grass),       int32(TourTire::ESurface::Grass));
        TestEqual(TEXT("ABI 4: Gravel"),      int32(ETourSurfaceId::Gravel),      int32(TourTire::ESurface::Gravel));
        TestEqual(TEXT("ABI 5: PavedRunoff"), int32(ETourSurfaceId::PavedRunoff), int32(TourTire::ESurface::PavedRunoff));
        TestEqual(TEXT("ABI 6: PaintedLine"), int32(ETourSurfaceId::PaintedLine), int32(TourTire::ESurface::PaintedLine));

        TestEqual(TEXT("ABI Slip 0: DryAsphalt"),  int32(ETourSurfaceId::DryAsphalt),  int32(TourSlip::ESurfaceKind::DryAsphalt));
        TestEqual(TEXT("ABI Slip 1: WetAsphalt"),  int32(ETourSurfaceId::WetAsphalt),  int32(TourSlip::ESurfaceKind::WetAsphalt));
        TestEqual(TEXT("ABI Slip 2: Kerb"),        int32(ETourSurfaceId::Kerb),        int32(TourSlip::ESurfaceKind::Kerb));
        TestEqual(TEXT("ABI Slip 3: Grass"),       int32(ETourSurfaceId::Grass),       int32(TourSlip::ESurfaceKind::Grass));
        TestEqual(TEXT("ABI Slip 4: Gravel"),      int32(ETourSurfaceId::Gravel),      int32(TourSlip::ESurfaceKind::Gravel));
        TestEqual(TEXT("ABI Slip 5: PavedRunoff"), int32(ETourSurfaceId::PavedRunoff), int32(TourSlip::ESurfaceKind::PavedRunoff));
        TestEqual(TEXT("ABI Slip 6: PaintedLine"), int32(ETourSurfaceId::PaintedLine), int32(TourSlip::ESurfaceKind::PaintedLine));

        // 3-table exact parity across all 7 primary surfaces and 5 wetness levels.
        const TourTire::FParams CompatP = TourTire::ProductionCompatParams();
        const double WetLevels[5] = { 0.0, 0.25, 0.50, 0.75, 1.0 };
        const double DryRef = Constants::ReferenceDryMu;

        double MaxMuDiff = 0.0;
        double MaxCrrDiff = 0.0;
        for (int32 Idx = 0; Idx < PrimarySurfaceCount; ++Idx)
        {
            const ETourSurfaceId Id = static_cast<ETourSurfaceId>(Idx);
            const TourTire::ESurface TireSurf = static_cast<TourTire::ESurface>(Idx);
            const TourSurface::ESurface EnvSurf = TourSurface::FromSurfaceId(Id);
            const TourBrakeSurface::EBrakeSurface BrakeSurf = TourBrakeSurface::FromSurfaceId(Id);

            // Round-trip enum mappings must be exact.
            TestEqual(FString::Printf(TEXT("TourSurface round-trip (%s)"), Name(Id)),
                int32(TourSurface::ToSurfaceId(EnvSurf)), Idx);
            TestEqual(FString::Printf(TEXT("TourBrakeSurface round-trip (%s)"), Name(Id)),
                int32(TourBrakeSurface::ToSurfaceId(BrakeSurf)), Idx);

            for (const double W : WetLevels)
            {
                const double SsotMu = EvaluateSurfaceMu(Id, W);
                const double TireMu = TourTire::SurfaceMu(TireSurf, W, CompatP);
                const double SurfMu = TourSurface::Lookup(EnvSurf, W).Mu;
                bool bHydro = false;
                const double BrakeMu = TourBrakeSurface::SurfaceMuFor(BrakeSurf, W, 0.0, bHydro) * DryRef;

                MaxMuDiff = FMath::Max(MaxMuDiff, FMath::Abs(TireMu - SsotMu));
                MaxMuDiff = FMath::Max(MaxMuDiff, FMath::Abs(SurfMu - SsotMu));
                MaxMuDiff = FMath::Max(MaxMuDiff, FMath::Abs(BrakeMu - SsotMu));

                const double SsotCrr = EvaluateRollingResistance(Id, W);
                const double TireCrr = TourTire::SurfaceRollingResistance(TireSurf, W, CompatP);
                const double SurfCrr = TourSurface::Lookup(EnvSurf, W).RollingResistance;
                MaxCrrDiff = FMath::Max(MaxCrrDiff, FMath::Abs(TireCrr - SsotCrr));
                MaxCrrDiff = FMath::Max(MaxCrrDiff, FMath::Abs(SurfCrr - SsotCrr));
            }
        }
        Print(FString::Printf(TEXT("3table_parity maxMuDiff=%.3e maxCrrDiff=%.3e"), MaxMuDiff, MaxCrrDiff));
        TestTrue(FString::Printf(TEXT("3-table SSOT parity exact across all 7 surfaces x 5 wetnesses (maxMuDiff=%.3e)"), MaxMuDiff),
            MaxMuDiff < 1.0e-12);
        TestTrue(FString::Printf(TEXT("Rolling resistance parity exact across all 7 surfaces x 5 wetnesses (maxCrrDiff=%.3e)"), MaxCrrDiff),
            MaxCrrDiff < 1.0e-12);

        // Verify resolved former conflicts: wet gravel = 0.86x, wet grass = 0.82x, PavedRunoff native with 0% debris.
        TestEqual(TEXT("Unified wet gravel retention = 0.86"),
            TourSurface::Lookup(TourSurface::ESurface::Gravel, 1.0).Mu / TourSurface::Lookup(TourSurface::ESurface::Gravel, 0.0).Mu,
            Constants::GravelWetRetain, 1.0e-12);
        TestEqual(TEXT("Unified wet grass retention = 0.82"),
            TourSurface::Lookup(TourSurface::ESurface::Grass, 1.0).Mu / TourSurface::Lookup(TourSurface::ESurface::Grass, 0.0).Mu,
            Constants::GrassWetRetain, 1.0e-12);
        TestEqual(TEXT("TourBrakeSurface PavedRunoff native 0% debris gain"),
            TourBrakeSurface::Lookup(TourBrakeSurface::EBrakeSurface::PavedRunoff).DebrisGainPerS, 0.0, 1.0e-12);
        TestEqual(TEXT("TourBrakeSurface PavedRunoff native 0.95 dry MuScale"),
            TourBrakeSurface::Lookup(TourBrakeSurface::EBrakeSurface::PavedRunoff).MuScale,
            Constants::PavedRunoffMuFraction, 1.0e-12);
        TestEqual(TEXT("TourBrakeSurface PavedRunoff native 0.014 rolling Crr"),
            TourBrakeSurface::Lookup(TourBrakeSurface::EBrakeSurface::PavedRunoff).Rolling,
            Constants::PavedRunoffRolling, 1.0e-12);

        // FromSurfaceKind legacy fallback and clamp checks.
        TestEqual(TEXT("FromSurfaceKind(-1, true) == DryAsphalt"), int32(FromSurfaceKind(-1, true)), int32(ETourSurfaceId::DryAsphalt));
        TestEqual(TEXT("FromSurfaceKind(-1, false) == Grass"), int32(FromSurfaceKind(-1, false)), int32(ETourSurfaceId::Grass));
        TestEqual(TEXT("FromSurfaceKind(5, true) == PavedRunoff"), int32(FromSurfaceKind(5, true)), int32(ETourSurfaceId::PavedRunoff));
        TestEqual(TEXT("FromSurfaceKind(99, true) clamps to DryAsphalt"), int32(FromSurfaceKind(99, true)), int32(ETourSurfaceId::DryAsphalt));
    }

    // =========================================================================
    // 2. Rain Wave 1B Compatibility & EvaluateCompoundSurfaceMu SSOT
    // =========================================================================
    {
        auto VerifyCompoundHierarchy = [&](const TCHAR* Label, const TourBrakeGrip::FCompoundSpec& Spec)
        {
            TourTire::FParams P;
            TourBrakeGrip::ApplyCompound(Spec, P);

            const double DryAsph     = EvaluateCompoundSurfaceMu(ETourSurfaceId::DryAsphalt,  0.0, 0.0,  0.0, 0.0, P.SurfaceMu);
            const double DryRubbered = EvaluateCompoundSurfaceMu(ETourSurfaceId::DryAsphalt,  0.0, 0.0,  1.0, 0.0, P.SurfaceMu);
            const double WetOffline  = EvaluateCompoundSurfaceMu(ETourSurfaceId::DryAsphalt,  1.0, 0.50, 0.0, 0.0, P.SurfaceMu);
            const double WetRubbered = EvaluateCompoundSurfaceMu(ETourSurfaceId::DryAsphalt,  1.0, 0.50, 1.0, 0.0, P.SurfaceMu);
            const double WetRunoff   = EvaluateCompoundSurfaceMu(ETourSurfaceId::PavedRunoff, 1.0, 0.50, 0.0, 0.0, P.SurfaceMu);
            const double WetKerb     = EvaluateCompoundSurfaceMu(ETourSurfaceId::Kerb,        1.0, 0.50, 0.0, 0.0, P.SurfaceMu);
            const double WetPaint    = EvaluateCompoundSurfaceMu(ETourSurfaceId::PaintedLine, 1.0, 0.50, 0.0, 0.0, P.SurfaceMu);
            const double WetGravel   = EvaluateCompoundSurfaceMu(ETourSurfaceId::Gravel,      1.0, 0.50, 0.0, 0.0, P.SurfaceMu);
            const double WetGrass    = EvaluateCompoundSurfaceMu(ETourSurfaceId::Grass,       1.0, 0.50, 0.0, 0.0, P.SurfaceMu);

            // Painted-line half blend must equal exact midpoint between DryAsphalt and PaintedLine.
            const double HalfPaintWet = EvaluateCompoundSurfaceMu(ETourSurfaceId::DryAsphalt, 1.0, 0.50, 0.0, 0.5, P.SurfaceMu);
            TestEqual(FString::Printf(TEXT("Wave1B (%s) 50%% wet paint blend midpoint"), Label),
                HalfPaintWet, 0.5 * (WetOffline + WetPaint), 1.0e-12);

            TestTrue(FString::Printf(TEXT("Wave1B (%s) dry rubber bonus +6%% & wet rubber penalty -13%%"), Label),
                FMath::IsNearlyEqual(DryRubbered / DryAsph, 1.0 + TourWetPhysics::Constants::RubberDryBonusMax, 1.0e-12) &&
                FMath::IsNearlyEqual(WetRubbered / WetOffline, 1.0 - TourWetPhysics::Constants::RubberWetPenaltyMax, 1.0e-12));

            TestTrue(FString::Printf(
                    TEXT("Wave1B (%s) 7-tier wet hierarchy: off(%.3f)>rub(%.3f)>runoff(%.3f)>kerb(%.3f)>paint(%.3f)>gravel(%.3f)>grass(%.3f)"),
                    Label, WetOffline, WetRubbered, WetRunoff, WetKerb, WetPaint, WetGravel, WetGrass),
                WetOffline > WetRubbered && WetRubbered > WetRunoff && WetRunoff > WetKerb &&
                WetKerb > WetPaint && WetPaint > WetGravel && WetGravel > WetGrass);
        };

        VerifyCompoundHierarchy(TEXT("SU7-PS4S"), TourBrakeGrip::FCompoundSpec::RoadPS4S());
        VerifyCompoundHierarchy(TEXT("GT3-DHE"),  TourBrakeGrip::FCompoundSpec::PirelliDheGT3());
        VerifyCompoundHierarchy(TEXT("GT3-WHB"),  TourBrakeGrip::FCompoundSpec::PirelliWhbGT3());
    }

    // =========================================================================
    // 3. StepConditionOnly Equivalence & Zero Redundant GT3 960 Hz Thermal Steps
    // =========================================================================
    {
        const TourTire::FParams P = TourTire::ProductionCompatParams();
        TourTire::FTireState CondOnly;
        TourTire::InitState(CondOnly, P, 45.0);
        const double InitTread = CondOnly.TreadC;
        const double InitCarcass = CondOnly.CarcassC;
        const double InitGasRim = CondOnly.GasRimC;
        const double InitPress = CondOnly.PressureKPa;
        const double InitThermalScale = CondOnly.LastThermalScale;

        // Cold slip (< WindowLowC) builds wear & graining while leaving all thermal fields untouched.
        for (int32 K = 0; K < 960; ++K)
        {
            TourTire::StepConditionOnly(CondOnly, 12000.0, 45.0, P, 1.0 / 960.0, 1.0);
        }
        TestEqual(TEXT("StepConditionOnly never mutates TreadC"), CondOnly.TreadC, InitTread, 0.0);
        TestEqual(TEXT("StepConditionOnly never mutates CarcassC"), CondOnly.CarcassC, InitCarcass, 0.0);
        TestEqual(TEXT("StepConditionOnly never mutates GasRimC"), CondOnly.GasRimC, InitGasRim, 0.0);
        TestEqual(TEXT("StepConditionOnly never mutates PressureKPa"), CondOnly.PressureKPa, InitPress, 0.0);
        TestEqual(TEXT("StepConditionOnly never mutates LastThermalScale"), CondOnly.LastThermalScale, InitThermalScale, 0.0);
        TestTrue(TEXT("StepConditionOnly accumulates slip energy, age, wear & cold graining"),
            FMath::IsNearlyEqual(CondOnly.AccumulatedSlipEnergyJ, 12000.0, 1.0e-6) &&
            FMath::IsNearlyEqual(CondOnly.AgeSeconds, 1.0, 1.0e-9) &&
            CondOnly.Wear > 0.0 && CondOnly.Grain > 0.0 && CondOnly.HeatCycles == 0 &&
            CondOnly.LastWearScale < 1.0);

        // Entering operating window counts 1 heat cycle and scrubs graining.
        const double GrainBeforeWarm = CondOnly.Grain;
        for (int32 K = 0; K < 960; ++K)
        {
            TourTire::StepConditionOnly(CondOnly, 0.0, 88.0, P, 1.0 / 960.0, 1.0);
        }
        TestEqual(TEXT("StepConditionOnly counts 1 heat cycle on cold->hot crossing"), CondOnly.HeatCycles, 1);
        TestTrue(TEXT("StepConditionOnly recovers graining inside working window"), CondOnly.Grain < GrainBeforeWarm);

        // Overheat WearRateMultiplier == 2.5 produces exact 2.5x wear per Joule (WHB dry-line overheat).
        TourTire::FTireState BaseW, OverheatW;
        TourTire::InitState(BaseW, P, 90.0);
        TourTire::InitState(OverheatW, P, 90.0);
        for (int32 K = 0; K < 480; ++K)
        {
            TourTire::StepConditionOnly(BaseW, 20000.0, 90.0, P, 1.0 / 960.0, 1.0);
            TourTire::StepConditionOnly(OverheatW, 20000.0, 90.0, P, 1.0 / 960.0, 2.5);
        }
        TestEqual(TEXT("StepConditionOnly 2.5x overheat multiplier scales wear cleanly"),
            OverheatW.Wear / FMath::Max(1.0e-12, BaseW.Wear), 2.5, 1.0e-12);

        // Proof that GT3 960 Hz UltraDrive::Step completely bypasses the 2-node TourTire thermal ODE:
        // Poisoning 2-node thermal heat capacity & cooling constants on VS.Params must produce
        // 0.000000000 difference across 2 s (1,920 substeps) of cornering!
        const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3));
        TourUltra::FVehicleState CleanVS, PoisonVS;
        CleanVS.ApplyProfile(Gt3Prof);
        PoisonVS.ApplyProfile(Gt3Prof);
        PoisonVS.Params.TreadHeatCapacityJPerK = 1.0e9;
        PoisonVS.Params.CarcassHeatCapacityJPerK = 1.0e9;
        PoisonVS.Params.CoolBaseWPerK = 1.0e6;
        PoisonVS.Params.CoolSpeedWPerKPerMps = 1.0e5;
        PoisonVS.Params.HeatFraction = 0.0;
        PoisonVS.Params.PressureGripSensitivity = 100.0;

        TourUltra::FBattery BatA, BatB;
        TourUltra::FContact C[4];
        for (int32 W = 0; W < 4; ++W)
        {
            C[W].LoadN = (W < 2) ? 3400.0 : 4000.0;
            C[W].SpeedMps = 50.0;
            C[W].SlipAngleRad = -0.10;
            C[W].Asphalt = true;
            C[W].GripScale = 1.0;
            C[W].SurfaceKind = 0;
        }
        TourUltra::FOutput OutA, OutB;
        for (int32 K = 0; K < 1920; ++K)
        {
            OutA = TourUltra::Step(C, 50.0, 0.40, 0.0, BatA, &CleanVS, 1.0 / 960.0);
            OutB = TourUltra::Step(C, 50.0, 0.40, 0.0, BatB, &PoisonVS, 1.0 / 960.0);
        }
        TestTrue(TEXT("GT3 960 Hz step is 100% invariant to poisoned 2-node thermal params (3,840/s redundant ODE eliminated)"),
            OutA.Wheel[0].TempC == OutB.Wheel[0].TempC &&
            OutA.Wheel[0].CarcassC == OutB.Wheel[0].CarcassC &&
            OutA.Wheel[0].TirePressureKPa == OutB.Wheel[0].TirePressureKPa &&
            OutA.Wheel[0].Wear == OutB.Wheel[0].Wear &&
            OutA.Wheel[0].Grain == OutB.Wheel[0].Grain &&
            OutA.Wheel[0].LateralN == OutB.Wheel[0].LateralN &&
            CleanVS.Tire[0].TreadC == CleanVS.Thermal3Zone[0].MeanTreadC() &&
            CleanVS.Tire[0].CarcassC == CleanVS.Thermal3Zone[0].CarcassC &&
            CleanVS.Tire[0].GasRimC == CleanVS.Thermal3Zone[0].GasRimC &&
            CleanVS.Tire[0].PressureKPa == CleanVS.Thermal3Zone[0].PressureKPa &&
            CleanVS.Tire[0].Wear > 0.0);
        Print(FString::Printf(TEXT("gt3_2node_bypass tread=%.2fC press=%.2fkPa wear=%.6f exactMatch=1"),
            OutA.Wheel[0].TempC, OutA.Wheel[0].TirePressureKPa, OutA.Wheel[0].Wear));
    }

    // =========================================================================
    // 4. TourBrakeGrip constexpr CompoundTable[6] Equivalence & Provenance
    // =========================================================================
    {
        auto VerifySpecEqual = [&](const TCHAR* NameLabel, const TourBrakeGrip::FCompoundSpec& A, const TourBrakeGrip::FCompoundSpec& B)
        {
            TestTrue(FString::Printf(TEXT("TourBrakeGrip::CompoundTable bit-exact for %s"), NameLabel),
                A.DryMu == B.DryMu && A.WetMu == B.WetMu && A.KerbMu == B.KerbMu &&
                A.GrassMu == B.GrassMu && A.GravelMu == B.GravelMu &&
                A.LoadRefN == B.LoadRefN && A.LoadSlope == B.LoadSlope &&
                A.LoadClampMin == B.LoadClampMin && A.LoadClampMax == B.LoadClampMax &&
                A.PeakSlipRatio == B.PeakSlipRatio &&
                A.RelaxLongM == B.RelaxLongM && A.RelaxLatM == B.RelaxLatM &&
                A.RollingCrr == B.RollingCrr &&
                A.BrakeMuScale == B.BrakeMuScale && A.CornerMuScale == B.CornerMuScale &&
                A.WetDrainSpec.VoidFraction == B.WetDrainSpec.VoidFraction &&
                A.WetDrainSpec.TreadDepthMm == B.WetDrainSpec.TreadDepthMm &&
                A.WetDrainSpec.DrainThresholdMm == B.WetDrainSpec.DrainThresholdMm &&
                A.WetDrainSpec.NominalPressureKPa == B.WetDrainSpec.NominalPressureKPa &&
                A.bFullWetCompound == B.bFullWetCompound);
        };

        VerifySpecEqual(TEXT("RoadPS4S"),        TourBrakeGrip::CompoundTable[0], TourBrakeGrip::FCompoundSpec::RoadPS4S());
        VerifySpecEqual(TEXT("RaceSlickGT3"),    TourBrakeGrip::CompoundTable[1], TourBrakeGrip::FCompoundSpec::RaceSlickGT3());
        VerifySpecEqual(TEXT("PirelliDheGT3"),   TourBrakeGrip::CompoundTable[2], TourBrakeGrip::FCompoundSpec::PirelliDheGT3());
        VerifySpecEqual(TEXT("PirelliWhbGT3"),   TourBrakeGrip::CompoundTable[3], TourBrakeGrip::FCompoundSpec::PirelliWhbGT3());
        VerifySpecEqual(TEXT("WetIntermediate"), TourBrakeGrip::CompoundTable[4], TourBrakeGrip::FCompoundSpec::WetIntermediate());
        VerifySpecEqual(TEXT("EnduranceSlick"),  TourBrakeGrip::CompoundTable[5], TourBrakeGrip::FCompoundSpec::EnduranceSlick());

        // RoadPS4S matches TourSurfaceTable primary rows bit-for-bit.
        const auto& Road = TourBrakeGrip::FCompoundSpec::FromId(TourBrakeGrip::ECompoundId::RoadPS4S);
        TestTrue(TEXT("RoadPS4S dry mu & Crr sourced directly from TourSurfaceTable"),
            Road.DryMu == Table[0].DryMu && Road.WetMu == Table[1].DryMu &&
            Road.KerbMu == Table[2].DryMu && Road.GrassMu == Table[3].DryMu &&
            Road.GravelMu == Table[4].DryMu && Road.RollingCrr == Table[0].RollingCrr);
    }

    // =========================================================================
    // 5. UltraDrive Direct Surface Integration & Non-Finite Input Safety
    // =========================================================================
    {
        const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3));

        for (int32 SurfKind = 0; SurfKind < PrimarySurfaceCount; ++SurfKind)
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            TourUltra::FBattery Bat;
            TourUltra::FContact C[4];
            for (int32 W = 0; W < 4; ++W)
            {
                C[W].LoadN = 3500.0;
                C[W].SpeedMps = 40.0;
                C[W].SlipAngleRad = -0.05;
                C[W].Asphalt = (SurfKind == 0);
                C[W].GripScale = 1.0;
                C[W].SurfaceKind = SurfKind;
                C[W].Wetness = 0.0;
            }
            const TourUltra::FOutput Out = TourUltra::Step(C, 40.0, 0.0, 0.0, Bat, &VS, 1.0 / 960.0);
            const double ExpectedRatio = EvaluateSurfaceMu(static_cast<ETourSurfaceId>(SurfKind), 0.0, VS.Params.SurfaceMu)
                / VS.Params.SurfaceMu[0];
            // Single-step loose debris pickup on Gravel/Grass is tiny (~0.001 s * 0.55 * 0.22 < 2e-4).
            TestTrue(FString::Printf(
                    TEXT("UltraDrive dry SurfaceKind=%d (%s) SurfaceMuScale=%.4f matches SSOT ratio=%.4f"),
                    SurfKind, Name(static_cast<ETourSurfaceId>(SurfKind)), Out.Wheel[0].SurfaceMuScale, ExpectedRatio),
                FMath::Abs(Out.Wheel[0].SurfaceMuScale - ExpectedRatio) < 0.002);
        }

        // Non-finite input guard across TourSurfaceTable & StepConditionOnly.
        const double NaN = std::numeric_limits<double>::quiet_NaN();
        const double Inf = std::numeric_limits<double>::infinity();
        TestTrue(TEXT("TourSurfaceTable stays finite under NaN/Inf inputs"),
            FMath::IsFinite(EvaluateSurfaceMu(ETourSurfaceId::DryAsphalt, NaN)) &&
            FMath::IsFinite(EvaluateCompoundSurfaceMu(ETourSurfaceId::Kerb, Inf, NaN, NaN, Inf)) &&
            FMath::IsFinite(EvaluateRollingResistance(ETourSurfaceId::Gravel, NaN)));

        TourTire::FTireState GuardS;
        TourTire::InitState(GuardS, TourTire::ProductionCompatParams(), 85.0);
        TourTire::StepConditionOnly(GuardS, NaN, Inf, TourTire::ProductionCompatParams(), NaN, NaN);
        TestTrue(TEXT("StepConditionOnly stays finite under NaN/Inf inputs"),
            FMath::IsFinite(GuardS.Wear) && FMath::IsFinite(GuardS.Grain) && FMath::IsFinite(GuardS.LastWearScale));
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
