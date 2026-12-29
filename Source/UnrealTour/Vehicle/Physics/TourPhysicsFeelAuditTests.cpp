#include "TourPhysicsFeelAudit.h"
#include "TourBrakeAero.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

// Physics 2.0 Wave 1 Acceptance Test:
//   - Runs the 6-dimension read-only TourPhysicsFeelAudit suite headlessly
//   - Verifies deterministic repeatability (exact digest lock)
//   - Verifies Unified GT3 Wear SSOT (zero drift between ZoneWear & TS.Wear)
//   - Verifies TourBrakeAero::Su7ActiveAero rename parity
//   - Verifies sizeof(FTourFfbSnapshot) == 64 & FForceLedger::Validate() == 0 fails
//   - Emits human-readable baseline report to Saved/PhysicsFeelAudit/wave1_feel_audit.txt
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysicsFeelAuditTest, "UnrealTour.Drive.PhysicsFeelAudit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysicsFeelAuditTest::RunTest(const FString&)
{
    using namespace TourPhysicsFeelAudit;

    const FFeelAuditReport R1 = RunFullAudit();
    const FFeelAuditReport R2 = RunFullAudit();
    const FString Text = FormatHumanReadableReport(R1);

    TArray<FString> Lines;
    Text.ParseIntoArrayLines(Lines, false);
    for (const FString& Line : Lines)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR FEELAUDIT %s"), *Line);
    }

    // Persist baseline snapshot for report & HTML proof generation.
    const FString OutDir = FPaths::ProjectSavedDir() / TEXT("PhysicsFeelAudit");
    IFileManager::Get().MakeDirectory(*OutDir, true);
    FFileHelper::SaveStringToFile(Text, *(OutDir / TEXT("wave1_feel_audit.txt")));

    // 1. Steering Honesty invariants
    TestEqual(TEXT("FeelAudit-1 Steering Honesty covers 80/150/240 km/h"), R1.SteeringHonesty.Num(), 3);
    if (R1.SteeringHonesty.Num() == 3)
    {
        TestTrue(TEXT("FeelAudit-1 Steady lock tapers monotonically with speed (80 > 150 > 240 km/h)"),
            R1.SteeringHonesty[0].SteadyTargetDeg > R1.SteeringHonesty[1].SteadyTargetDeg &&
            R1.SteeringHonesty[1].SteadyTargetDeg > R1.SteeringHonesty[2].SteadyTargetDeg);
        TestTrue(TEXT("FeelAudit-1 240 km/h countersteer unlocks full PhysicalSteerLimitDeg"),
            R1.SteeringHonesty[2].CountersteerUnlockDeg >= R1.SteeringHonesty[2].PhysicalLimitDeg * 0.99);
    }

    // 2. Trail-Braking Linearity invariants
    TestTrue(TEXT("FeelAudit-2 Linear trail-braking 5%-35% strictly monotonic with high R^2"),
        R1.TrailBrakeLinear.bStrictlyMonotonic && R1.TrailBrakeLinear.LinearityR2 > 0.95);
    TestTrue(TEXT("FeelAudit-2 Gamepad BrakeGamma=1.55 strictly monotonic and finer at 10% pedal"),
        R1.TrailBrakeGamepad.bStrictlyMonotonic &&
        R1.TrailBrakeGamepad.DecelAt10PctG < R1.TrailBrakeLinear.DecelAt10PctG);
    TestTrue(TEXT("FeelAudit-2 Bosch M5 ABS triggers cleanly above light trail-brake zone"),
        R1.TrailBrakeLinear.AbsOnsetPedalPct >= 35.0 && R1.TrailBrakeLinear.AbsOnsetPedalPct <= 100.0);

    // 3. FFB Richness & Clipping invariants across all 5 GT3s
    TestEqual(TEXT("FeelAudit-3 FFB audit covers all 5 GT3 vehicles"), R1.FfbCars.Num(), 5);
    for (const auto& F : R1.FfbCars)
    {
        TestTrue(*FString::Printf(TEXT("FeelAudit-3 %s FFB torque finite, rich and low-clip (peak=%.2f Nm, clip=%.1f%%)"),
            *F.CarName, F.PeakTorqueNm, F.ClipRatioPct),
            FMath::IsFinite(F.PeakTorqueNm) && F.PeakTorqueNm > 4.0 && F.PeakTorqueNm < 30.0 && F.ClipRatioPct < 25.0);
    }

    // 4. 49.5 mm Serrated Kerb Wheel-Hop baseline invariants
    TestEqual(TEXT("FeelAudit-4 Kerb baseline covers 120 & 180 km/h"), R1.KerbHopBaseline.Num(), 2);
    for (const auto& K : R1.KerbHopBaseline)
    {
        TestTrue(*FString::Printf(TEXT("FeelAudit-4 %.0f km/h kerb produces measurable unsprung excursion (%.1f mm) & load ripple (%.1f%%)"),
            K.SpeedKph, K.UnsprungExcursionMm, K.LoadRipplePct),
            K.UnsprungExcursionMm > 10.0 && K.LoadRipplePct > 1.0 && K.UnsprungRipplePct > 1.0);
    }

    // 5. 5-Car GT3 Cornering Character invariants
    TestEqual(TEXT("FeelAudit-5 Cornering character covers all 5 GT3 vehicles"), R1.Gt3Character.Num(), 5);
    for (const auto& C : R1.Gt3Character)
    {
        TestTrue(*FString::Printf(TEXT("FeelAudit-5 %s apex grip & turn-in response physical (lat=%.3f g, yawGain=%.2f)"),
            *C.CarName, C.ApexLatG, C.TurnInYawGainDpsPerDeg),
            C.ApexLatG > 1.2 && C.ApexLatG < 2.6 && C.TurnInYawGainDpsPerDeg > 3.0);
    }

    // 6. 960 Hz Performance, Force Ledger, Unified Wear SSOT & Rename Parity
    TestEqual(TEXT("FeelAudit-6 FForceLedger::Validate() 0 failures"), R1.PerfAndIntegrity.LedgerFailures, 0);
    TestTrue(TEXT("FeelAudit-6 Checked > 3,000 ledger substeps"), R1.PerfAndIntegrity.LedgerChecks >= 3000);
    TestEqual(TEXT("FeelAudit-6 sizeof(FTourFfbSnapshot) == 64"), R1.PerfAndIntegrity.FfbSnapshotBytes, 64);
    TestTrue(TEXT("FeelAudit-6 Unified GT3 Wear SSOT max|TS.Wear - MeanZoneWear| == 0"),
        R1.PerfAndIntegrity.WearSsotMaxDivergence < 1.e-12);
    TestTrue(TEXT("FeelAudit-6 3-zone asymmetric wear differentiates inner/outer ribs under camber"),
        R1.PerfAndIntegrity.WearInnerOuterDelta > 1.e-6);
    TestTrue(TEXT("FeelAudit-6 Legacy TourBrakes cold-field audit reports exact non-zero bytes"),
        R1.PerfAndIntegrity.LegacyCompatBrakesBytes > 0 &&
        R1.PerfAndIntegrity.VehicleStateBytes > R1.PerfAndIntegrity.LegacyCompatBrakesBytes);
    TestTrue(TEXT("FeelAudit-6 TourBrakeAero::Su7ActiveAero matches compatibility alias"),
        TourBrakeAero::FActiveAeroSpec::Su7ActiveAero().BrakeDeltaClA ==
        TourBrakeAero::FActiveAeroSpec::GT3Race().BrakeDeltaClA);

    // Determinism & master gate
    TestEqual(TEXT("FeelAudit Deterministic digest repeats bit-identically"), R1.DeterministicDigest, R2.DeterministicDigest);
    TestTrue(TEXT("FeelAudit Deterministic digest is non-zero"), R1.DeterministicDigest != 0);
    TestTrue(TEXT("FeelAudit All 6 gates pass"), R1.bAllGatesPass);
    return true;
}
#endif
