#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "../TourMode.h"
#include "TourVehicleRegistry.h"
#include "TourVehicleTypes.h"
#include "Physics/TourTire.h"
#include "Physics/TourWheelSlipTelemetry.h"
#include <type_traits>

#if WITH_DEV_AUTOMATION_TESTS

// Deterministic Wave 0 contract test for the frozen unified tire slip / surface telemetry POD,
// per-vehicle tire widths, ATourDriver read-only accessor, and canonical intensity helpers.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWheelSlipContractTest, "UnrealTour.Vehicle.WheelSlipContract",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWheelSlipContractTest::RunTest(const FString&)
{
    using namespace TourSlip;

    // 1. POD size, alignment, trivial-copyability & default invariants.
    static_assert(std::is_trivially_copyable_v<FWheelSlipVfxAudioState>, "FWheelSlipVfxAudioState must be trivially copyable");
    static_assert(sizeof(FWheelSlipVfxAudioState) == 136, "FWheelSlipVfxAudioState must stay 136 bytes");
    static_assert(alignof(FWheelSlipVfxAudioState) == 4, "FWheelSlipVfxAudioState must stay 4-byte aligned");
    static_assert(std::is_trivially_copyable_v<FCarSlipTelemetrySnapshot>, "FCarSlipTelemetrySnapshot must be trivially copyable");
    static_assert(sizeof(FCarSlipTelemetrySnapshot) == 560, "FCarSlipTelemetrySnapshot must stay 560 bytes");

    TestEqual(TEXT("FWheelSlipVfxAudioState sizeof == 136"), int32(sizeof(FWheelSlipVfxAudioState)), 136);
    TestEqual(TEXT("FWheelSlipVfxAudioState alignof == 4"), int32(alignof(FWheelSlipVfxAudioState)), 4);
    TestEqual(TEXT("FCarSlipTelemetrySnapshot sizeof == 560"), int32(sizeof(FCarSlipTelemetrySnapshot)), 560);

    const FWheelSlipVfxAudioState DefaultState;
    TestTrue(TEXT("Default ContactNormal is +Z unit"), DefaultState.ContactNormal.Equals(FVector3f(0.f, 0.f, 1.f), 1e-6f));
    TestTrue(TEXT("Default WheelLongAxis is +X unit"), DefaultState.WheelLongAxis.Equals(FVector3f(1.f, 0.f, 0.f), 1e-6f));
    TestEqual(TEXT("Default BurnoutIntensity == 0"), DefaultState.BurnoutIntensity, 0.f);
    TestEqual(TEXT("Default DriftIntensity == 0"), DefaultState.DriftIntensity, 0.f);
    TestEqual(TEXT("Default LockupIntensity == 0"), DefaultState.LockupIntensity, 0.f);
    TestEqual(TEXT("Default GravelDustIntensity == 0"), DefaultState.GravelDustIntensity, 0.f);
    TestEqual(TEXT("Default WetSprayIntensity == 0"), DefaultState.WetSprayIntensity, 0.f);
    TestEqual(TEXT("Default SurfaceKind == DryAsphalt"), uint8(DefaultState.SurfaceKind), uint8(ESurfaceKind::DryAsphalt));
    TestEqual(TEXT("Default bSupported == 0"), DefaultState.bSupported, uint8(0));

    // 2. ESurfaceKind 0..5 exact 1:1 parity with TourTire::ESurface (including PavedRunoff == 5).
    TestEqual(TEXT("DryAsphalt parity (0)"), uint8(ESurfaceKind::DryAsphalt), uint8(TourTire::ESurface::DryAsphalt));
    TestEqual(TEXT("WetAsphalt parity (1)"), uint8(ESurfaceKind::WetAsphalt), uint8(TourTire::ESurface::WetAsphalt));
    TestEqual(TEXT("Kerb parity (2)"), uint8(ESurfaceKind::Kerb), uint8(TourTire::ESurface::Kerb));
    TestEqual(TEXT("Grass parity (3)"), uint8(ESurfaceKind::Grass), uint8(TourTire::ESurface::Grass));
    TestEqual(TEXT("Gravel parity (4)"), uint8(ESurfaceKind::Gravel), uint8(TourTire::ESurface::Gravel));
    TestEqual(TEXT("PavedRunoff parity (5)"), uint8(ESurfaceKind::PavedRunoff), uint8(TourTire::ESurface::PavedRunoff));
    TestEqual(TEXT("SurfaceCount 1:1 parity (6)"), int32(SurfaceKindCount), int32(TourTire::SurfaceCount));

    // 3. Per-vehicle tire width metadata & driven-wheel helper.
    const TourVehicleRegistry::FVehicleEntry& Su7 = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Su7Ultra);
    const TourVehicleRegistry::FVehicleEntry& Huracan = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
    const TourVehicleRegistry::FVehicleEntry& Porsche = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);

    TestTrue(TEXT("SU7 tire widths 0.265/0.305 m"),
        FMath::IsNearlyEqual(Su7.FrontTireWidthM, 0.265, 1e-6) &&
        FMath::IsNearlyEqual(Su7.RearTireWidthM, 0.305, 1e-6) &&
        FMath::IsNearlyEqual(Su7.TireWidthForCorner(0), 0.265, 1e-6) &&
        FMath::IsNearlyEqual(Su7.TireWidthForCorner(3), 0.305, 1e-6));
    TestTrue(TEXT("Huracan GT3 tire widths 0.305/0.325 m"),
        FMath::IsNearlyEqual(Huracan.FrontTireWidthM, 0.305, 1e-6) &&
        FMath::IsNearlyEqual(Huracan.RearTireWidthM, 0.325, 1e-6) &&
        FMath::IsNearlyEqual(Huracan.TireWidthForCorner(1), 0.305, 1e-6) &&
        FMath::IsNearlyEqual(Huracan.TireWidthForCorner(2), 0.325, 1e-6));
    TestTrue(TEXT("Porsche 992 GT3 R tire widths 0.318/0.358 m"),
        FMath::IsNearlyEqual(Porsche.FrontTireWidthM, 0.318, 1e-6) &&
        FMath::IsNearlyEqual(Porsche.RearTireWidthM, 0.358, 1e-6) &&
        FMath::IsNearlyEqual(Porsche.TireWidthForCorner(0), 0.318, 1e-6) &&
        FMath::IsNearlyEqual(Porsche.TireWidthForCorner(3), 0.358, 1e-6));

    TestTrue(TEXT("AWD EV drives all 4 wheels"),
        IsDrivenWheel(ETourDrivetrainLayout::AwdEv, 0) && IsDrivenWheel(ETourDrivetrainLayout::AwdEv, 3));
    TestTrue(TEXT("RWD GT3 drives rear wheels only across all 5 GT3 layouts"),
        !IsDrivenWheel(ETourDrivetrainLayout::MidV10, 0) && !IsDrivenWheel(ETourDrivetrainLayout::MidV10, 1) &&
        IsDrivenWheel(ETourDrivetrainLayout::MidV10, 2) && IsDrivenWheel(ETourDrivetrainLayout::MidV10, 3) &&
        !IsDrivenWheel(ETourDrivetrainLayout::RearFlat6, 1) && IsDrivenWheel(ETourDrivetrainLayout::RearFlat6, 2) &&
        !IsDrivenWheel(ETourDrivetrainLayout::FrontMidV8, 0) && IsDrivenWheel(ETourDrivetrainLayout::FrontMidV8, 2) &&
        !IsDrivenWheel(ETourDrivetrainLayout::FrontTurboI6, 1) && IsDrivenWheel(ETourDrivetrainLayout::FrontTurboI6, 3) &&
        !IsDrivenWheel(ETourDrivetrainLayout::MidTurboV8, 0) && IsDrivenWheel(ETourDrivetrainLayout::MidTurboV8, 3));

    // 4. ATourDriver read-only accessor & clean default initialization.
    const ATourDriver* DriverCDO = GetDefault<ATourDriver>();
    if (TestNotNull(TEXT("ATourDriver CDO exists"), DriverCDO))
    {
        const FWheelSlipVfxAudioState* States = DriverCDO->GetWheelSlipStates();
        TestNotNull(TEXT("GetWheelSlipStates() non-null"), States);
        for (int32 Corner = 0; Corner < 4; ++Corner)
        {
            TestEqual(FString::Printf(TEXT("CDO Wheel[%d] BurnoutIntensity == 0"), Corner), States[Corner].BurnoutIntensity, 0.f);
            TestEqual(FString::Printf(TEXT("CDO Wheel[%d] bSupported == 0"), Corner), States[Corner].bSupported, uint8(0));
            TestTrue(FString::Printf(TEXT("CDO GetWheelSlipState(%d) matches pointer element"), Corner),
                &DriverCDO->GetWheelSlipState(Corner) == &States[Corner]);
        }
    }

    // 5. Unloaded / unsupported wheel always zeros all intensities.
    {
        FWheelSlipVfxAudioState Air;
        Air.bSupported = 0;
        Air.bDrivenWheel = 1;
        Air.FzN = 3500.f;
        Air.WheelOmegaRad = 75.f;
        Air.SlipPowerW = 80000.f;
        Air.SlipAngleRad = 0.35f;
        Air.VSlipLatMps = 10.f;
        Air.bLocked = 1;
        Air.RoadSpeedMps = 30.f;
        ComputeSlipVelocities(Air);
        ComputeNormalizedIntensities(Air);
        TestEqual(TEXT("Unsupported wheel Burnout == 0"), Air.BurnoutIntensity, 0.f);
        TestEqual(TEXT("Unsupported wheel Drift == 0"), Air.DriftIntensity, 0.f);
        TestEqual(TEXT("Unsupported wheel Lockup == 0"), Air.LockupIntensity, 0.f);
        TestEqual(TEXT("Unsupported wheel Gravel == 0"), Air.GravelDustIntensity, 0.f);
        TestEqual(TEXT("Unsupported wheel WetSpray == 0"), Air.WetSprayIntensity, 0.f);
    }

    // 6. Standstill Burnout monotonicity & driven-wheel gating.
    {
        float PrevBurnout = -1.f;
        const float Omegas[] = { 0.f, 5.f, 12.f, 25.f, 45.f, 75.f };
        for (float Omega : Omegas)
        {
            FWheelSlipVfxAudioState S;
            S.bSupported = 1;
            S.bDrivenWheel = 1;
            S.SurfaceKind = ESurfaceKind::DryAsphalt;
            S.FzN = 3600.f;
            S.WheelRadiusM = 0.340f;
            S.RoadSpeedMps = 0.f;
            S.WheelOmegaRad = Omega;
            ComputeSlipVelocities(S);
            S.SlipPowerW = S.VSlipLonMps * 4200.f;
            ComputeNormalizedIntensities(S);
            TestTrue(FString::Printf(TEXT("Burnout monotonic at omega=%.1f (%.3f >= %.3f)"), Omega, S.BurnoutIntensity, PrevBurnout),
                S.BurnoutIntensity >= PrevBurnout && S.BurnoutIntensity >= 0.f && S.BurnoutIntensity <= 1.f);
            TestEqual(TEXT("Standstill burnout has zero lockup"), S.LockupIntensity, 0.f);
            TestEqual(TEXT("Dry asphalt burnout has zero gravel dust"), S.GravelDustIntensity, 0.f);
            PrevBurnout = S.BurnoutIntensity;
        }
        TestTrue(TEXT("Full standstill burnout reaches >= 0.95"), PrevBurnout >= 0.95f);

        // Non-driven wheel must never report burnout intensity.
        FWheelSlipVfxAudioState NonDriven;
        NonDriven.bSupported = 1;
        NonDriven.bDrivenWheel = 0;
        NonDriven.SurfaceKind = ESurfaceKind::DryAsphalt;
        NonDriven.FzN = 3000.f;
        NonDriven.WheelOmegaRad = 70.f;
        NonDriven.SlipPowerW = 60000.f;
        ComputeSlipVelocities(NonDriven);
        ComputeNormalizedIntensities(NonDriven);
        TestEqual(TEXT("Non-driven wheel Burnout == 0"), NonDriven.BurnoutIntensity, 0.f);
    }

    // 7. Drift monotonicity across slip-angle / lateral-velocity sweep.
    {
        float PrevDrift = -1.f;
        const float Alphas[] = { 0.02f, 0.08f, 0.11f, 0.14f, 0.18f, 0.28f };
        for (float Alpha : Alphas)
        {
            FWheelSlipVfxAudioState S;
            S.bSupported = 1;
            S.SurfaceKind = ESurfaceKind::DryAsphalt;
            S.FzN = 3200.f;
            S.EffectiveAlphaPeakRad = 0.125f;
            S.SlipAngleRad = Alpha;
            S.RoadSpeedMps = 30.f;
            S.VSlipLatMps = S.RoadSpeedMps * FMath::Tan(Alpha);
            ComputeSlipVelocities(S);
            ComputeNormalizedIntensities(S);
            TestTrue(FString::Printf(TEXT("Drift monotonic at alpha=%.3f (%.3f >= %.3f)"), Alpha, S.DriftIntensity, PrevDrift),
                S.DriftIntensity >= PrevDrift && S.DriftIntensity >= 0.f && S.DriftIntensity <= 1.f);
            PrevDrift = S.DriftIntensity;
        }
        TestTrue(TEXT("Deep drift reaches >= 0.95"), PrevDrift >= 0.95f);
    }

    // 8. Lockup monotonicity & zero false lockup under normal Bosch M5 ABS braking.
    {
        // Normal Bosch M5 ABS regulates kappa ~ -0.07..-0.11 -> strictly zero lockup intensity!
        FWheelSlipVfxAudioState AbsBrake;
        AbsBrake.bSupported = 1;
        AbsBrake.SurfaceKind = ESurfaceKind::DryAsphalt;
        AbsBrake.FzN = 4500.f;
        AbsBrake.RoadSpeedMps = 50.f;
        AbsBrake.WheelRadiusM = 0.340f;
        AbsBrake.SlipRatio = -0.105f;
        AbsBrake.VSlipLonMps = -5.25f;
        AbsBrake.bLocked = 0;
        ComputeNormalizedIntensities(AbsBrake);
        TestEqual(TEXT("Normal Bosch M5 ABS braking produces zero LockupIntensity"), AbsBrake.LockupIntensity, 0.f);

        // Standstill with bLocked=1 must still produce zero LockupIntensity.
        FWheelSlipVfxAudioState StaticLocked = AbsBrake;
        StaticLocked.RoadSpeedMps = 0.f;
        StaticLocked.VSlipLonMps = 0.f;
        StaticLocked.bLocked = 1;
        ComputeNormalizedIntensities(StaticLocked);
        TestEqual(TEXT("Standstill locked wheel produces zero LockupIntensity"), StaticLocked.LockupIntensity, 0.f);

        // ABS-off continuous lockup sweep is monotonically non-decreasing up to 1.0.
        float PrevLock = -1.f;
        const float NegKappas[] = { 0.10f, 0.25f, 0.40f, 0.60f, 0.85f, 1.00f };
        for (float NK : NegKappas)
        {
            FWheelSlipVfxAudioState S;
            S.bSupported = 1;
            S.SurfaceKind = ESurfaceKind::DryAsphalt;
            S.FzN = 4200.f;
            S.RoadSpeedMps = 40.f;
            S.WheelRadiusM = 0.340f;
            S.SlipRatio = -NK;
            S.VSlipLonMps = -NK * S.RoadSpeedMps;
            S.bLocked = (NK >= 0.95f) ? 1 : 0;
            ComputeNormalizedIntensities(S);
            TestTrue(FString::Printf(TEXT("Lockup monotonic at -kappa=%.2f (%.3f >= %.3f)"), NK, S.LockupIntensity, PrevLock),
                S.LockupIntensity >= PrevLock && S.LockupIntensity >= 0.f && S.LockupIntensity <= 1.f);
            PrevLock = S.LockupIntensity;
        }
        TestTrue(TEXT("Full ABS-off lockup reaches >= 0.95"), PrevLock >= 0.95f);
    }

    // 9. Gravel, Grass, PavedRunoff & WetAsphalt surface separation (Item 195 interop).
    {
        // Gravel rolling & digging-in monotonicity
        float PrevGravel = -1.f;
        const float Speeds[] = { 0.f, 3.f, 8.f, 15.f, 25.f };
        for (float Spd : Speeds)
        {
            FWheelSlipVfxAudioState G;
            G.bSupported = 1;
            G.bDrivenWheel = 1;
            G.SurfaceKind = ESurfaceKind::Gravel;
            G.FzN = 3200.f;
            G.RoadSpeedMps = Spd;
            G.WheelOmegaRad = (Spd * 1.20f + 2.f) / 0.340f;
            G.WheelRadiusM = 0.340f;
            G.SlipPowerW = 25000.f;
            ComputeSlipVelocities(G);
            ComputeNormalizedIntensities(G);
            TestTrue(FString::Printf(TEXT("Gravel dust monotonic at v=%.1f (%.3f >= %.3f)"), Spd, G.GravelDustIntensity, PrevGravel),
                G.GravelDustIntensity + 1e-6f >= PrevGravel && G.GravelDustIntensity >= 0.f && G.GravelDustIntensity <= 1.f);
            TestEqual(TEXT("Gravel emits zero asphalt BurnoutIntensity"), G.BurnoutIntensity, 0.f);
            TestEqual(TEXT("Gravel emits zero asphalt DriftIntensity"), G.DriftIntensity, 0.f);
            TestEqual(TEXT("Gravel emits zero asphalt LockupIntensity"), G.LockupIntensity, 0.f);
            PrevGravel = G.GravelDustIntensity;
        }
        TestTrue(TEXT("High-speed gravel roost reaches > 0.70"), PrevGravel > 0.70f);

        // Grass emits attenuated dust vs Gravel at identical kinematics.
        FWheelSlipVfxAudioState GravelRef;
        GravelRef.bSupported = 1;
        GravelRef.SurfaceKind = ESurfaceKind::Gravel;
        GravelRef.FzN = 3200.f;
        GravelRef.RoadSpeedMps = 20.f;
        GravelRef.WheelOmegaRad = 20.f / 0.340f;
        ComputeSlipVelocities(GravelRef);
        ComputeNormalizedIntensities(GravelRef);

        FWheelSlipVfxAudioState GrassRef = GravelRef;
        GrassRef.SurfaceKind = ESurfaceKind::Grass;
        ComputeNormalizedIntensities(GrassRef);
        TestTrue(TEXT("Grass dust strictly positive and lower than Gravel"),
            GrassRef.GravelDustIntensity > 0.1f && GrassRef.GravelDustIntensity < GravelRef.GravelDustIntensity);

        // PavedRunoff emits ZERO gravel/grass dust and matches DryAsphalt rubber physics.
        FWheelSlipVfxAudioState DryBurnout;
        DryBurnout.bSupported = 1;
        DryBurnout.bDrivenWheel = 1;
        DryBurnout.SurfaceKind = ESurfaceKind::DryAsphalt;
        DryBurnout.FzN = 3500.f;
        DryBurnout.RoadSpeedMps = 5.f;
        DryBurnout.WheelOmegaRad = 60.f;
        DryBurnout.WheelRadiusM = 0.340f;
        DryBurnout.SlipPowerW = 50000.f;
        ComputeSlipVelocities(DryBurnout);
        ComputeNormalizedIntensities(DryBurnout);

        FWheelSlipVfxAudioState RunoffBurnout = DryBurnout;
        RunoffBurnout.SurfaceKind = ESurfaceKind::PavedRunoff;
        ComputeNormalizedIntensities(RunoffBurnout);
        TestEqual(TEXT("PavedRunoff emits zero GravelDustIntensity"), RunoffBurnout.GravelDustIntensity, 0.f);
        TestEqual(TEXT("PavedRunoff emits zero WetSprayIntensity"), RunoffBurnout.WetSprayIntensity, 0.f);
        TestTrue(TEXT("PavedRunoff matches DryAsphalt BurnoutIntensity"),
            FMath::IsNearlyEqual(RunoffBurnout.BurnoutIntensity, DryBurnout.BurnoutIntensity, 1e-6f));

        // WetAsphalt spray ramps monotonically with speed and attenuates dry rubber smoke.
        FWheelSlipVfxAudioState WetSlow = DryBurnout;
        WetSlow.SurfaceKind = ESurfaceKind::WetAsphalt;
        WetSlow.RoadSpeedMps = 12.f;
        WetSlow.WheelOmegaRad = 12.f / 0.340f;
        ComputeSlipVelocities(WetSlow);
        ComputeNormalizedIntensities(WetSlow);

        FWheelSlipVfxAudioState WetFast = WetSlow;
        WetFast.RoadSpeedMps = 45.f;
        WetFast.WheelOmegaRad = 45.f / 0.340f;
        ComputeSlipVelocities(WetFast);
        ComputeNormalizedIntensities(WetFast);
        TestTrue(TEXT("WetSpray ramps monotonically with speed"),
            WetSlow.WetSprayIntensity > 0.01f && WetFast.WetSprayIntensity > WetSlow.WetSprayIntensity && WetFast.WetSprayIntensity >= 0.99f);
    }

    // 10. 960 Hz -> Game Thread substep decimation helper preserves latest pose + peak intensities.
    {
        FWheelSlipVfxAudioState Accum;
        FWheelSlipVfxAudioState Sub0;
        Sub0.ContactPointCm = FVector3f(100.f, 0.f, 0.f);
        Sub0.WheelOmegaRad = 40.f;
        Sub0.BurnoutIntensity = 0.85f;
        Sub0.LockupIntensity = 0.72f;
        Sub0.SlipPowerW = 55000.f;
        Sub0.bLocked = 1;
        Sub0.bWheelSpinning = 1;

        FWheelSlipVfxAudioState Sub1;
        Sub1.ContactPointCm = FVector3f(125.f, 2.f, 0.f);
        Sub1.WheelOmegaRad = 44.f;
        Sub1.BurnoutIntensity = 0.40f;
        Sub1.LockupIntensity = 0.0f;
        Sub1.SlipPowerW = 20000.f;
        Sub1.bLocked = 0;
        Sub1.bWheelSpinning = 0;

        MergeSubstepTelemetry(Accum, Sub0, true);
        MergeSubstepTelemetry(Accum, Sub1, false);
        TestTrue(TEXT("Decimation takes latest ContactPointCm"), Accum.ContactPointCm.Equals(Sub1.ContactPointCm, 1e-6f));
        TestEqual(TEXT("Decimation takes latest WheelOmegaRad"), Accum.WheelOmegaRad, 44.f);
        TestEqual(TEXT("Decimation preserves peak BurnoutIntensity"), Accum.BurnoutIntensity, 0.85f);
        TestEqual(TEXT("Decimation preserves peak LockupIntensity"), Accum.LockupIntensity, 0.72f);
        TestEqual(TEXT("Decimation preserves peak SlipPowerW"), Accum.SlipPowerW, 55000.f);
        TestEqual(TEXT("Decimation preserves sticky bLocked"), Accum.bLocked, uint8(1));
        TestEqual(TEXT("Decimation preserves sticky bWheelSpinning"), Accum.bWheelSpinning, uint8(1));
    }

    return !HasAnyErrors();
}

#endif
