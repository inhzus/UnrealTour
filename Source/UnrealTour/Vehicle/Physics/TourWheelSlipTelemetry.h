#pragma once

#include "CoreMinimal.h"
#include <type_traits>

// Wave 0 Frozen Unified Tire Slip, Burnout, Drift, Lockup & Surface Telemetry Contract
// (RFC Item 198, Section 1.2-1.4).
//
// Pure POD header: CoreMinimal.h + <type_traits> ONLY (zero UObject/Engine/Audio/Visuals
// includes) so Physics (960 Hz Chaos PT), Audio (48 kHz AT), Haptics, Mode, and Visuals
// share one canonical, lock-free, trivially-copyable contract without circular dependencies.
namespace TourSlip
{
    // Exact 1:1 parity with TourTire::ESurface (0..6, including PavedRunoff == 5 and PaintedLine == 6)
    // for seamless Gravel Option B, Dynamic Rain & Audio/Visuals interop.
    enum class ESurfaceKind : uint8
    {
        DryAsphalt  = 0, // Matches TourTire::ESurface::DryAsphalt
        WetAsphalt  = 1, // Matches TourTire::ESurface::WetAsphalt
        Kerb        = 2, // Matches TourTire::ESurface::Kerb
        Grass       = 3, // Matches TourTire::ESurface::Grass
        Gravel      = 4, // Matches TourTire::ESurface::Gravel
        PavedRunoff = 5, // Matches TourTire::ESurface::PavedRunoff (clean asphalt runoff / pit apron)
        PaintedLine = 6, // Matches TourTire::ESurface::PaintedLine (FIA white edge lines & starting grid)
    };

    inline constexpr int32 SurfaceKindCount = 7;

    // Canonical SI threshold constants & rationale shared by Physics Wave 1A and unit tests.
    namespace Constants
    {
        // [Tuned] Vertical contact load gate (N): prevents airborne/chattering wheels from emitting slip cues.
        inline constexpr float LoadGateOnsetN = 100.f;           // N, zero intensity at or below 100 N
        inline constexpr float LoadGateFullN  = 600.f;           // N, full load gate (~15-20% static GT3 corner load)

        // [Tuned] Positive longitudinal wheelspin / burnout thresholds (SI):
        // onset sits safely above peak-traction launch slip (kappa <= 0.12 at low speed).
        inline constexpr float BurnoutVSlipOnsetMps = 2.5f;      // m/s, positive tread-over-road slip velocity onset
        inline constexpr float BurnoutVSlipFullMps  = 14.0f;     // m/s, full velocity saturation (~50 km/h wheelspin delta)
        inline constexpr float BurnoutPowerOnsetW   = 4500.f;    // W, minimum frictional slip power for thermal boost
        inline constexpr float BurnoutPowerFullW    = 45000.f;   // W, full burnout thermal dissipation per driven wheel
        inline constexpr float BurnoutVelBaseWeight = 0.45f;     // dimensionless, pure-kinematic wheelspin floor weight
        inline constexpr float BurnoutPowerWeight   = 0.55f;     // dimensionless, slip-power energy weight (sums to 1.0)

        // [Tuned] Progressive over-peak lateral slide / drift thresholds (SI):
        inline constexpr float MinAlphaPeakRad       = 0.05f;    // rad (~2.86 deg), floor on EffectiveAlphaPeakRad denominator
        inline constexpr float DriftVSlipLatOnsetMps = 1.5f;     // m/s, minimum lateral contact velocity (excludes parking scrub)
        inline constexpr float DriftVSlipLatFullMps  = 8.5f;     // m/s, full lateral slide velocity saturation
        inline constexpr float DriftAlphaNormOnset   = 0.82f;    // dimensionless, |alpha|/alpha_peak onset for audible/visible slide
        inline constexpr float DriftAlphaNormFull    = 1.45f;    // dimensionless, |alpha|/alpha_peak full over-limit drift

        // [Tuned] Braking lockup thresholds (SI):
        // LockupNegKappaOnset (0.22) sits strictly above Bosch M5 ABS target slip (0.071..0.108),
        // guaranteeing zero false lockup smoke/skids/howl under normal ABS braking.
        inline constexpr float LockupRoadSpeedOnsetMps = 1.5f;   // m/s, zero lockup cues at standstill
        inline constexpr float LockupRoadSpeedFullMps  = 4.0f;   // m/s, full road-speed gate for lockup
        inline constexpr float LockupNegKappaOnset     = 0.22f;  // dimensionless, negative slip ratio onset (> Bosch M5 ABS)
        inline constexpr float LockupNegKappaFull      = 0.65f;  // dimensionless, negative slip ratio full saturation
        inline constexpr float LockupNegVSlipOnsetMps  = 1.8f;   // m/s, negative longitudinal slip velocity onset
        inline constexpr float LockupNegVSlipFullMps   = 10.0f;  // m/s, negative longitudinal slip velocity full saturation
        inline constexpr float LockupFlagFloor         = 0.90f;  // dimensionless, intensity floor when discrete bLocked==1 while moving

        // [Tuned] Off-track gravel / grass roost & dust plume thresholds (SI, Item 195 native):
        inline constexpr float GravelMotionOnsetMps    = 1.5f;   // m/s, minimum road or spinning-tread speed for dust plume
        inline constexpr float GravelMotionFullMps     = 16.0f;  // m/s, full dust emission speed
        inline constexpr float GravelSlipBoostOnsetMps = 1.0f;   // m/s, slip-velocity onset for wheelspin roost boost
        inline constexpr float GravelSlipBoostFullMps  = 10.0f;  // m/s, full wheelspin roost boost
        inline constexpr float GravelMotionBaseWeight  = 0.65f;  // dimensionless, baseline rolling roost weight
        inline constexpr float GravelSlipBoostWeight   = 0.35f;  // dimensionless, wheelspin dig-in roost weight (sums to 1.0)
        inline constexpr float GravelSurfaceGain       = 1.00f;  // dimensionless, full plume gain on ESurfaceKind::Gravel
        inline constexpr float GrassSurfaceGain        = 0.42f;  // dimensionless, attenuated debris/mist gain on ESurfaceKind::Grass

        // [Tuned] Surface hardness weight for rubber burnout/drift/lockup intensities:
        inline constexpr float DryHardSurfaceWeight    = 1.00f;  // dimensionless, DryAsphalt / Kerb / PavedRunoff
        inline constexpr float WetHardSurfaceWeight    = 0.35f;  // dimensionless, WetAsphalt attenuated rubber smoke/squeal

        // [Tuned] Wet asphalt standing-water spray plume thresholds (SI):
        inline constexpr float WetSpraySpeedOnsetMps   = 5.0f;   // m/s (18 km/h), standing-water spray onset
        inline constexpr float WetSpraySpeedFullMps    = 45.0f;  // m/s (162 km/h), full high-speed rooster-tail spray
    }

    // Single-wheel lock-free POD telemetry contract (136 bytes = 4xFVector3f + 20xfloat + 8xuint8,
    // 4-byte aligned, zero hidden compiler padding, trivially copyable).
    // 4 wheels = 544 bytes/car -> 4.35 KB across an 8-car grid (fits comfortably in L1 cache).
    // Note: preserves all 29 exact RFC Item 198 Section 1.2 fields verbatim (RFC prose comment
    // had counted 112 bytes before the 6 normalized intensity floats = +24 bytes -> 136 bytes).
    struct FWheelSlipVfxAudioState
    {
        // --- World-Space Contact Patch Geometry (UE cm for direct VFX consumption, unit vectors) ---
        FVector3f ContactPointCm   = FVector3f(0.f, 0.f, 0.f); // Exact patch centroid on road/kerb surface (cm)
        FVector3f ContactNormal    = FVector3f(0.f, 0.f, 1.f); // Weighted contact-patch surface normal (unit)
        FVector3f WheelLongAxis    = FVector3f(1.f, 0.f, 0.f); // Tire-heading tangent projected onto contact plane
        FVector3f WheelVelWorldMps = FVector3f(0.f, 0.f, 0.f); // Hub linear velocity in world space (m/s, for smoke wake)

        // --- Kinematics & True Slip Velocities (SI, unclamped physical velocity for 0 km/h burnouts!) ---
        float WheelOmegaRad         = 0.f;    // Physical wheel angular speed (rad/s) from rotational ODE
        float RoadSpeedMps          = 0.f;    // Signed longitudinal velocity of hub along WheelLongAxis (m/s)
        float VSlipLonMps           = 0.f;    // Signed longitudinal contact slip: WheelOmegaRad * R_eff - RoadSpeedMps (m/s)
        float VSlipLatMps           = 0.f;    // Signed lateral contact slip: hub velocity dot LatAxis (m/s)
        float VSlipTotalMps         = 0.f;    // sqrt(VSlipLonMps^2 + VSlipLatMps^2) (m/s)
        float SlipRatio             = 0.f;    // Signed dimensionless longitudinal slip kappa
        float SlipAngleRad          = 0.f;    // Signed lateral slip angle alpha (rad)
        float EffectiveAlphaPeakRad = 0.125f; // Instantaneous load-dependent MF6.2 peak alpha (rad)

        // --- Forces, Energy & Thermal State (SI) ---
        float FzN          = 0.f;    // Vertical normal load F_z (N)
        float SlipPowerW   = 0.f;    // Instantaneous frictional dissipation |Fx*VSlipLon| + |Fy*VSlipLat| (W)
        float T_flash      = 85.f;   // Fast 0.35 mm rubber surface skin temperature (deg C)
        float T_bulk       = 85.f;   // Mean 3-zone bulk tread temperature (deg C)
        float TireWidthM   = 0.305f; // Real physical tread width (m): SU7 0.265/0.305, GT3 0.305/0.325, 992 0.318/0.358
        float WheelRadiusM = 0.340f; // Effective rolling radius for this corner (m)

        // --- Normalized Intensity Scalars [0, 1] (computed once in physics, shared by VFX/Audio/Haptics) ---
        float BurnoutIntensity    = 0.f; // Longitudinal positive wheelspin intensity (driven wheels, asphalt/kerb)
        float DriftIntensity      = 0.f; // Progressive over-peak lateral slide intensity (|alpha|/alpha_peak & VSlipLat)
        float LockupIntensity     = 0.f; // Braking lockup intensity (negative slip & bLocked, road-moving)
        float GravelDustIntensity = 0.f; // Off-track gravel/grass roost & dust intensity (Item 195 native)
        float WetSprayIntensity   = 0.f; // Standing-water spray intensity (WetAsphalt / WetMode)
        float KerbFraction        = 0.f; // [0..1] footprint overlap with 3D FIA kerb (for +1.5 cm skid clearance)

        // --- Discrete Flags & Surface Tag ---
        ESurfaceKind SurfaceKind = ESurfaceKind::DryAsphalt;
        uint8 bSupported         = 0; // 1 iff wheel is loaded on ground
        uint8 bLocked            = 0; // 1 iff braking wheel lockup active
        uint8 bWheelSpinning     = 0; // 1 iff positive throttle wheelspin active
        uint8 bDrivenWheel       = 0; // 1 iff wheel receives drivetrain torque
        uint8 Padding[3]         = {};
    };
    static_assert(std::is_trivially_copyable_v<FWheelSlipVfxAudioState>, "FWheelSlipVfxAudioState must remain lock-free POD");
    static_assert(sizeof(FWheelSlipVfxAudioState) == 136, "FWheelSlipVfxAudioState layout size must stay frozen at 136 bytes");
    static_assert(alignof(FWheelSlipVfxAudioState) == 4, "FWheelSlipVfxAudioState must stay 4-byte aligned");

    // 4-wheel per-car snapshot transferred over Chaos SPSC feedback queue (960 Hz -> Game Thread).
    struct FCarSlipTelemetrySnapshot
    {
        FWheelSlipVfxAudioState Wheel[4];
        float ChassisSpeedMps  = 0.f;
        float SideslipAngleRad = 0.f;
        float YawRateRadS      = 0.f;
        uint8 bValid           = 0;
        uint8 Padding[3]       = {};
    };
    static_assert(std::is_trivially_copyable_v<FCarSlipTelemetrySnapshot>, "FCarSlipTelemetrySnapshot must remain lock-free POD");
    static_assert(sizeof(FCarSlipTelemetrySnapshot) == 4 * sizeof(FWheelSlipVfxAudioState) + 16, "FCarSlipTelemetrySnapshot layout must stay packed");

    // Deterministic C1 Hermite smoothstep clamped to [0, 1] (constexpr & NaN-safe).
    constexpr float SmoothStep(float Edge0, float Edge1, float X)
    {
        if (Edge1 <= Edge0)
        {
            return (X >= Edge1) ? 1.f : 0.f;
        }
        const float RawT = (X - Edge0) / (Edge1 - Edge0);
        const float T = (RawT <= 0.f) ? 0.f : ((RawT >= 1.f) ? 1.f : RawT);
        return T * T * (3.f - 2.f * T);
    }

    // Rubber-on-paved hard-surface multiplier (DryAsphalt, Kerb, PavedRunoff, PaintedLine = 1.0; WetAsphalt = 0.35; Grass/Gravel = 0.0).
    constexpr float HardSurfaceWeight(ESurfaceKind Surface)
    {
        switch (Surface)
        {
        case ESurfaceKind::DryAsphalt:
        case ESurfaceKind::Kerb:
        case ESurfaceKind::PavedRunoff:
        case ESurfaceKind::PaintedLine:
            return Constants::DryHardSurfaceWeight;
        case ESurfaceKind::WetAsphalt:
            return Constants::WetHardSurfaceWeight;
        case ESurfaceKind::Grass:
        case ESurfaceKind::Gravel:
        default:
            return 0.f;
        }
    }

    // Loose-surface dust/roost multiplier (Gravel = 1.0; Grass = 0.42; paved/runoff/kerb/paint = 0.0).
    constexpr float LooseSurfaceDustGain(ESurfaceKind Surface)
    {
        switch (Surface)
        {
        case ESurfaceKind::Gravel:
            return Constants::GravelSurfaceGain;
        case ESurfaceKind::Grass:
            return Constants::GrassSurfaceGain;
        case ESurfaceKind::DryAsphalt:
        case ESurfaceKind::WetAsphalt:
        case ESurfaceKind::Kerb:
        case ESurfaceKind::PavedRunoff:
        case ESurfaceKind::PaintedLine:
        default:
            return 0.f;
        }
    }

    // Computes physical longitudinal and total contact-patch slip velocities (exact even at 0 km/h standstill).
    FORCEINLINE void ComputeSlipVelocities(FWheelSlipVfxAudioState& State)
    {
        State.VSlipLonMps = State.WheelOmegaRad * State.WheelRadiusM - State.RoadSpeedMps;
        State.VSlipTotalMps = FMath::Sqrt(State.VSlipLonMps * State.VSlipLonMps + State.VSlipLatMps * State.VSlipLatMps);
    }

    // Canonical single-source-of-truth intensity solver (RFC Section 1.3).
    // Populates BurnoutIntensity, DriftIntensity, LockupIntensity, GravelDustIntensity, and WetSprayIntensity
    // strictly inside [0, 1] from kinematic, force, surface, and flag fields already set on State.
    FORCEINLINE void ComputeNormalizedIntensities(FWheelSlipVfxAudioState& State)
    {
        if (State.bSupported == 0 || State.FzN <= Constants::LoadGateOnsetN)
        {
            State.BurnoutIntensity    = 0.f;
            State.DriftIntensity      = 0.f;
            State.LockupIntensity     = 0.f;
            State.GravelDustIntensity = 0.f;
            State.WetSprayIntensity   = 0.f;
            return;
        }

        const float LoadGate   = SmoothStep(Constants::LoadGateOnsetN, Constants::LoadGateFullN, State.FzN);
        const float HardWeight = HardSurfaceWeight(State.SurfaceKind);
        const float VSlipTotal = (State.VSlipTotalMps > 0.f)
            ? State.VSlipTotalMps
            : FMath::Sqrt(State.VSlipLonMps * State.VSlipLonMps + State.VSlipLatMps * State.VSlipLatMps);

        // 1. BurnoutIntensity: driven wheel, hard surface, positive longitudinal wheelspin.
        if (State.bDrivenWheel != 0 && HardWeight > 0.f && State.VSlipLonMps > 0.f)
        {
            const float VelGate   = SmoothStep(Constants::BurnoutVSlipOnsetMps, Constants::BurnoutVSlipFullMps, State.VSlipLonMps);
            const float PowerGate = SmoothStep(Constants::BurnoutPowerOnsetW, Constants::BurnoutPowerFullW, FMath::Max(0.f, State.SlipPowerW));
            const float Raw       = LoadGate * HardWeight * VelGate
                * (Constants::BurnoutVelBaseWeight + Constants::BurnoutPowerWeight * PowerGate);
            State.BurnoutIntensity = FMath::Clamp(Raw, 0.f, 1.f);
        }
        else
        {
            State.BurnoutIntensity = 0.f;
        }

        // 2. DriftIntensity: any wheel, hard surface, progressive over-peak lateral slide.
        if (HardWeight > 0.f)
        {
            const float AlphaPeak  = FMath::Max(Constants::MinAlphaPeakRad, State.EffectiveAlphaPeakRad);
            const float AlphaNorm  = FMath::Abs(State.SlipAngleRad) / AlphaPeak;
            const float LatVelGate = SmoothStep(Constants::DriftVSlipLatOnsetMps, Constants::DriftVSlipLatFullMps, FMath::Abs(State.VSlipLatMps));
            const float AngleGate  = SmoothStep(Constants::DriftAlphaNormOnset, Constants::DriftAlphaNormFull, AlphaNorm);
            State.DriftIntensity   = FMath::Clamp(LoadGate * HardWeight * LatVelGate * AngleGate, 0.f, 1.f);
        }
        else
        {
            State.DriftIntensity = 0.f;
        }

        // 3. LockupIntensity: braking lockup while road-moving (strictly 0 under Bosch M5 ABS target slip).
        const float AbsRoadSpeed = FMath::Abs(State.RoadSpeedMps);
        if (HardWeight > 0.f && AbsRoadSpeed > Constants::LockupRoadSpeedOnsetMps)
        {
            const float RoadGate = SmoothStep(Constants::LockupRoadSpeedOnsetMps, Constants::LockupRoadSpeedFullMps, AbsRoadSpeed);
            const float NegVSlip = (State.RoadSpeedMps >= 0.f)
                ? FMath::Max(0.f, -State.VSlipLonMps)
                : FMath::Max(0.f, State.VSlipLonMps);
            const float NegKappa = FMath::Max(0.f, -State.SlipRatio);
            const float ContinuousLock = SmoothStep(Constants::LockupNegKappaOnset, Constants::LockupNegKappaFull, NegKappa)
                * SmoothStep(Constants::LockupNegVSlipOnsetMps, Constants::LockupNegVSlipFullMps, NegVSlip);
            const float DiscreteLock = (State.bLocked != 0) ? Constants::LockupFlagFloor : 0.f;
            State.LockupIntensity = FMath::Clamp(LoadGate * HardWeight * RoadGate * FMath::Max(DiscreteLock, ContinuousLock), 0.f, 1.f);
        }
        else
        {
            State.LockupIntensity = 0.f;
        }

        // 4. GravelDustIntensity: loose off-track gravel/grass roost (includes wheelspin dig-in at low speed).
        const float TreadSpeed = FMath::Abs(State.WheelOmegaRad * State.WheelRadiusM);
        const float EffMotion  = FMath::Max(AbsRoadSpeed, FMath::Max(TreadSpeed, VSlipTotal));
        const float DustGain   = LooseSurfaceDustGain(State.SurfaceKind);
        if (DustGain > 0.f)
        {
            const float MotionGate = SmoothStep(Constants::GravelMotionOnsetMps, Constants::GravelMotionFullMps, EffMotion);
            const float SlipBoost  = SmoothStep(Constants::GravelSlipBoostOnsetMps, Constants::GravelSlipBoostFullMps, VSlipTotal);
            const float Raw        = LoadGate * DustGain * MotionGate
                * (Constants::GravelMotionBaseWeight + Constants::GravelSlipBoostWeight * SlipBoost);
            State.GravelDustIntensity = FMath::Clamp(Raw, 0.f, 1.f);
        }
        else
        {
            State.GravelDustIntensity = 0.f;
        }

        // 5. WetSprayIntensity: standing-water spray strictly on WetAsphalt.
        if (State.SurfaceKind == ESurfaceKind::WetAsphalt)
        {
            const float SprayGate = SmoothStep(Constants::WetSpraySpeedOnsetMps, Constants::WetSpraySpeedFullMps, EffMotion);
            State.WetSprayIntensity = FMath::Clamp(LoadGate * SprayGate, 0.f, 1.f);
        }
        else
        {
            State.WetSprayIntensity = 0.f;
        }
    }

    // 960 Hz -> Game Thread substep decimation (RFC Section 1.4):
    // takes latest spatial/kinematic/thermal pose while preserving substep-peak intensities & event flags.
    FORCEINLINE void MergeSubstepTelemetry(FWheelSlipVfxAudioState& Accum, const FWheelSlipVfxAudioState& Substep, bool bFirstSubstep)
    {
        if (bFirstSubstep)
        {
            Accum = Substep;
            return;
        }

        const float PeakBurnout    = FMath::Max(Accum.BurnoutIntensity, Substep.BurnoutIntensity);
        const float PeakDrift      = FMath::Max(Accum.DriftIntensity, Substep.DriftIntensity);
        const float PeakLockup     = FMath::Max(Accum.LockupIntensity, Substep.LockupIntensity);
        const float PeakGravel     = FMath::Max(Accum.GravelDustIntensity, Substep.GravelDustIntensity);
        const float PeakWetSpray   = FMath::Max(Accum.WetSprayIntensity, Substep.WetSprayIntensity);
        const float PeakSlipPower  = FMath::Max(Accum.SlipPowerW, Substep.SlipPowerW);
        const uint8 AnyLocked      = (Accum.bLocked != 0 || Substep.bLocked != 0) ? 1u : 0u;
        const uint8 AnySpinning    = (Accum.bWheelSpinning != 0 || Substep.bWheelSpinning != 0) ? 1u : 0u;

        Accum                     = Substep;
        Accum.BurnoutIntensity    = PeakBurnout;
        Accum.DriftIntensity      = PeakDrift;
        Accum.LockupIntensity     = PeakLockup;
        Accum.GravelDustIntensity = PeakGravel;
        Accum.WetSprayIntensity   = PeakWetSpray;
        Accum.SlipPowerW          = PeakSlipPower;
        Accum.bLocked             = AnyLocked;
        Accum.bWheelSpinning      = AnySpinning;
    }
}
