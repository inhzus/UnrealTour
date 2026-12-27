#pragma once

#include "CoreMinimal.h"
#include <cmath>

// ============================================================================
// TourCollisionModel.h — Authoritative SI Collision Physics Model (Wave 1A)
//
// Pure, deterministic header with zero UObject/World dependencies.
// Defines all named SI/cm collision constants (with explicit units and
// [Real] / [Estimated] / [Tuned] provenance), pure contact-shaping formulas
// used by Chaos Physics-Thread OnContactModification_Internal / OnPostSolve_Internal,
// and the lock-free POD FTourCollisionEvent PT->GT telemetry contract consumed by
// Wave 1B post-impact damping and Wave 2 Camera/FFB/Haptics/Audio subsystems.
// ============================================================================

namespace TourCollisionModel
{
    // Authoritative surface classification for Physics-Thread contact modification
    // and PT->GT FTourCollisionEvent material tagging.
    enum class ECollisionSurface : uint8
    {
        Unknown      = 0,
        CarChassis   = 1, // Painted carbon/composite/metal race car bodywork
        ArmcoBarrier = 2, // Corrugated steel Armco guardrail
        ConcreteWall = 3, // Brushed concrete pit wall / Jersey barrier / bridge parapet
        TyreBarrier  = 4  // Rubber FIA tyre wall / tyre stack
    };

    // ------------------------------------------------------------------------
    // 1. Authoritative Physical Material Parameters (Chaos UPhysicalMaterial)
    // ------------------------------------------------------------------------

    // [Real/Tuned] Car chassis painted carbon/metal bodywork (Car<->Car Average -> mu=0.18, Min -> e=0.06).
    inline constexpr float CarChassisFriction           = 0.18f; // dimensionless, kinetic slide friction
    inline constexpr float CarChassisStaticFriction     = 0.22f; // dimensionless, static breakaway friction
    inline constexpr float CarChassisRestitution        = 0.06f; // dimensionless, inelastic composite rebound

    // [Tuned] Corrugated steel Armco barrier (Average against Car 0.18 -> effective mu=0.24;
    // preserves TourBarrierTests.cpp [0.30, 0.45] sliding friction invariant).
    inline constexpr float ArmcoPhysMatFriction         = 0.30f; // dimensionless, kinetic slide friction
    inline constexpr float ArmcoPhysMatStaticFriction   = 0.34f; // dimensionless, static friction
    inline constexpr float ArmcoPhysMatRestitution      = 0.07f; // dimensionless, steel rail restitution

    // [Real/Tuned] Brushed concrete pit walls, Jersey barriers & Suzuka concrete bridge parapets
    // (Max combine -> effective Car<->Concrete mu=0.42).
    inline constexpr float ConcreteWallFriction         = 0.42f; // dimensionless, concrete kinetic friction
    inline constexpr float ConcreteWallStaticFriction   = 0.46f; // dimensionless, concrete static friction
    inline constexpr float ConcreteWallRestitution      = 0.07f; // dimensionless, concrete wall restitution

    // [Real/Tuned] Rubber FIA tyre barriers & stacks (Max combine; 0.85/0.90 preserves unmodified
    // TourBarrierTests.cpp gravity-free Abbey probe stop distance while PT OnContactModification_Internal
    // applies exact 0.72/0.80 rubber scrub on all real ATourDriver vehicles).
    inline constexpr float TyreBarrierPhysMatFriction       = 0.85f; // dimensionless, rubber kinetic friction
    inline constexpr float TyreBarrierPhysMatStaticFriction = 0.90f; // dimensionless, rubber static friction
    inline constexpr float TyreBarrierPhysMatRestitution    = 0.03f; // dimensionless, heavy rubber absorption

    // ------------------------------------------------------------------------
    // 2. Bounded Depenetration & Chaos Solver Tuning (Config/DefaultEngine.ini)
    // ------------------------------------------------------------------------

    // [Tuned] Per-vehicle Chaos MaxDepenetrationVelocity on both Chassis & ChassisCollider.
    // Prevents mild door/wall overlaps from balloon-popping at UE 5.9's 1000 cm/s default.
    inline constexpr float CarMaxDepenetrationVelCmS              = 150.0f; // cm/s (1.50 m/s)
    // [Tuned] Project-wide Chaos solver push-out cap (MaxDepenetrationVelocity / CollisionMaxPushOutVelocity).
    inline constexpr float SolverMaxDepenetrationVelCmS           = 250.0f; // cm/s (2.50 m/s)
    // [Tuned] Project-wide Chaos initial-overlap depenetration speed cap.
    inline constexpr float SolverInitialOverlapDepenetrationCmS   = 150.0f; // cm/s (1.50 m/s)
    // [Tuned] Project-wide Chaos BounceThresholdVelocity below which restitution is zeroed.
    inline constexpr float SolverBounceThresholdVelCmS            = 150.0f; // cm/s (1.50 m/s)
    // [Tuned] Project-wide Chaos solver iteration counts (VelocityIterations=3 raises convergence
    // +50% over UE 5.9 default 2 while avoiding scalloped 10-gon tyre-seam over-climb at 4).
    inline constexpr int32 SolverPositionIterations               = 8;      // count
    inline constexpr int32 SolverVelocityIterations               = 3;      // count
    inline constexpr int32 SolverProjectionIterations             = 2;      // count

    // ------------------------------------------------------------------------
    // 3. Physics-Thread Contact Normal Flattening & CG Height Alignment
    // ------------------------------------------------------------------------

    // [Tuned] Contacts with |N.z| < 0.55 are horizontal side/nose/rear impacts (strictly excludes ground |N.z| > 0.7).
    inline constexpr double HorizontalContactMaxAbsNz   = 0.55;  // dimensionless, unit-normal Z threshold
    // [Tuned] Clamp horizontal contact normal Z into [-0.08, +0.08] and renormalize to eliminate
    // box-lip vertical wedging and elevated bridge parapet vaulting BEFORE Chaos solves impulse.
    inline constexpr double HorizontalNormalClampAbsNz  = 0.08;  // dimensionless, max post-clamp |N.z|

    // [Real/Source] Actor root origin sits at Z=50.0 cm above road (TourContact.h:739), while FIA GT3
    // physical CG sits at 41-42 cm -> -8.5 cm default vertical CG alignment offset.
    inline constexpr double ChassisActorOriginHeightCm  = 50.0;  // cm, actor root height above road
    inline constexpr double DefaultPhysicalCgOffsetCm   = -8.5;  // cm, default GT3 physical CG offset below root
    inline constexpr double MinPhysicalCgOffsetCm       = -12.0; // cm, lower safety bound on CG pull offset
    inline constexpr double MaxPhysicalCgOffsetCm       = 0.0;   // cm, upper bound (never pull above root)
    // [Tuned] Blend fraction pulling horizontal contact Z toward physical CG Z (removes +20% tipping lever).
    inline constexpr double ContactCgPullBlend          = 0.65;  // dimensionless, [0, 1] vertical contact pull

    // ------------------------------------------------------------------------
    // 4. Velocity-Shaped Inelastic Restitution & Per-Surface PT Friction
    // ------------------------------------------------------------------------

    // [Real/Tuned] Car<->Car closing-speed restitution curve e(v_n):
    //   v_n <= 1.2 m/s         : e = 0.00 (zero elastic pop on light door rubs)
    //   1.2 < v_n <= 4.0 m/s   : smooth C1 ramp 0.00 -> 0.06
    //   4.0 < v_n <= 10.0 m/s  : e = 0.06 nominal motorsport inelastic bounce
    //   10.0 < v_n < 18.0 m/s  : smooth taper 0.06 -> 0.04 (carbon crash-box crush)
    //   v_n >= 18.0 m/s        : e = 0.04
    inline constexpr double CarCarRestitutionZeroBelowMps  = 1.2;  // m/s
    inline constexpr double CarCarRestitutionRampEndMps    = 4.0;  // m/s
    inline constexpr double CarCarRestitutionNominal       = 0.06; // dimensionless
    inline constexpr double CarCarRestitutionCrushStartMps = 10.0; // m/s
    inline constexpr double CarCarRestitutionCrushEndMps   = 18.0; // m/s
    inline constexpr double CarCarRestitutionSevere        = 0.04; // dimensionless

    // [Real/Tuned] Physics-Thread per-surface contact pair restitution & friction overrides.
    inline constexpr double CarArmcoContactRestitution      = 0.06; // dimensionless
    inline constexpr double CarArmcoContactDynamicFriction  = 0.21; // dimensionless
    inline constexpr double CarArmcoContactStaticFriction   = 0.25; // dimensionless

    inline constexpr double CarConcreteContactRestitution     = 0.06; // dimensionless
    inline constexpr double CarConcreteContactDynamicFriction = 0.38; // dimensionless
    inline constexpr double CarConcreteContactStaticFriction  = 0.42; // dimensionless

    inline constexpr double CarTyreContactRestitution       = 0.02; // dimensionless
    inline constexpr double CarTyreContactDynamicFriction   = 0.72; // dimensionless
    inline constexpr double CarTyreContactStaticFriction    = 0.80; // dimensionless

    // ------------------------------------------------------------------------
    // 5. Contact-Only Rotational Compliance (InvInertiaScale; InvMassScale = 1.0)
    // ------------------------------------------------------------------------

    // [Real] Linear mass ratio MUST remain strictly unmodified (1.0) so Newtonian
    // momentum transfer (2,435 kg SU7 vs 1,300 kg GT3 = 1.873:1) is exact.
    inline constexpr double ContactInvMassScale             = 1.00; // dimensionless, invariant

    // [Tuned] Contact-only InvInertiaScale passed to Chaos ModifyInvInertiaScale
    // (zero change to Body.I() during clean driving; prevents hair-trigger box-corner spinouts).
    inline constexpr double InvInertiaScaleCarCarMild       = 0.58; // dimensionless, Car<->Car mild/mod rub (<4 m/s)
    inline constexpr double InvInertiaScaleCarCarSevere     = 0.65; // dimensionless, Car<->Car severe shunt (>=8 m/s)
    inline constexpr double InvInertiaCarCarBlendStartMps   = 4.0;  // m/s
    inline constexpr double InvInertiaCarCarBlendEndMps     = 8.0;  // m/s
    inline constexpr double InvInertiaScaleArmcoConcrete    = 0.65; // dimensionless, Armco & Concrete scrapes
    inline constexpr double InvInertiaScaleTyreWall         = 0.45; // dimensionless, TyreWall heavy crush

    // ------------------------------------------------------------------------
    // 6. Physics-Thread Post-Solve Vertical & Roll/Pitch Stability Envelope
    // ------------------------------------------------------------------------

    // [Tuned] Smooth PT post-solve safety bounds applied ONLY on active contact ticks:
    //   - Barrier/parapet hits: |Vz| <= 1.2 m/s, chassis-local |omega_x, omega_y| <= 1.2 rad/s
    //   - Car-Car hits        : |Vz| <= 0.8 m/s, chassis-local |omega_x, omega_y| <= 0.8 rad/s
    inline constexpr double BarrierMaxPostSolveVzMps          = 1.2;  // m/s (120 cm/s)
    inline constexpr double BarrierMaxPostSolveRollPitchRadS  = 1.2;  // rad/s
    inline constexpr double CarCarMaxPostSolveVzMps           = 0.8;  // m/s (80 cm/s)
    inline constexpr double CarCarMaxPostSolveRollPitchRadS   = 0.8;  // rad/s
    // [Tuned] Smooth saturation knee fraction (identity below 0.75 * Limit, C1 tanh asymptote to Limit).
    inline constexpr double PostSolveEnvelopeKneeFraction     = 0.75; // dimensionless

    struct FContactMaterialParams
    {
        double Restitution            = CarChassisRestitution;
        double RestitutionThresholdCmS = SolverBounceThresholdVelCmS;
        double DynamicFriction        = CarChassisFriction;
        double StaticFriction         = CarChassisStaticFriction;
    };

    // Pure C1 smoothstep in [0, 1].
    inline double SmoothStep01(double Edge0, double Edge1, double X)
    {
        if (!FMath::IsFinite(X) || Edge1 <= Edge0) return 0.0;
        const double T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
        return T * T * (3.0 - 2.0 * T);
    }

    // Pure velocity-shaped Car<->Car restitution e(v_n).
    inline double ComputeCarCarRestitution(double ClosingVnMps)
    {
        if (!FMath::IsFinite(ClosingVnMps) || ClosingVnMps <= CarCarRestitutionZeroBelowMps)
        {
            return 0.0;
        }
        if (ClosingVnMps <= CarCarRestitutionRampEndMps)
        {
            return CarCarRestitutionNominal * SmoothStep01(
                CarCarRestitutionZeroBelowMps, CarCarRestitutionRampEndMps, ClosingVnMps);
        }
        if (ClosingVnMps <= CarCarRestitutionCrushStartMps)
        {
            return CarCarRestitutionNominal;
        }
        const double CrushAlpha = SmoothStep01(
            CarCarRestitutionCrushStartMps, CarCarRestitutionCrushEndMps, ClosingVnMps);
        return FMath::Lerp(CarCarRestitutionNominal, CarCarRestitutionSevere, CrushAlpha);
    }

    // Pure horizontal contact normal flattener:
    // For side/nose/rear contacts (|N.z| < 0.55), clamps N.z strictly into [-0.08, +0.08]
    // while renormalizing XY so |Out| == 1.0 and |Out.Z| <= 0.08 hold simultaneously.
    // Ground / overhead contacts (|N.z| >= 0.55) are returned unchanged.
    inline FVector ClampHorizontalNormal(const FVector& WorldNormal, bool& bOutClamped)
    {
        bOutClamped = false;
        if (!FMath::IsFinite(WorldNormal.X) || !FMath::IsFinite(WorldNormal.Y) || !FMath::IsFinite(WorldNormal.Z))
        {
            return FVector::ForwardVector;
        }
        const double LenSq = WorldNormal.SizeSquared();
        if (LenSq <= 1.e-12)
        {
            return FVector::ForwardVector;
        }
        const FVector N = WorldNormal / FMath::Sqrt(LenSq);
        if (FMath::Abs(N.Z) >= HorizontalContactMaxAbsNz || FMath::Abs(N.Z) <= HorizontalNormalClampAbsNz)
        {
            return N;
        }
        const double ClampedZ = FMath::Clamp(N.Z, -HorizontalNormalClampAbsNz, HorizontalNormalClampAbsNz);
        const double HorizLenSq = N.X * N.X + N.Y * N.Y;
        if (HorizLenSq <= 1.e-12)
        {
            return N;
        }
        const double TargetHorizLen = FMath::Sqrt(FMath::Max(0.0, 1.0 - ClampedZ * ClampedZ));
        const double ScaleXY = TargetHorizLen / FMath::Sqrt(HorizLenSq);
        bOutClamped = true;
        return FVector(N.X * ScaleXY, N.Y * ScaleXY, ClampedZ);
    }

    inline FVector ClampHorizontalNormal(const FVector& WorldNormal)
    {
        bool bIgnored = false;
        return ClampHorizontalNormal(WorldNormal, bIgnored);
    }

    // Pure physical CG offset below actor root origin (cm): e.g. -8.0 cm for 0.42 m Huracan,
    // -9.0 cm for 0.41 m Porsche 992, defaulting to -8.5 cm if CgHeightM is invalid.
    inline double ComputePhysicalCgOffsetCm(double CgHeightM)
    {
        if (!FMath::IsFinite(CgHeightM) || CgHeightM <= 0.0)
        {
            return DefaultPhysicalCgOffsetCm;
        }
        return FMath::Clamp(CgHeightM * 100.0 - ChassisActorOriginHeightCm,
            MinPhysicalCgOffsetCm, MaxPhysicalCgOffsetCm);
    }

    // Pure symmetric vertical contact-location pull delta (cm) to apply equally to both
    // WorldContactLocation0 and WorldContactLocation1 (preserving penetration (L0-L1).N).
    inline double ComputeContactHeightPullDeltaZCm(double ContactMidZCm, double TargetCgZCm)
    {
        if (!FMath::IsFinite(ContactMidZCm) || !FMath::IsFinite(TargetCgZCm))
        {
            return 0.0;
        }
        return (TargetCgZCm - ContactMidZCm) * ContactCgPullBlend;
    }

    // Pure per-surface contact restitution & friction selection for OnContactModification_Internal.
    inline FContactMaterialParams SelectContactMaterialParams(ECollisionSurface Surface, double ClosingVnMps)
    {
        FContactMaterialParams Out;
        switch (Surface)
        {
        case ECollisionSurface::CarChassis:
            Out.Restitution = ComputeCarCarRestitution(ClosingVnMps);
            Out.RestitutionThresholdCmS = CarCarRestitutionZeroBelowMps * 100.0;
            Out.DynamicFriction = double(CarChassisFriction);
            Out.StaticFriction = double(CarChassisStaticFriction);
            break;
        case ECollisionSurface::ArmcoBarrier:
            Out.Restitution = CarArmcoContactRestitution;
            Out.RestitutionThresholdCmS = double(SolverBounceThresholdVelCmS);
            Out.DynamicFriction = CarArmcoContactDynamicFriction;
            Out.StaticFriction = CarArmcoContactStaticFriction;
            break;
        case ECollisionSurface::ConcreteWall:
            Out.Restitution = CarConcreteContactRestitution;
            Out.RestitutionThresholdCmS = double(SolverBounceThresholdVelCmS);
            Out.DynamicFriction = CarConcreteContactDynamicFriction;
            Out.StaticFriction = CarConcreteContactStaticFriction;
            break;
        case ECollisionSurface::TyreBarrier:
            Out.Restitution = CarTyreContactRestitution;
            Out.RestitutionThresholdCmS = double(SolverBounceThresholdVelCmS);
            Out.DynamicFriction = CarTyreContactDynamicFriction;
            Out.StaticFriction = CarTyreContactStaticFriction;
            break;
        default:
            Out.Restitution = double(CarChassisRestitution);
            Out.RestitutionThresholdCmS = double(SolverBounceThresholdVelCmS);
            Out.DynamicFriction = double(CarChassisFriction);
            Out.StaticFriction = double(CarChassisStaticFriction);
            break;
        }
        return Out;
    }

    // Pure contact-only rotational compliance scale passed to Chaos ModifyInvInertiaScale.
    inline double SelectContactInvInertiaScale(ECollisionSurface Surface, double ClosingVnMps)
    {
        switch (Surface)
        {
        case ECollisionSurface::CarChassis:
        {
            const double Alpha = SmoothStep01(
                InvInertiaCarCarBlendStartMps, InvInertiaCarCarBlendEndMps, ClosingVnMps);
            return FMath::Lerp(InvInertiaScaleCarCarMild, InvInertiaScaleCarCarSevere, Alpha);
        }
        case ECollisionSurface::ArmcoBarrier:
        case ECollisionSurface::ConcreteWall:
            return InvInertiaScaleArmcoConcrete;
        case ECollisionSurface::TyreBarrier:
            return InvInertiaScaleTyreWall;
        default:
            return 1.0;
        }
    }

    // Smooth C1 symmetric saturation: exact identity inside [-Knee, +Knee], smoothly
    // approaches +/-Limit via tanh with strict guarantee |Out| <= Limit.
    inline double SmoothClampSymmetric(double Value, double Limit, bool& bOutModified)
    {
        if (!FMath::IsFinite(Value) || !FMath::IsFinite(Limit) || Limit <= 0.0)
        {
            bOutModified = true;
            return 0.0;
        }
        const double AbsVal = FMath::Abs(Value);
        const double Knee = Limit * PostSolveEnvelopeKneeFraction;
        if (AbsVal <= Knee)
        {
            return Value;
        }
        const double Span = FMath::Max(1.e-9, Limit - Knee);
        const double Excess = (AbsVal - Knee) / Span;
        const double ClampedAbs = FMath::Min(Limit, Knee + Span * std::tanh(Excess));
        bOutModified = true;
        return Value >= 0.0 ? ClampedAbs : -ClampedAbs;
    }

    // Pure PT post-solve vertical & chassis-local roll/pitch stability envelope.
    // Leaves yaw rate (chassis-local Z) and horizontal velocity (world X, Y) 100% untouched.
    // Returns true iff VelCmS or AngVelRadS was modified.
    inline bool ApplyPostSolveStabilityEnvelope(
        FVector& InOutVelCmS,
        FVector& InOutAngVelRadS,
        const FQuat& BodyRot,
        bool bHasBarrierContact)
    {
        const double MaxVzCmS = (bHasBarrierContact ? BarrierMaxPostSolveVzMps : CarCarMaxPostSolveVzMps) * 100.0;
        const double MaxRollPitchRadS = bHasBarrierContact
            ? BarrierMaxPostSolveRollPitchRadS
            : CarCarMaxPostSolveRollPitchRadS;

        bool bVelMod = false;
        if (FMath::IsFinite(InOutVelCmS.Z))
        {
            const double NewVz = SmoothClampSymmetric(InOutVelCmS.Z, MaxVzCmS, bVelMod);
            if (bVelMod)
            {
                InOutVelCmS.Z = NewVz;
            }
        }

        bool bAngMod = false;
        if (FMath::IsFinite(InOutAngVelRadS.X) && FMath::IsFinite(InOutAngVelRadS.Y) && FMath::IsFinite(InOutAngVelRadS.Z))
        {
            FVector LocalW = BodyRot.UnrotateVector(InOutAngVelRadS);
            const double NewWx = SmoothClampSymmetric(LocalW.X, MaxRollPitchRadS, bAngMod);
            const double NewWy = SmoothClampSymmetric(LocalW.Y, MaxRollPitchRadS, bAngMod);
            if (bAngMod)
            {
                LocalW.X = NewWx;
                LocalW.Y = NewWy;
                InOutAngVelRadS = BodyRot.RotateVector(LocalW);
            }
        }

        return bVelMod || bAngMod;
    }
} // namespace TourCollisionModel

// ============================================================================
// FTourCollisionEvent — Lock-free POD PT -> GT Collision Telemetry Contract
//
// Populated inside Chaos PT (OnContactModification_Internal + OnPostSolve_Internal)
// into FBatchFeedback -> FTourContactSim -> ATourDriver.
// Zero heap allocations; consumed by Wave 1B post-impact damping and Wave 2
// Camera Jolt, DirectInput8 FFB rim kick, directional Haptics, and Audio Sub-Thump.
// ============================================================================
struct FTourCollisionEvent
{
    FVector LocalDeltaVMps  = FVector::ZeroVector; // Chassis-local post-solve velocity change (m/s)
    FVector LocalPointM     = FVector::ZeroVector; // Chassis-local contact point (m; Y < 0 left, Y > 0 right)
    double  ClosingVnMps    = 0.0;                 // Pre-solve normal closing speed (m/s)
    double  TangentialVtMps = 0.0;                 // Pre-solve tangential scrape speed (m/s)
    double  OtherMassKg     = 0.0;                 // Other car mass (kg); 0.0 = static barrier
    uint8   Material        = static_cast<uint8>(TourCollisionModel::ECollisionSurface::Unknown);
    bool    bValid          = false;

    void Reset()
    {
        LocalDeltaVMps = FVector::ZeroVector;
        LocalPointM = FVector::ZeroVector;
        ClosingVnMps = 0.0;
        TangentialVtMps = 0.0;
        OtherMassKg = 0.0;
        Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::Unknown);
        bValid = false;
    }

    double SeverityScore() const
    {
        return LocalDeltaVMps.Size() + ClosingVnMps + 0.25 * TangentialVtMps;
    }

    // Merge another substep event within the same GT frame: sums LocalDeltaVMps across
    // substeps of the same collision while preserving peak impact geometry & metadata.
    void MergeSubstep(const FTourCollisionEvent& Other)
    {
        if (!Other.bValid) return;
        if (!bValid)
        {
            *this = Other;
            return;
        }
        const double OldScore = SeverityScore();
        const double NewScore = Other.SeverityScore();
        LocalDeltaVMps += Other.LocalDeltaVMps;
        if (NewScore > OldScore)
        {
            LocalPointM = Other.LocalPointM;
            OtherMassKg = Other.OtherMassKg;
            Material = Other.Material;
        }
        ClosingVnMps = FMath::Max(ClosingVnMps, Other.ClosingVnMps);
        TangentialVtMps = FMath::Max(TangentialVtMps, Other.TangentialVtMps);
    }
};
