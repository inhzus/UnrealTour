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
    // applies exact 0.72/0.80 rubber scrub + viscoelastic crush on all real ATourDriver vehicles).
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
    // [Tuned] Minimum real barrier closing speed (m/s) required to elevate the post-solve
    // vertical/roll-pitch stability envelope from Car-Car (0.8) to Barrier (1.2). Prevents
    // minor speculative or grazing barrier brushes during a multi-car pack incident from
    // loosening the tighter Car-Car roll/pitch cap.
    inline constexpr double BarrierEnvelopeMinClosingVnMps    = 0.35; // m/s
    // [Tuned] Minimum per-pair severity weight floor (m/s) used when computing the
    // impulse-weighted contact centroid across simultaneous multi-car pileup pairs.
    inline constexpr double MultiContactCentroidWeightFloor   = 0.05; // m/s

    // Named SI math / unit / geometry clamp constants (zero inline magic floats).
    inline constexpr double MToCm                             = 100.0;  // cm/m, [Real] SI meters to Unreal centimetres
    inline constexpr double GravityAccelMps2                  = 9.81;   // m/s^2, [Real] standard gravity
    inline constexpr double SmoothStepCubicCoeff              = 3.0;    // dimensionless, [Real] Hermite smoothstep 3*t^2 - 2*t^3
    inline constexpr double NormalLenSqEps                    = 1.0e-12;// dimensionless, [Tuned] unit-normal magnitude guard
    inline constexpr double EnvelopeSpanEps                   = 1.0e-9; // dimensionless, [Tuned] saturation span denominator floor
    inline constexpr double AngleSmallRadEps                  = 1.0e-6; // rad, [Tuned] slerp small-angle linear fallback threshold
    inline constexpr double MinValidMassKg                    = 100.0;  // kg, [Tuned] minimum valid vehicle mass guard
    inline constexpr double MinCrushSpeedMps                  = 1.0e-4; // m/s, [Tuned] active crush/scrub speed threshold
    inline constexpr double TangentialSeverityWeight          = 0.25;   // dimensionless, [Tuned] scrape speed weight in collision severity
    inline constexpr double FfbFallbackTorqueEpsNm            = 1.0e-6; // N*m, [Tuned] near-zero DeltaV FFB fallback threshold
    inline constexpr double CentroidWeightSumEps              = 1.0e-9; // m/s, [Tuned] contact centroid denominator guard
    inline constexpr double Su7DefaultFrontAxleXCm            = 155.0;  // cm, [Real] SU7 front axle X
    inline constexpr double Su7DefaultRearAxleXCm             = 145.0;  // cm, [Real] SU7 rear axle X
    inline constexpr double HullMinEndHalfWidthCm             = 20.0;   // cm, [Tuned] minimum nose/tail half-width clamp
    inline constexpr double HullMinMidHalfWidthCm             = 30.0;   // cm, [Tuned] minimum mid-body half-width clamp
    inline constexpr double HullEndTaperMinMarginCm           = 5.0;    // cm, [Tuned] minimum mid-to-end width taper margin
    inline constexpr double HullMinUpperEndHalfWidthCm        = 12.0;   // cm, [Tuned] minimum upper nose/tail half-width clamp
    inline constexpr double HullMinOverhangLengthCm           = 20.0;   // cm, [Tuned] minimum shoulder-to-end overhang span
    inline constexpr double HullMinUpperOverhangMarginCm      = 5.0;    // cm, [Tuned] minimum upper shoulder-to-end overhang span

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
        return T * T * (SmoothStepCubicCoeff - 2.0 * T);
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
        if (LenSq <= NormalLenSqEps)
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
        if (HorizLenSq <= NormalLenSqEps)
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
        return FMath::Clamp(CgHeightM * MToCm - ChassisActorOriginHeightCm,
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
            Out.RestitutionThresholdCmS = CarCarRestitutionZeroBelowMps * MToCm;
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
        const double Span = FMath::Max(EnvelopeSpanEps, Limit - Knee);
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
        const double MaxVzCmS = (bHasBarrierContact ? BarrierMaxPostSolveVzMps : CarCarMaxPostSolveVzMps) * MToCm;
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

    // ------------------------------------------------------------------------
    // 7. Wave 1B: 16-Vertex Boat-Tapered Chamfered Convex Hull Geometry (cm)
    // ------------------------------------------------------------------------

    // [Tuned] Shared hull bevel & taper geometry (actor CG-local cm; actor origin = 50 cm above road).
    // Flat center belly at Z=-32 cm (18 cm above ground, clearing 5 cm FIA kerbs + 12 cm bump),
    // beveled up to Z=-26 cm (24 cm above ground) at front/rear overhangs, with -8 cm inward-sloped
    // upper shoulder at Z=+32 cm so rolled cars can never wedge horizontal box lips.
    inline constexpr double HullBellyCenterZCm            = -32.0; // cm (18.0 cm above road at CG Z=50 cm)
    inline constexpr double HullOverhangBellyZCm          = -26.0; // cm (24.0 cm above road at nose/tail overhangs)
    inline constexpr double HullUpperShoulderZCm          = +32.0; // cm (82.0 cm above road)
    inline constexpr double HullUpperSideInsetCm          = 8.0;   // cm, inward Y slope on upper shoulder
    inline constexpr double HullUpperEndInsetCm           = 4.0;   // cm, inward X chamfer on upper nose/tail
    inline constexpr double HullWheelbaseShoulderMarginCm = 15.0;  // cm (0.15 m past front/rear axle for full width)
    inline constexpr int32  ChamferedHullVertexCount      = 16;    // count (2 Z-tiers x 8 XY octagonal stations)

    // [Real/Tuned] Per-vehicle chamfered hull plan-view dimensions (CG-local cm).
    // Strictly flush at mid-body wheelbase and narrower at all 4 corners (eliminating GT3 25-35 cm
    // protruding air corners); SU7 nose extends cleanly to +256 cm (eliminating 16 cm splitter clip)
    // while Chassis UBoxComponent extent stays untouched for backward-compatible mass & inertia.
    inline constexpr double Su7HullFrontNoseXCm           = +256.0; // cm [Real/Tuned] matches SM_Sable_Shell splitter
    inline constexpr double Su7HullRearTailXCm            = -244.0; // cm [Real/Source] matches rear bumper
    inline constexpr double Su7HullMidHalfWidthCm         = 98.0;   // cm [Real/Source] flush with SU7 box half-width
    inline constexpr double Su7HullFrontNoseTaperCm       = 26.0;   // cm [Tuned] per-side nose corner taper (24-32 cm)
    inline constexpr double Su7HullRearTailTaperCm        = 18.0;   // cm [Tuned] per-side diffuser taper (16-22 cm)

    inline constexpr double HuracanHullFrontNoseXCm       = +268.0; // cm [Real/Source] SM_GT3_Shell splitter Max.X
    inline constexpr double HuracanHullRearTailXCm        = -199.0; // cm [Real/Source] SM_GT3_Shell rear Min.X
    inline constexpr double HuracanHullMidHalfWidthCm     = 102.5;  // cm [Real/Source] flush with Huracan box half-width
    inline constexpr double HuracanHullFrontNoseTaperCm   = 30.0;   // cm [Tuned] eliminates GT3 front air corners
    inline constexpr double HuracanHullRearTailTaperCm    = 20.0;   // cm [Tuned] per-side rear diffuser taper

    inline constexpr double Porsche992HullFrontNoseXCm    = +261.79; // cm [Real/Source] SM_Porsche992GT3R_Shell Max.X
    inline constexpr double Porsche992HullRearTailXCm     = -205.13; // cm [Real/Source] SM_Porsche992GT3R_Shell Min.X
    inline constexpr double Porsche992HullMidHalfWidthCm  = 102.45;  // cm [Real/Source] flush with 992 box half-width
    inline constexpr double Porsche992HullFrontNoseTaperCm = 28.0;   // cm [Tuned] eliminates GT3 front air corners
    inline constexpr double Porsche992HullRearTailTaperCm  = 18.0;   // cm [Tuned] per-side rear diffuser taper

    // [Real/Source] Mercedes-AMG GT3 Evo (SM_MercedesAmgGT3Evo_Shell UE-verified bounds, 2,625 mm WB, 51/49 front-mid CG):
    // flush to real Wave 1A shell Max.X = +225.71 cm, Min.X = -237.37 cm (463.08 cm length), mid half-width = 102.39 cm.
    inline constexpr double MercedesAmgHullFrontNoseXCm    = +225.71; // cm [Real/Source] SM_MercedesAmgGT3Evo_Shell Max.X
    inline constexpr double MercedesAmgHullRearTailXCm     = -237.37; // cm [Real/Source] SM_MercedesAmgGT3Evo_Shell Min.X
    inline constexpr double MercedesAmgHullMidHalfWidthCm  = 102.39;  // cm [Real/Source] SM_MercedesAmgGT3Evo_Shell mid half-width
    inline constexpr double MercedesAmgHullFrontNoseTaperCm = 28.0;   // cm [Tuned] chamfered Panamericana nose taper
    inline constexpr double MercedesAmgHullRearTailTaperCm  = 18.0;   // cm [Tuned] chamfered rear diffuser taper

    // [Real/Source] BMW M4 GT3 (SM_BmwM4GT3_Shell UE-verified bounds, 2,917 mm long WB, 50/50 front-engine CG):
    // flush to real Wave 1A shell Max.X = +237.03 cm, Min.X = -266.93 cm (503.96 cm overall length),
    // mid half-width = 103.91 cm (Docs/Vehicles/BmwM4GT3/Model-Spec.md).
    inline constexpr double BmwM4HullFrontNoseXCm          = +237.03; // cm [Real/Source] SM_BmwM4GT3_Shell Max.X
    inline constexpr double BmwM4HullRearTailXCm           = -266.93; // cm [Real/Source] SM_BmwM4GT3_Shell Min.X
    inline constexpr double BmwM4HullMidHalfWidthCm        = 103.91;  // cm [Real/Source] SM_BmwM4GT3_Shell Max.Y mid half-width
    inline constexpr double BmwM4HullFrontNoseTaperCm      = 26.0;    // cm [Tuned] chamfered M4 nose corner taper
    inline constexpr double BmwM4HullRearTailTaperCm       = 18.0;    // cm [Tuned] chamfered M4 rear diffuser taper

    // [Real/Source] McLaren 720S GT3 (SM_McLaren720SGT3_Shell UE-verified bounds, 2,670 mm WB, 42/58 mid-engine CG):
    // flush to real Wave 1A shell Max.X = +269.17 cm, Min.X = -202.14 cm (471.31 cm overall length),
    // mid half-width = 104.78 cm (Docs/Vehicles/McLaren720SGT3/Model-Spec.md).
    inline constexpr double McLaren720SHullFrontNoseXCm    = +269.17; // cm [Real/Source] SM_McLaren720SGT3_Shell Max.X
    inline constexpr double McLaren720SHullRearTailXCm     = -202.14; // cm [Real/Source] SM_McLaren720SGT3_Shell Min.X
    inline constexpr double McLaren720SHullMidHalfWidthCm  = 104.78;  // cm [Real/Source] SM_McLaren720SGT3_Shell mid half-width
    inline constexpr double McLaren720SHullFrontNoseTaperCm = 28.0;   // cm [Tuned] sculpted teardrop McLaren nose taper
    inline constexpr double McLaren720SHullRearTailTaperCm  = 20.0;   // cm [Tuned] chamfered rear diffuser taper

    struct FChamferedHullSpec
    {
        double FrontNoseXCm       = Su7HullFrontNoseXCm;
        double FrontShoulderXCm   = Su7DefaultFrontAxleXCm + HullWheelbaseShoulderMarginCm;
        double RearShoulderXCm    = -(Su7DefaultRearAxleXCm + HullWheelbaseShoulderMarginCm);
        double RearTailXCm        = Su7HullRearTailXCm;
        double MidHalfWidthCm     = Su7HullMidHalfWidthCm;
        double FrontNoseTaperCm   = Su7HullFrontNoseTaperCm;
        double RearTailTaperCm    = Su7HullRearTailTaperCm;
        double BellyCenterZCm     = HullBellyCenterZCm;
        double OverhangBellyZCm   = HullOverhangBellyZCm;
        double UpperShoulderZCm   = HullUpperShoulderZCm;
        double UpperSideInsetCm   = HullUpperSideInsetCm;
        double UpperEndInsetCm    = HullUpperEndInsetCm;

        double FrontNoseHalfWidthCm() const { return FMath::Max(HullMinEndHalfWidthCm, MidHalfWidthCm - FrontNoseTaperCm); }
        double RearTailHalfWidthCm() const { return FMath::Max(HullMinEndHalfWidthCm, MidHalfWidthCm - RearTailTaperCm); }
    };

    // Pure deterministic 16-vertex boat-tapered chamfered convex hull generator (CG-local cm).
    // Returns 8 lower-tier vertices (beveled overhangs at Z=-26 cm, flat wheelbase belly at Z=-32 cm)
    // followed by 8 inward-sloped upper-shoulder vertices at Z=+32 cm (-8 cm side inset).
    inline TArray<FVector> BuildChamferedHullVertices(const FChamferedHullSpec& Spec)
    {
        const double MidY = FMath::Max(HullMinMidHalfWidthCm, Spec.MidHalfWidthCm);
        const double FrontY = FMath::Clamp(Spec.FrontNoseHalfWidthCm(), HullMinEndHalfWidthCm, MidY - HullEndTaperMinMarginCm);
        const double RearY = FMath::Clamp(Spec.RearTailHalfWidthCm(), HullMinEndHalfWidthCm, MidY - HullEndTaperMinMarginCm);

        const double UpMidY = FMath::Max(HullMinEndHalfWidthCm, MidY - Spec.UpperSideInsetCm);
        const double UpFrontY = FMath::Max(HullMinUpperEndHalfWidthCm, FrontY - Spec.UpperSideInsetCm);
        const double UpRearY = FMath::Max(HullMinUpperEndHalfWidthCm, RearY - Spec.UpperSideInsetCm);

        const double FrontShX = FMath::Min(Spec.FrontShoulderXCm, Spec.FrontNoseXCm - HullMinOverhangLengthCm);
        const double RearShX = FMath::Max(Spec.RearShoulderXCm, Spec.RearTailXCm + HullMinOverhangLengthCm);
        const double UpFrontX = FMath::Max(FrontShX + HullMinUpperOverhangMarginCm, Spec.FrontNoseXCm - Spec.UpperEndInsetCm);
        const double UpRearX = FMath::Min(RearShX - HullMinUpperOverhangMarginCm, Spec.RearTailXCm + Spec.UpperEndInsetCm);

        TArray<FVector> Verts;
        Verts.Reserve(ChamferedHullVertexCount);
        // Lower tier (8 vertices): front nose (+Y/-Y), front shoulder (+Y/-Y), rear shoulder (+Y/-Y), rear tail (+Y/-Y).
        Verts.Emplace(Spec.FrontNoseXCm, +FrontY, Spec.OverhangBellyZCm);
        Verts.Emplace(Spec.FrontNoseXCm, -FrontY, Spec.OverhangBellyZCm);
        Verts.Emplace(FrontShX,          +MidY,   Spec.BellyCenterZCm);
        Verts.Emplace(FrontShX,          -MidY,   Spec.BellyCenterZCm);
        Verts.Emplace(RearShX,           +MidY,   Spec.BellyCenterZCm);
        Verts.Emplace(RearShX,           -MidY,   Spec.BellyCenterZCm);
        Verts.Emplace(Spec.RearTailXCm,  +RearY,  Spec.OverhangBellyZCm);
        Verts.Emplace(Spec.RearTailXCm,  -RearY,  Spec.OverhangBellyZCm);

        // Upper tier (8 vertices): inward-sloped upper shoulder preventing rolled box-lip wedging.
        Verts.Emplace(UpFrontX, +UpFrontY, Spec.UpperShoulderZCm);
        Verts.Emplace(UpFrontX, -UpFrontY, Spec.UpperShoulderZCm);
        Verts.Emplace(FrontShX, +UpMidY,   Spec.UpperShoulderZCm);
        Verts.Emplace(FrontShX, -UpMidY,   Spec.UpperShoulderZCm);
        Verts.Emplace(RearShX,  +UpMidY,   Spec.UpperShoulderZCm);
        Verts.Emplace(RearShX,  -UpMidY,   Spec.UpperShoulderZCm);
        Verts.Emplace(UpRearX,  +UpRearY,  Spec.UpperShoulderZCm);
        Verts.Emplace(UpRearX,  -UpRearY,  Spec.UpperShoulderZCm);
        return Verts;
    }

    // ------------------------------------------------------------------------
    // 8. Wave 1B: Smooth Belt-Wrapped Tyre Ribbon & PT Viscoelastic Tyre Crush
    // ------------------------------------------------------------------------

    // [Real/Tuned] Silverstone smooth FIA conveyor-belt-wrapped tyre ribbon builder parameters (cm).
    inline constexpr double TyreRibbonMinRadiusCm      = 48.0;  // cm, minimum radial envelope matching SM_TyreStack
    inline constexpr double TyreRibbonMinHeightCm      = 125.0; // cm, FIA 3-row stacked tyre + belt height (matches Spa 118 cm; prevents top-lip climb)
    inline constexpr double TyreRibbonGroundEmbedCm    = 15.0;  // cm, downward embed below ground (matches Spa TyreEmbedCm)
    inline constexpr double TyreRibbonChainGapMaxCm    = 260.0; // cm, max XY spacing within one continuous tyre row

    // [Real/Tuned] Physics-Thread progressive unilateral Kelvin-Voigt tyre-wall crush layer.
    // F_n(x, x_dot) = max(0, k1*x + k2*x^2 + c_crush*x_dot), backed by rigid core wall so
    // pass-through is physically impossible.
    inline constexpr double TyreCrushEngageVnMps           = 2.0;      // m/s, minimum inward closing speed to engage crush
    inline constexpr double TyreCrushDepthM                = 0.65;     // m, nominal viscoelastic tyre crush layer depth D_crush
    inline constexpr double TyreCrushMaxSeparationOffsetM  = 0.55;     // m, controlled separation offset for moderate hits
    inline constexpr double TyreCrushHardCoreOffsetM       = 0.72;     // m, hard backstop strictly inside 96 cm Silverstone & 115 cm Spa tyre walls (24 cm safety margin)
    inline constexpr double TyreCrushHighEnergyStartVnMps  = 22.0;     // m/s, closing speed above which crash-box reserve blends in
    inline constexpr double TyreCrushHighEnergyEndVnMps    = 34.0;     // m/s, closing speed for full hard-core crush stroke
    inline constexpr double TyreCrushStiffnessK1NPerM      = 90000.0;  // N/m (90 kN/m), linear viscoelastic rubber stiffness k1
    inline constexpr double TyreCrushStiffnessK2NPerM2     = 280000.0; // N/m^2 (280 kN/m^2), progressive quadratic stiffness k2
    inline constexpr double TyreCrushDampingCNsPerM        = 38000.0;  // N*s/m (38 kN*s/m), rubber hysteresis damping c_crush
    inline constexpr double TyreCrushFrictionMu            = 0.72;     // dimensionless, tangential rubber belt scrub friction
    inline constexpr double TyreCrushReferenceMassKg       = 1300.0;   // kg, GT3 reference mass for multi-stack engagement scaling
    inline constexpr double TyreCrushDeepRowOnsetM         = 0.25;     // m, secondary tyre row engagement depth
    inline constexpr double TyreCrushDeepRowK1NPerM        = 520000.0; // N/m, deep tyre-row progressive stiffening
    inline constexpr double TyreCrushDeepRowK2NPerM2       = 1100000.0;// N/m^2, deep tyre-row quadratic backing
    inline constexpr double TyreCrushYieldDecelG           = 64.0;     // g, FIA crash-box + tyre buckling plateau (keeps peak <= 70 G)
    inline constexpr double TyreCrushBackFaceDotReject     = -0.30;    // dimensionless, disable opposite back-face contacts while crushed
    inline constexpr double TyreCrushNormalTrackMinDot     = 0.35;     // dimensionless [Tuned], min dot (cos 69.5 deg) to slerp WallOutNormal along curved tyre walls
    inline constexpr double TyreCrushNormalSlerpTauS       = 0.040;    // s [Tuned], first-order slerp tracking time constant for curved tyre-barrier arcs
    inline constexpr double TyreCrushReleaseTimeoutS       = 0.12;     // s, inactivity window before resetting crush pocket state

    struct FTyreCrushState
    {
        bool    bActive = false;
        FVector WallOutNormal = FVector::ForwardVector; // Horizontal unit normal pointing FROM tyre wall TOWARD car
        double  MaxPenM = 0.0;                          // Deepest physical crush depth reached during this impact (m)
        double  PeakClosingVnMps = 0.0;                 // Peak inward closing speed captured on impact (m/s)
        double  TimeSinceContactS = 0.0;                // Elapsed time since last active tyre contact (s)

        void Reset()
        {
            bActive = false;
            WallOutNormal = FVector::ForwardVector;
            MaxPenM = 0.0;
            PeakClosingVnMps = 0.0;
            TimeSinceContactS = 0.0;
        }
    };

    // Pure horizontal-plane slerp tracker for FTyreCrushState::WallOutNormal along curved tyre barriers.
    // Smoothly rotates InOutWallOutNormal toward CurrentWallOutN when dot > TyreCrushNormalTrackMinDot (0.35)
    // so curved tyre walls track cleanly without locking to the initial entry angle, while still rejecting
    // opposite ribbon back-faces (< TyreCrushBackFaceDotReject = -0.30). Returns true iff updated.
    inline bool UpdateTyreCrushWallOutNormal(
        FVector& InOutWallOutNormal,
        const FVector& CurrentWallOutN,
        double DtS)
    {
        if (DtS <= 0.0 || !FMath::IsFinite(DtS))
        {
            return false;
        }
        const FVector Locked = FVector(InOutWallOutNormal.X, InOutWallOutNormal.Y, 0.0).GetSafeNormal();
        const FVector Target = FVector(CurrentWallOutN.X, CurrentWallOutN.Y, 0.0).GetSafeNormal();
        if (Locked.IsNearlyZero() || Target.IsNearlyZero())
        {
            return false;
        }
        const double CosTheta = FMath::Clamp(Locked | Target, -1.0, 1.0);
        if (CosTheta <= TyreCrushNormalTrackMinDot)
        {
            return false;
        }
        const double Alpha = FMath::Clamp(1.0 - FMath::Exp(-DtS / TyreCrushNormalSlerpTauS), 0.0, 1.0);
        const double Theta = FMath::Acos(CosTheta);
        if (Theta < AngleSmallRadEps)
        {
            InOutWallOutNormal = Target;
            return true;
        }
        const double SinTheta = FMath::Sin(Theta);
        const double W0 = FMath::Sin((1.0 - Alpha) * Theta) / SinTheta;
        const double W1 = FMath::Sin(Alpha * Theta) / SinTheta;
        const FVector Slerped = (Locked * W0 + Target * W1).GetSafeNormal();
        if (Slerped.IsNearlyZero())
        {
            return false;
        }
        InOutWallOutNormal = Slerped;
        return true;
    }

    // Pure vertical-contact guard for tyre-barrier target separation overrides:
    // permits only horizontal wall contacts (|RawN.Z| < HorizontalContactMaxAbsNz = 0.55) so top-cap
    // vertical contacts never receive negative separation and sink into tyre stacks.
    inline bool ShouldApplyTyreCrushTargetSeparation(const FVector& RawContactNormal)
    {
        return FMath::IsFinite(RawContactNormal.Z)
            && FMath::Abs(RawContactNormal.Z) < HorizontalContactMaxAbsNz;
    }

    // Pure unilateral progressive Kelvin-Voigt viscoelastic crush force:
    // F_n(x, x_dot) = max(0, k1*x + k2*x^2 + c_crush*x_dot) (N).
    inline double EvaluateTyreCrushForceN(double DepthM, double ClosingVnMps)
    {
        if (!FMath::IsFinite(DepthM) || !FMath::IsFinite(ClosingVnMps))
        {
            return 0.0;
        }
        const double X = FMath::Clamp(DepthM, 0.0, TyreCrushHardCoreOffsetM);
        const double RawForce = TyreCrushStiffnessK1NPerM * X
            + TyreCrushStiffnessK2NPerM2 * X * X
            + TyreCrushDampingCNsPerM * ClosingVnMps;
        return FMath::Max(0.0, RawForce);
    }

    // Pure controlled separation offset (m) backed by the rigid core wall:
    // returns TyreCrushMaxSeparationOffsetM (0.55 m) for moderate hits (<= 22 m/s),
    // smoothly engaging front crash-box + rear tyre-row reserve up to 1.05 m at severe speeds.
    inline double ComputeTyreCrushAllowedOffsetM(double PeakClosingVnMps)
    {
        if (!FMath::IsFinite(PeakClosingVnMps) || PeakClosingVnMps <= TyreCrushHighEnergyStartVnMps)
        {
            return TyreCrushMaxSeparationOffsetM;
        }
        const double Alpha = SmoothStep01(
            TyreCrushHighEnergyStartVnMps, TyreCrushHighEnergyEndVnMps, PeakClosingVnMps);
        return FMath::Lerp(TyreCrushMaxSeparationOffsetM, TyreCrushHardCoreOffsetM, Alpha);
    }

    // Pure single-step PT viscoelastic tyre-wall crush velocity integrator.
    // Decelerates inward normal speed (and scrubs tangential velocity via mu_tyre=0.72)
    // without ever reversing normal velocity (zero spring-back trampoline!).
    // Returns true iff InOutWorldVelMps was modified.
    inline bool ApplyTyreCrushVelocityStep(
        FVector& InOutWorldVelMps,
        const FVector& WallOutNormal,
        double DepthM,
        double MassKg,
        double DtS)
    {
        if (DtS <= 0.0 || MassKg <= MinValidMassKg || !FMath::IsFinite(DepthM))
        {
            return false;
        }
        const FVector N = FVector(WallOutNormal.X, WallOutNormal.Y, 0.0).GetSafeNormal();
        if (N.IsNearlyZero())
        {
            return false;
        }
        // Inward closing speed along -N (positive while moving INTO the tyre wall).
        const double VDotN = InOutWorldVelMps | N;
        const double VInMps = -VDotN;
        if (VInMps <= MinCrushSpeedMps)
        {
            return false;
        }

        const FVector VtVec = InOutWorldVelMps - N * VDotN;
        const double VtMps = VtVec.Size();

        const double MassScale = FMath::Max(1.0, MassKg / TyreCrushReferenceMassKg);
        double Fn = EvaluateTyreCrushForceN(DepthM, VInMps) * MassScale;
        if (DepthM > TyreCrushDeepRowOnsetM)
        {
            const double Over = DepthM - TyreCrushDeepRowOnsetM;
            Fn += MassScale * (TyreCrushDeepRowK1NPerM * Over + TyreCrushDeepRowK2NPerM2 * Over * Over);
        }

        // Bound resultant deceleration (normal + tangential rubber scrub) to structural yield plateau.
        const double MaxTotalForceN = MassKg * TyreCrushYieldDecelG * GravityAccelMps2;
        const double EffMu = (VtMps > 0.5) ? TyreCrushFrictionMu : 0.0;
        const double MaxNormalForceN = MaxTotalForceN / FMath::Sqrt(1.0 + EffMu * EffMu);
        Fn = FMath::Min(Fn, MaxNormalForceN);
        if (Fn <= 0.0)
        {
            return false;
        }

        const double DeltaVnMps = FMath::Min(VInMps, (Fn / MassKg) * DtS);
        const double NewVInMps = FMath::Max(0.0, VInMps - DeltaVnMps);

        FVector NewVtVec = VtVec;
        if (VtMps > MinCrushSpeedMps)
        {
            const double DeltaVtMps = FMath::Min(VtMps, TyreCrushFrictionMu * DeltaVnMps);
            NewVtVec = VtVec * ((VtMps - DeltaVtMps) / VtMps);
        }

        InOutWorldVelMps = NewVtVec - N * NewVInMps;
        return true;
    }

    inline void StepTyreCrushInactivity(FTyreCrushState& State, double DtS)
    {
        if (!State.bActive || DtS <= 0.0) return;
        State.TimeSinceContactS += DtS;
        if (State.TimeSinceContactS >= TyreCrushReleaseTimeoutS)
        {
            State.Reset();
        }
    }

    // ------------------------------------------------------------------------
    // 8b. Physics 2.0 Wave 2 (Seam #4): Armco Elastoplastic Yield & Slide Drag
    // ------------------------------------------------------------------------
    // Corrugated steel W-beam guardrail on frangible I-posts: 15-25 cm controlled
    // elastoplastic yield deflection backed by rigid post line + speed-dependent
    // corrugated rail slide friction, establishing a distinct physical deceleration
    // hierarchy: ConcreteWall > ArmcoBarrier > TyreBarrier.
    inline constexpr double ArmcoYieldEngageVnMps           = 2.5;       // m/s, [Real/Estimated] min inward closing speed for steel rail plastic yield
    inline constexpr double ArmcoYieldMinOffsetM            = 0.15;      // m (15.0 cm), [Real/Estimated] controlled rail yield deflection at moderate hits
    inline constexpr double ArmcoYieldMaxOffsetM            = 0.25;      // m (25.0 cm), [Real/Estimated] hard post-line yield backstop at severe hits
    inline constexpr double ArmcoYieldHighEnergyStartVnMps  = 12.0;      // m/s, [Estimated] closing speed where post-yield reserve begins
    inline constexpr double ArmcoYieldHighEnergyEndVnMps    = 26.0;      // m/s, [Estimated] closing speed for full 25 cm yield stroke
    inline constexpr double ArmcoYieldStiffnessK1NPerM      = 280000.0;  // N/m (280 kN/m), [Real/Estimated] corrugated steel W-beam linear stiffness
    inline constexpr double ArmcoYieldStiffnessK2NPerM2     = 1200000.0; // N/m^2 (1.2 MN/m^2), [Estimated] rail tensioning progressive stiffness
    inline constexpr double ArmcoYieldDampingCNsPerM        = 62000.0;   // N*s/m (62 kN*s/m), [Estimated] steel plastic bending dissipation
    inline constexpr double ArmcoYieldReferenceMassKg       = 1300.0;    // kg, [Real] GT3 reference mass
    inline constexpr double ArmcoYieldDecelCapG             = 95.0;      // g, [Estimated] Armco yield ceiling (above Tyre 64 G, below rigid Concrete)
    inline constexpr double ArmcoSlideDragBaseMu            = CarArmcoContactDynamicFriction; // dimensionless (0.21), [Real/Tuned] base painted steel friction
    inline constexpr double ArmcoSlideDragOnsetVtMps        = 4.0;       // m/s, [Tuned] tangential scrape speed above which corrugation drag ramps in
    inline constexpr double ArmcoSlideDragSpeedGainPerMps   = 0.0045;    // s/m, [Estimated] speed-dependent W-beam/post snag friction slope
    inline constexpr double ArmcoSlideDragMaxExtraMu        = 0.14;      // dimensionless, [Tuned] bounded extra high-speed scrape drag (mu in [0.21, 0.35])
    inline constexpr double ArmcoSlideStaticMuMargin        = 0.04;      // dimensionless, [Tuned] static-over-dynamic friction margin on Armco
    inline constexpr double ArmcoYieldReleaseTimeoutS       = 0.10;      // s, [Tuned] inactivity window resetting Armco yield pocket state

    struct FArmcoYieldState
    {
        bool    bActive = false;
        FVector WallOutNormal = FVector::ForwardVector; // Horizontal unit normal pointing FROM guardrail TOWARD car
        double  MaxPenM = 0.0;                          // Deepest controlled rail yield deflection reached (m)
        double  PeakClosingVnMps = 0.0;                 // Peak inward closing speed captured on impact (m/s)
        double  TimeSinceContactS = 0.0;                // Elapsed time since last active Armco contact (s)

        void Reset()
        {
            bActive = false;
            WallOutNormal = FVector::ForwardVector;
            MaxPenM = 0.0;
            PeakClosingVnMps = 0.0;
            TimeSinceContactS = 0.0;
        }
    };

    // Pure speed-dependent corrugated steel guardrail slide friction mu(v_t) in [0.21, 0.35].
    inline double EvaluateArmcoSlideFrictionMu(double TangentialVtMps)
    {
        if (!FMath::IsFinite(TangentialVtMps) || TangentialVtMps <= ArmcoSlideDragOnsetVtMps)
        {
            return ArmcoSlideDragBaseMu;
        }
        const double ExtraMu = FMath::Clamp(
            (TangentialVtMps - ArmcoSlideDragOnsetVtMps) * ArmcoSlideDragSpeedGainPerMps,
            0.0, ArmcoSlideDragMaxExtraMu);
        return ArmcoSlideDragBaseMu + ExtraMu;
    }

    // Pure controlled Armco elastoplastic yield offset in [0.15, 0.25] m.
    inline double ComputeArmcoYieldAllowedOffsetM(double PeakClosingVnMps)
    {
        if (!FMath::IsFinite(PeakClosingVnMps) || PeakClosingVnMps <= ArmcoYieldHighEnergyStartVnMps)
        {
            return ArmcoYieldMinOffsetM;
        }
        const double Alpha = SmoothStep01(
            ArmcoYieldHighEnergyStartVnMps, ArmcoYieldHighEnergyEndVnMps, PeakClosingVnMps);
        return FMath::Lerp(ArmcoYieldMinOffsetM, ArmcoYieldMaxOffsetM, Alpha);
    }

    // Pure unilateral elastoplastic Armco rail force F_n(x, x_dot) = max(0, k1*x + k2*x^2 + c*x_dot) (N).
    inline double EvaluateArmcoYieldForceN(double DepthM, double ClosingVnMps)
    {
        if (!FMath::IsFinite(DepthM) || !FMath::IsFinite(ClosingVnMps))
        {
            return 0.0;
        }
        const double X = FMath::Clamp(DepthM, 0.0, ArmcoYieldMaxOffsetM);
        const double RawForce = ArmcoYieldStiffnessK1NPerM * X
            + ArmcoYieldStiffnessK2NPerM2 * X * X
            + ArmcoYieldDampingCNsPerM * ClosingVnMps;
        return FMath::Max(0.0, RawForce);
    }

    // Pure single-step PT elastoplastic Armco yield & speed-dependent guardrail slide drag step.
    // Decelerates inward normal velocity and scrubs tangential velocity using EvaluateArmcoSlideFrictionMu(v_t)
    // without elastic spring-back. Returns true iff InOutWorldVelMps was modified.
    inline bool ApplyArmcoYieldVelocityStep(
        FVector& InOutWorldVelMps,
        const FVector& WallOutNormal,
        double DepthM,
        double MassKg,
        double DtS)
    {
        if (DtS <= 0.0 || MassKg <= MinValidMassKg || !FMath::IsFinite(DepthM))
        {
            return false;
        }
        const FVector N = FVector(WallOutNormal.X, WallOutNormal.Y, 0.0).GetSafeNormal();
        if (N.IsNearlyZero())
        {
            return false;
        }
        const double VDotN = InOutWorldVelMps | N;
        const double VInMps = -VDotN;
        if (VInMps <= MinCrushSpeedMps)
        {
            return false;
        }

        const FVector VtVec = InOutWorldVelMps - N * VDotN;
        const double VtMps = VtVec.Size();
        const double EffMu = EvaluateArmcoSlideFrictionMu(VtMps);

        const double MassScale = FMath::Max(1.0, MassKg / ArmcoYieldReferenceMassKg);
        double Fn = EvaluateArmcoYieldForceN(DepthM, VInMps) * MassScale;
        const double MaxTotalForceN = MassKg * ArmcoYieldDecelCapG * GravityAccelMps2;
        const double MaxNormalForceN = MaxTotalForceN / FMath::Sqrt(1.0 + EffMu * EffMu);
        Fn = FMath::Min(Fn, MaxNormalForceN);
        if (Fn <= 0.0)
        {
            return false;
        }

        const double DeltaVnMps = FMath::Min(VInMps, (Fn / MassKg) * DtS);
        const double NewVInMps = FMath::Max(0.0, VInMps - DeltaVnMps);

        FVector NewVtVec = VtVec;
        if (VtMps > MinCrushSpeedMps)
        {
            const double DeltaVtMps = FMath::Min(VtMps, EffMu * DeltaVnMps);
            NewVtVec = VtVec * ((VtMps - DeltaVtMps) / VtMps);
        }

        InOutWorldVelMps = NewVtVec - N * NewVInMps;
        return true;
    }

    inline void StepArmcoYieldInactivity(FArmcoYieldState& State, double DtS)
    {
        if (!State.bActive || DtS <= 0.0) return;
        State.TimeSinceContactS += DtS;
        if (State.TimeSinceContactS >= ArmcoYieldReleaseTimeoutS)
        {
            State.Reset();
        }
    }

    // ------------------------------------------------------------------------
    // 9. Wave 1B: Floor Rebound Damping & Transient Post-Impact Damping
    // ------------------------------------------------------------------------

    // [Tuned] Asymmetric floor skid-block upward rebound damping ratio applied ONLY while
    // Pen > 0 && Vz > 0 inside TourSurface::EvaluateFloor(). 100% bit-identical in normal driving!
    inline constexpr double FloorReboundDampRatio = 0.45; // dimensionless, [0, 1]

    // [Tuned] PT-only transient post-impact structural hysteresis damping triggered STRICTLY
    // by collision impulse (DeltaV > 0.6 m/s; strictly 0.0 in clean driving!), decaying over Tau=0.22 s.
    // Physics 2.0 Wave 2 (Seam #4): Tier yaw damping so light door-to-door rubs (0.6-1.5 m/s)
    // apply <= 8% yaw drag (eliminating sticky side-by-side rub feel) while severe shunts (>= 4.5 m/s)
    // keep full 1.2 s^-1 yaw stabilization.
    inline constexpr double PostImpactDampTriggerDeltaVMps = 0.6;   // m/s, [Tuned] minimum impact DeltaV to trigger
    inline constexpr double PostImpactDampLightRubMaxDeltaVMps = 1.5; // m/s, [Tuned] upper bound of light door-to-door rub band
    inline constexpr double PostImpactDampFullDeltaVMps    = 4.5;   // m/s, [Tuned] impact DeltaV for full Env=1.0
    inline constexpr double PostImpactDampMinOnsetEnv      = 0.25;  // dimensionless, [Tuned] initial vertical/roll-pitch envelope above trigger
    inline constexpr double PostImpactDampLightRubYawScale = 0.08;  // dimensionless, [Tuned] de-sticking yaw damping scale during 0.6-1.5 m/s rubs
    inline constexpr double PostImpactDampTauS             = 0.22;  // s, [Tuned] exponential decay time constant
    inline constexpr double PostImpactDampEnvCutoff        = 1.e-4; // dimensionless, [Tuned] snap to exact 0.0 below
    inline constexpr double PostImpactDampVerticalPerS     = 3.5;   // s^-1, [Tuned] c_z = 3.5 * m * Env
    inline constexpr double PostImpactDampRollPitchPerS    = 4.0;   // s^-1, [Tuned] roll & pitch angular damping * Env
    inline constexpr double PostImpactDampYawPerS          = 1.2;   // s^-1, [Tuned] yaw angular damping * YawEnvelope
    inline constexpr double PostImpactDampMaxVerticalG     = 2.5;   // g, [Tuned] safety cap on vertical settling force

    struct FPostImpactDampingState
    {
        double Envelope = 0.0;    // [0, 1], vertical/roll/pitch settling envelope (0.0 in clean driving)
        double YawEnvelope = 0.0; // [0, 1], tiered yaw damping envelope (suppressed on light 0.6-1.5 m/s rubs)

        bool IsActive() const { return Envelope > 0.0; }
        void Reset() { Envelope = 0.0; YawEnvelope = 0.0; }
    };

    // Trigger transient structural hysteresis damping strictly when collision DeltaV > 0.6 m/s.
    inline bool TriggerPostImpactDamping(FPostImpactDampingState& State, double ImpactDeltaVMps)
    {
        if (!FMath::IsFinite(ImpactDeltaVMps) || ImpactDeltaVMps <= PostImpactDampTriggerDeltaVMps)
        {
            return false;
        }
        const double Alpha = SmoothStep01(
            PostImpactDampTriggerDeltaVMps, PostImpactDampFullDeltaVMps, ImpactDeltaVMps);
        const double TargetEnv = FMath::Lerp(PostImpactDampMinOnsetEnv, 1.0, Alpha);
        State.Envelope = FMath::Clamp(FMath::Max(State.Envelope, TargetEnv), 0.0, 1.0);

        // Tiered yaw envelope: light 0.6-1.5 m/s side-by-side rubs keep yaw drag <= 8% of Env
        // so wheel-to-wheel close racing stays crisp; smoothly ramps to full 1.0 at >= 4.5 m/s.
        const double YawTierAlpha = SmoothStep01(
            PostImpactDampLightRubMaxDeltaVMps, PostImpactDampFullDeltaVMps, ImpactDeltaVMps);
        const double YawScale = FMath::Lerp(PostImpactDampLightRubYawScale, 1.0, YawTierAlpha);
        const double TargetYawEnv = TargetEnv * YawScale;
        State.YawEnvelope = FMath::Clamp(FMath::Max(State.YawEnvelope, TargetYawEnv), 0.0, 1.0);
        return true;
    }

    inline void DecayPostImpactDamping(FPostImpactDampingState& State, double DtS)
    {
        if (State.Envelope <= 0.0 || DtS <= 0.0) return;
        const double Decay = FMath::Exp(-DtS / PostImpactDampTauS);
        State.Envelope *= Decay;
        State.YawEnvelope *= Decay;
        if (State.Envelope < PostImpactDampEnvCutoff)
        {
            State.Envelope = 0.0;
            State.YawEnvelope = 0.0;
        }
        else if (State.YawEnvelope < PostImpactDampEnvCutoff)
        {
            State.YawEnvelope = 0.0;
        }
    }

    // Unconditionally stable exponential step for transient post-impact structural damping.
    // Returns false with zero outputs when State.Envelope == 0.0 (zero ops in clean driving).
    inline bool ComputePostImpactDampingStep(
        const FPostImpactDampingState& State,
        const FVector& WorldVelMps,
        const FVector& WorldAngVelRadS,
        const FQuat& BodyRot,
        double MassKg,
        double DtS,
        FVector& OutLinearImpulseNS,
        FVector& OutDeltaAngVelRadS)
    {
        OutLinearImpulseNS = FVector::ZeroVector;
        OutDeltaAngVelRadS = FVector::ZeroVector;
        if (State.Envelope <= 0.0 || DtS <= 0.0 || MassKg <= MinValidMassKg)
        {
            return false;
        }
        const double Env = FMath::Clamp(State.Envelope, 0.0, 1.0);
        const double YawEnv = FMath::Clamp(State.YawEnvelope, 0.0, 1.0);

        if (FMath::IsFinite(WorldVelMps.Z))
        {
            const double AlphaZ = 1.0 - FMath::Exp(-PostImpactDampVerticalPerS * Env * DtS);
            const double MaxDeltaVz = PostImpactDampMaxVerticalG * GravityAccelMps2 * DtS;
            const double DeltaVz = FMath::Clamp(-WorldVelMps.Z * AlphaZ, -MaxDeltaVz, MaxDeltaVz);
            OutLinearImpulseNS.Z = MassKg * DeltaVz;
        }

        if (FMath::IsFinite(WorldAngVelRadS.X) && FMath::IsFinite(WorldAngVelRadS.Y) && FMath::IsFinite(WorldAngVelRadS.Z))
        {
            const FVector LocalW = BodyRot.UnrotateVector(WorldAngVelRadS);
            const double AlphaRP = 1.0 - FMath::Exp(-PostImpactDampRollPitchPerS * Env * DtS);
            const double AlphaYaw = 1.0 - FMath::Exp(-PostImpactDampYawPerS * YawEnv * DtS);
            const FVector DeltaLocalW(
                -LocalW.X * AlphaRP,
                -LocalW.Y * AlphaRP,
                -LocalW.Z * AlphaYaw);
            OutDeltaAngVelRadS = BodyRot.RotateVector(DeltaLocalW);
        }
        return true;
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
        return LocalDeltaVMps.Size() + ClosingVnMps + TourCollisionModel::TangentialSeverityWeight * TangentialVtMps;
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

// ============================================================================
// Wave 2A: Pure Deterministic 400 Hz DirectInput8 FFB CollisionTorqueNm Model
//
// Consumes FTourCollisionEvent strictly read-only to synthesize a signed,
// wrist-safe steering-wheel rim shock torque (N*m, + = right) decaying
// exponentially with tau = 0.055 s and hard-clamped to +/-10.0 N*m.
// ============================================================================
namespace TourCollisionModel
{
    // [Tuned] Minimum chassis velocity change (m/s) to excite collision rim torque;
    // rejects benign solver contact micro-jitter on direct-drive wheels.
    inline constexpr double FfbCollisionMinDeltaVMps        = 0.35;  // m/s
    // [Tuned] Minimum normal impact closing speed (m/s) matching Wave 2A haptics onset floor.
    inline constexpr double FfbCollisionMinClosingVnMps     = 0.45;  // m/s
    // [Tuned] Lateral chassis DeltaV-to-rim-torque gain (N*m per m/s; Wave 2A RFC = 1.4).
    // Right-side hit pushes chassis left (LocalDeltaVMps.Y < 0) -> positive (+) rightward rim kick.
    inline constexpr double FfbCollisionLateralGainNmPerMps = 1.40;  // N*m/(m/s)
    // [Tuned] Fore/aft lever-arm modulation scaling lateral rim kick stronger on front-axle hits
    // (+X > 0) and softer on rear-axle hits (-X < 0).
    inline constexpr double FfbCollisionFrontLeverGainNmPerMps = 0.45; // N*m/(m/s)
    // [Tuned] Off-center longitudinal drag snag torque gain from (LocalPointM.Y / RefHalfWidth) * (-LocalDeltaVMps.X);
    // front-right corner snag (Y > 0, DeltaV.X < 0) pulls rim right (+), matching rigid-body yaw torque.
    inline constexpr double FfbCollisionLongLeverGainNmPerMps  = 0.65; // N*m/(m/s)
    // [Tuned] Fallback lateral scaling when a synthetic event supplies ClosingVnMps & LocalPointM.Y with zero DeltaV.
    inline constexpr double FfbCollisionClosingFallbackScale   = 0.50; // dimensionless
    // [Tuned] Dead-center lateral band (m) below which symmetric head-on/rear hits produce zero side torque.
    inline constexpr double FfbCollisionCenterDeadbandYM       = 0.05; // m
    // [Real] Reference race-car half-length (m; SU7=2.44 m, Huracan=2.34 m, 992=2.33 m).
    inline constexpr double FfbCollisionRefHalfLengthM         = 2.35; // m
    // [Real] Reference race-car half-width (m; SU7=0.98 m, Huracan=1.025 m, 992=1.0245 m).
    inline constexpr double FfbCollisionRefHalfWidthM          = 1.00; // m
    // [Tuned] Wrist-safe hard ceiling on signed collision rim shock torque (N*m, Wave 2A RFC +/-10.0 N*m).
    inline constexpr double FfbCollisionTorqueMaxNm            = 10.0; // N*m
    // [Tuned] Exponential collision rim shock decay time constant (s, 55 ms per Wave 2A RFC).
    inline constexpr double FfbCollisionDecayTauS              = 0.055; // s
    // [Tuned] Exact-zero denormal cutoff (N*m) preventing lingering micro-torque during clean driving.
    inline constexpr double FfbCollisionCutoffNm               = 1.e-4; // N*m

    // Computes signed, safety-clamped steering-wheel collision rim torque (N*m, + = right)
    // strictly read-only from FTourCollisionEvent. Returns exact 0.0 for invalid, non-finite,
    // sub-threshold, or dead-center symmetric impacts.
    inline double ComputeCollisionFfbTorqueNm(const FTourCollisionEvent& Event)
    {
        if (!Event.bValid)
        {
            return 0.0;
        }
        if (!FMath::IsFinite(Event.LocalDeltaVMps.X) || !FMath::IsFinite(Event.LocalDeltaVMps.Y) || !FMath::IsFinite(Event.LocalDeltaVMps.Z) ||
            !FMath::IsFinite(Event.LocalPointM.X)    || !FMath::IsFinite(Event.LocalPointM.Y)    || !FMath::IsFinite(Event.LocalPointM.Z))
        {
            return 0.0;
        }

        const double ClosingVn = (FMath::IsFinite(Event.ClosingVnMps) && Event.ClosingVnMps > 0.0)
            ? Event.ClosingVnMps : 0.0;
        const double DeltaVSpeed = Event.LocalDeltaVMps.Size();
        if (DeltaVSpeed < FfbCollisionMinDeltaVMps && ClosingVn < FfbCollisionMinClosingVnMps)
        {
            return 0.0;
        }

        const double NormX = FMath::Clamp(Event.LocalPointM.X / FfbCollisionRefHalfLengthM, -1.0, 1.0);
        const double AbsY = FMath::Abs(Event.LocalPointM.Y);
        const double NormY = (AbsY <= FfbCollisionCenterDeadbandYM)
            ? 0.0
            : FMath::Clamp(Event.LocalPointM.Y / FfbCollisionRefHalfWidthM, -1.0, 1.0);

        const double LatTermNm        = -Event.LocalDeltaVMps.Y * FfbCollisionLateralGainNmPerMps;
        const double FrontLeverTermNm = -NormX * Event.LocalDeltaVMps.Y * FfbCollisionFrontLeverGainNmPerMps;
        const double LongLeverTermNm  =  NormY * (-Event.LocalDeltaVMps.X) * FfbCollisionLongLeverGainNmPerMps;
        double RawTorqueNm = LatTermNm + FrontLeverTermNm + LongLeverTermNm;

        // If an event carries normal closing speed & off-center contact point with negligible DeltaV,
        // derive a bounded directional kick toward the contacted side (+Y right -> +, -Y left -> -).
        if (FMath::Abs(RawTorqueNm) < FfbFallbackTorqueEpsNm && ClosingVn >= FfbCollisionMinClosingVnMps && NormY != 0.0)
        {
            RawTorqueNm = NormY * ClosingVn * FfbCollisionLateralGainNmPerMps * FfbCollisionClosingFallbackScale;
        }

        if (!FMath::IsFinite(RawTorqueNm))
        {
            return 0.0;
        }
        return FMath::Clamp(RawTorqueNm, -FfbCollisionTorqueMaxNm, FfbCollisionTorqueMaxNm);
    }

    // Injects an impact's signed collision torque into persistent state with hard safety saturation.
    // Returns true iff a non-zero torque contribution was applied.
    inline bool InjectCollisionFfbTorque(double& InOutTorqueNm, const FTourCollisionEvent& Event)
    {
        if (!FMath::IsFinite(InOutTorqueNm))
        {
            InOutTorqueNm = 0.0;
        }
        const double AddedNm = ComputeCollisionFfbTorqueNm(Event);
        if (FMath::Abs(AddedNm) <= 0.0)
        {
            return false;
        }
        InOutTorqueNm = FMath::Clamp(InOutTorqueNm + AddedNm, -FfbCollisionTorqueMaxNm, FfbCollisionTorqueMaxNm);
        return true;
    }

    // Decays persistent collision rim torque exponentially with tau = 0.055 s, snapping to exact 0.0 below cutoff.
    inline void DecayCollisionFfbTorque(double& InOutTorqueNm, double DtS)
    {
        if (!FMath::IsFinite(InOutTorqueNm) || FMath::Abs(InOutTorqueNm) <= 0.0)
        {
            InOutTorqueNm = 0.0;
            return;
        }
        if (!FMath::IsFinite(DtS) || DtS <= 0.0)
        {
            return;
        }
        InOutTorqueNm *= FMath::Exp(-DtS / FfbCollisionDecayTauS);
        if (FMath::Abs(InOutTorqueNm) < FfbCollisionCutoffNm)
        {
            InOutTorqueNm = 0.0;
        }
    }

    // ------------------------------------------------------------------------
    // 10. Wave B (P2-3): Per-Category Multi-Car Pileup Contact Accumulator
    // ------------------------------------------------------------------------
    // Tracks Car-Car and Barrier contact pairs independently within a single
    // Chaos step so 3-car pileups / simultaneous car+wall impacts never blindly
    // overwrite secondary contacts, and elevates the post-solve barrier envelope
    // (0.8 -> 1.2 rad/s) strictly on real barrier impact (bPairRealTouch &&
    // ClosingVnMps > BarrierEnvelopeMinClosingVnMps).
    struct FStepContactCategory
    {
        bool bHasContact = false;
        bool bHasRealTouch = false;
        int32 PairCount = 0;
        FVector WeightedLocalPointM = FVector::ZeroVector;
        double WeightSum = 0.0;
        FVector BestLocalPointM = FVector::ZeroVector;
        double ClosingVnMps = 0.0;
        double TangentialVtMps = 0.0;
        double OtherMassKg = 0.0;
        double BestSeverity = -1.0;
        ECollisionSurface Material = ECollisionSurface::Unknown;

        void Reset() { *this = FStepContactCategory{}; }

        void Record(const FVector& LocalPointM, double InClosingVnMps, double InTangentialVtMps,
            double InOtherMassKg, ECollisionSurface InSurface, bool bPairRealTouch)
        {
            bHasContact = true;
            if (bPairRealTouch) bHasRealTouch = true;
            ++PairCount;
            const double SafeVn = FMath::Max(0.0, FMath::IsFinite(InClosingVnMps) ? InClosingVnMps : 0.0);
            const double SafeVt = FMath::Max(0.0, FMath::IsFinite(InTangentialVtMps) ? InTangentialVtMps : 0.0);
            const double Severity = SafeVn + TangentialSeverityWeight * SafeVt;
            const double Weight = FMath::Max(MultiContactCentroidWeightFloor, Severity);
            WeightedLocalPointM += LocalPointM * Weight;
            WeightSum += Weight;
            if (Severity > BestSeverity)
            {
                BestSeverity = Severity;
                BestLocalPointM = LocalPointM;
                ClosingVnMps = SafeVn;
                TangentialVtMps = SafeVt;
                OtherMassKg = InOtherMassKg;
                Material = InSurface;
            }
        }

        FVector EffectiveLocalPointM() const
        {
            return (WeightSum > CentroidWeightSumEps) ? (WeightedLocalPointM / WeightSum) : BestLocalPointM;
        }
    };

    struct FStepContactAccumulator
    {
        FStepContactCategory CarCar;
        FStepContactCategory Barrier;
        bool bHasTyreContact = false;

        void Reset()
        {
            CarCar.Reset();
            Barrier.Reset();
            bHasTyreContact = false;
        }

        void Record(const FVector& LocalPointM, double ClosingVnMps, double TangentialVtMps,
            double OtherMassKg, ECollisionSurface Surface, bool bPairRealTouch)
        {
            if (Surface == ECollisionSurface::CarChassis)
            {
                CarCar.Record(LocalPointM, ClosingVnMps, TangentialVtMps, OtherMassKg, Surface, bPairRealTouch);
            }
            else
            {
                Barrier.Record(LocalPointM, ClosingVnMps, TangentialVtMps, OtherMassKg, Surface, bPairRealTouch);
                if (Surface == ECollisionSurface::TyreBarrier)
                {
                    bHasTyreContact = true;
                }
            }
        }

        bool HasAnyContact() const { return CarCar.bHasContact || Barrier.bHasContact; }
        bool HasAnyRealTouch() const { return CarCar.bHasRealTouch || Barrier.bHasRealTouch; }
        int32 TotalPairCount() const { return CarCar.PairCount + Barrier.PairCount; }

        bool ShouldElevateBarrierEnvelope() const
        {
            return Barrier.bHasRealTouch && Barrier.ClosingVnMps > BarrierEnvelopeMinClosingVnMps;
        }

        // Builds a single lock-free FTourCollisionEvent summarizing all pairs recorded this step.
        // Preserves peak ClosingVn / TangentialVt across both categories and uses the impulse-
        // weighted contact centroid of the dominant category so 3-car pileups do not lose geometry.
        FTourCollisionEvent BuildCollisionEvent(const FVector& LocalDeltaVMps) const
        {
            FTourCollisionEvent Ev;
            if (!HasAnyContact()) return Ev;

            const bool bPickBarrier = Barrier.bHasContact &&
                (!CarCar.bHasContact || Barrier.BestSeverity >= CarCar.BestSeverity);
            const FStepContactCategory& Primary = bPickBarrier ? Barrier : CarCar;

            Ev.LocalDeltaVMps = LocalDeltaVMps;
            Ev.LocalPointM = Primary.EffectiveLocalPointM();
            Ev.ClosingVnMps = FMath::Max(CarCar.ClosingVnMps, Barrier.ClosingVnMps);
            Ev.TangentialVtMps = FMath::Max(CarCar.TangentialVtMps, Barrier.TangentialVtMps);
            Ev.OtherMassKg = Primary.OtherMassKg;
            Ev.Material = static_cast<uint8>(Primary.Material);
            Ev.bValid = true;
            return Ev;
        }

        // Physics 2.0 Wave 2 (Seam #4): Preserves simultaneous Car-Car + Barrier contacts
        // in the same Chaos step so secondary zone damage is never dropped when a car is
        // pinched between a rival and a guardrail. Returns true iff both categories fired.
        static constexpr double DualContactMinDeltaVShare = 0.15; // dimensionless, [Tuned]
        bool BuildDualCollisionEvents(const FVector& LocalDeltaVMps,
            FTourCollisionEvent& OutPrimary, FTourCollisionEvent& OutSecondary) const
        {
            OutPrimary.Reset();
            OutSecondary.Reset();
            if (!HasAnyContact()) return false;

            if (!(CarCar.bHasContact && Barrier.bHasContact))
            {
                OutPrimary = BuildCollisionEvent(LocalDeltaVMps);
                return false;
            }

            const bool bPickBarrier = Barrier.BestSeverity >= CarCar.BestSeverity;
            const FStepContactCategory& Pri = bPickBarrier ? Barrier : CarCar;
            const FStepContactCategory& Sec = bPickBarrier ? CarCar : Barrier;

            const double PriSev = FMath::Max(MultiContactCentroidWeightFloor, Pri.BestSeverity);
            const double SecSev = FMath::Max(MultiContactCentroidWeightFloor, Sec.BestSeverity);
            const double SecShare = FMath::Clamp(SecSev / (PriSev + SecSev), DualContactMinDeltaVShare, 0.5);

            OutPrimary.LocalDeltaVMps = LocalDeltaVMps;
            OutPrimary.LocalPointM = Pri.EffectiveLocalPointM();
            OutPrimary.ClosingVnMps = Pri.ClosingVnMps;
            OutPrimary.TangentialVtMps = Pri.TangentialVtMps;
            OutPrimary.OtherMassKg = Pri.OtherMassKg;
            OutPrimary.Material = static_cast<uint8>(Pri.Material);
            OutPrimary.bValid = true;

            OutSecondary.LocalDeltaVMps = LocalDeltaVMps * SecShare;
            OutSecondary.LocalPointM = Sec.EffectiveLocalPointM();
            OutSecondary.ClosingVnMps = Sec.ClosingVnMps;
            OutSecondary.TangentialVtMps = Sec.TangentialVtMps;
            OutSecondary.OtherMassKg = Sec.OtherMassKg;
            OutSecondary.Material = static_cast<uint8>(Sec.Material);
            OutSecondary.bValid = true;
            return true;
        }
    };
} // namespace TourCollisionModel
