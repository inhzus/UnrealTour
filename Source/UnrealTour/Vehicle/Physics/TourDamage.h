#pragma once
#include "CoreMinimal.h"
#include "TourCollisionModel.h"
#include <type_traits>

// Physics 1.6 Wave 1A: Lightweight tiered mechanical & aerodynamic collision damage model.
// Pure SI deterministic POD state and helpers; zero UObject/world/heap dependencies;
// safe on Chaos 960 Hz physics thread and in pure C++ unit tests.
//
// Modes match TourSettings::ETourDamageMode & FTourDamageTelemetry::Mode numerically:
//   0 = Off       (strict 0-ULP bypass; default on FVehicleState for pure unit-test parity)
//   1 = Light     (half Realistic caps; linear auto-repair after 5.0 s clean driving over 12.0 s)
//   2 = Realistic (full bounded caps; persists until ReturnToGrid; RecoverPlayerToTrack does NOT repair)
namespace TourDamage
{
    enum class EDamageMode : uint8
    {
        Off       = 0,
        Light     = 1,
        Realistic = 2
    };

    namespace Constants
    {
        inline constexpr int32 ZoneCount = 6; // 0=FrontAero, 1=RearAero, 2=FL, 3=FR, 4=RL, 5=RR
        inline constexpr int32 ZoneFrontAero = 0;
        inline constexpr int32 ZoneRearAero  = 1;
        inline constexpr int32 ZoneCornerFL  = 2;
        inline constexpr int32 ZoneCornerFR  = 3;
        inline constexpr int32 ZoneCornerRL  = 4;
        inline constexpr int32 ZoneCornerRR  = 5;

        // Impact severity curve (SI m/s, dimensionless):
        inline constexpr double VOnsetMps = 2.8;             // m/s (~10 km/h), [Tuned] deadzone protecting light wheel-to-wheel rubs
        inline constexpr double VFullMps  = 22.0;            // m/s (~79 km/h), [Tuned] full-scale rigid barrier hit
        inline constexpr double ClosingVnWeight = 0.75;      // dimensionless, [Tuned] weight on pre-solve normal closing speed
        inline constexpr double SeverityExponent = 1.35;     // dimensionless, [Tuned] super-linear impact energy mapping

        // Surface absorption multipliers k_mat (dimensionless):
        inline constexpr double MatCoeffTyreBarrier  = 0.65; // [Estimated] FIA tyre wall energy absorption
        inline constexpr double MatCoeffCarChassis   = 0.85; // [Estimated] deformable car-to-car contact
        inline constexpr double MatCoeffArmcoBarrier = 1.00; // [Estimated] steel guardrail reference
        inline constexpr double MatCoeffConcreteWall = 1.15; // [Estimated] rigid concrete barrier
        inline constexpr double MatCoeffDefault      = 1.00; // [Tuned] fallback for Unknown surface

        // Per-zone peak-latch debounce window preventing 3-8 Chaos substeps of one impact double-counting:
        inline constexpr double DebounceWindowS = 0.20;      // s (200 ms), [Tuned]

        // Tier caps & Light auto-repair timing:
        inline constexpr double LightDamageCap        = 0.50; // dimensionless, [Tuned] Light mode max damage (50% of Realistic)
        inline constexpr double RealisticDamageCap    = 1.00; // dimensionless, [Tuned] Realistic mode max damage
        inline constexpr double LightRecoveryDelayS   = 5.0;  // s, [Tuned] clean-driving delay before Light auto-repair starts
        inline constexpr double LightRecoveryDurationS = 12.0;// s, [Tuned] linear recovery span from LightDamageCap to 0

        // Realistic-tier (D = 1.0) physical degradation bounds (strictly controllable):
        inline constexpr double FrontDownforceLossMax    = 0.38; // dimensionless (-38% front downforce at D=1.0 -> 0.62x)
        inline constexpr double FrontDragIncreaseMax     = 0.14; // dimensionless (+14% aero drag at D=1.0)
        inline constexpr double RearDownforceLossMax     = 0.25; // dimensionless (-25% rear downforce at D=1.0 -> 0.75x)
        inline constexpr double RearDragIncreaseMax      = 0.08; // dimensionless (+8% aero drag at D=1.0)
        inline constexpr double CornerDamperLossMax      = 0.35; // dimensionless (-35% corner damper force at D=1.0 -> 0.65x)
        inline constexpr double CornerRollingIncreaseMax = 0.35; // dimensionless (+35% corner rolling resistance at D=1.0 -> 1.35x)
        inline constexpr double MaxSteerBiasDeg          = 2.5;  // deg, [Tuned] max front-wheel steering pull from L/R corner asymmetry
        inline constexpr double MaxSteerTorqueBiasNm     = 1.2;  // N*m, [Tuned] max static steering-wheel rim pull from L/R asymmetry
        inline constexpr double SteerTorqueSpeedOnsetMps = 0.5;  // m/s, [Tuned] low-speed smooth fade-in for damage rim pull
        inline constexpr double SteerTorqueSpeedFullMps  = 5.0;  // m/s, [Tuned] speed at full damage rim pull

        // Contact-zone classification thresholds (normalized to vehicle half-length / half-width):
        inline constexpr double DefaultHalfLengthM       = 2.25; // m, [Estimated] nominal GT3/SU7 half-length
        inline constexpr double DefaultHalfWidthM        = 0.95; // m, [Estimated] nominal GT3/SU7 half-width
        inline constexpr double MinHalfLengthM           = 0.50; // m, [Tuned] denominator safety floor
        inline constexpr double MinHalfWidthM            = 0.40; // m, [Tuned] denominator safety floor
        inline constexpr double FrontRearXNormThreshold  = 0.35; // dimensionless, |x_norm| threshold for front/rear aero zone
        inline constexpr double FrontRearDvAxisRatio     = 0.65; // dimensionless, |dv_x|/|dv| threshold for head-on/rear-end hits
        inline constexpr double SideYNormThreshold       = 0.45; // dimensionless, |y_norm| threshold for corner suspension hit
        inline constexpr double SideLateralDvThresholdMps = 2.5; // m/s, |dv_y| threshold for corner suspension hit
        inline constexpr double MidSideXBand             = 0.15; // dimensionless, mid-side split band [-0.15, +0.15]
        inline constexpr double MidSideCornerWeight      = 0.70; // dimensionless, front/rear split weight on pure mid-side impact
        inline constexpr double FrontHitCornerSpillWeight = 0.35;// dimensionless, front impact spill to front corner(s)
        inline constexpr double SideBiasYDeadband        = 0.15; // dimensionless, front impact L/R corner selection deadband
        inline constexpr double SideSelectYDeadband      = 0.05; // dimensionless, side-impact L/R disambiguation deadband
        inline constexpr double FallbackAeroWeight       = 0.50; // dimensionless, fallback weight if impact hits unmapped point
        inline constexpr double UninitializedHitTimeS    = -1.0e9; // s, sentinel ensuring first hit always opens a fresh window
        inline constexpr double MinDamageActiveEps       = 1.0e-9; // dimensionless, non-zero damage gate
        inline constexpr double HudCornerWarnThreshold   = 0.15; // dimensionless, threshold for HUD bDamaged / bAnyDamaged
    }

    struct FConfig
    {
        double HalfLengthM = Constants::DefaultHalfLengthM;
        double HalfWidthM  = Constants::DefaultHalfWidthM;
    };

    struct FState
    {
        uint8 Mode        = static_cast<uint8>(EDamageMode::Off);
        uint8 bRecovering = 0;
        uint8 Reserved[6] = {};
        double FrontAero  = 0.0;          // [0..1]
        double RearAero   = 0.0;          // [0..1]
        double CornerSusp[4] = {};        // [0..1] FL, FR, RL, RR
        double LastHitTimeS[Constants::ZoneCount] = {
            Constants::UninitializedHitTimeS, Constants::UninitializedHitTimeS,
            Constants::UninitializedHitTimeS, Constants::UninitializedHitTimeS,
            Constants::UninitializedHitTimeS, Constants::UninitializedHitTimeS
        };
        double PeakRawInWindow[Constants::ZoneCount] = {};
        double TimeSinceLastAnyHitS = 0.0;
        double SimTimeS = 0.0;

        EDamageMode GetMode() const noexcept
        {
            return (Mode <= static_cast<uint8>(EDamageMode::Realistic))
                ? static_cast<EDamageMode>(Mode)
                : EDamageMode::Off;
        }

        double ModeCap() const noexcept
        {
            switch (GetMode())
            {
            case EDamageMode::Light:     return Constants::LightDamageCap;
            case EDamageMode::Realistic: return Constants::RealisticDamageCap;
            case EDamageMode::Off:
            default:                     return 0.0;
            }
        }

        bool IsEnabled() const noexcept
        {
            return Mode != static_cast<uint8>(EDamageMode::Off);
        }

        bool HasAnyDamage() const noexcept
        {
            return FrontAero > Constants::MinDamageActiveEps
                || RearAero > Constants::MinDamageActiveEps
                || CornerSusp[0] > Constants::MinDamageActiveEps
                || CornerSusp[1] > Constants::MinDamageActiveEps
                || CornerSusp[2] > Constants::MinDamageActiveEps
                || CornerSusp[3] > Constants::MinDamageActiveEps;
        }

        // Fast zero-overhead check used on 960 Hz hot path (exact 0-ULP bypass when false).
        bool IsActive() const noexcept
        {
            return IsEnabled() && HasAnyDamage();
        }

        bool HasHudWarning() const noexcept
        {
            return IsEnabled() && (
                FrontAero >= Constants::HudCornerWarnThreshold
                || RearAero >= Constants::HudCornerWarnThreshold
                || CornerSusp[0] >= Constants::HudCornerWarnThreshold
                || CornerSusp[1] >= Constants::HudCornerWarnThreshold
                || CornerSusp[2] >= Constants::HudCornerWarnThreshold
                || CornerSusp[3] >= Constants::HudCornerWarnThreshold);
        }

        void ClearDamage() noexcept
        {
            bRecovering = 0;
            FrontAero = 0.0;
            RearAero = 0.0;
            for (int32 I = 0; I < 4; ++I) CornerSusp[I] = 0.0;
            for (int32 Z = 0; Z < Constants::ZoneCount; ++Z)
            {
                LastHitTimeS[Z] = Constants::UninitializedHitTimeS;
                PeakRawInWindow[Z] = 0.0;
            }
            TimeSinceLastAnyHitS = 0.0;
        }

        void Reset(EDamageMode InMode = EDamageMode::Off) noexcept
        {
            Mode = static_cast<uint8>(InMode);
            SimTimeS = 0.0;
            ClearDamage();
        }

        void SetMode(EDamageMode NewMode) noexcept
        {
            const uint8 NewByte = static_cast<uint8>(NewMode);
            if (Mode == NewByte) return;
            Mode = NewByte;
            if (NewMode == EDamageMode::Off)
            {
                ClearDamage();
                return;
            }
            const double Cap = ModeCap();
            FrontAero = FMath::Clamp(FrontAero, 0.0, Cap);
            RearAero = FMath::Clamp(RearAero, 0.0, Cap);
            for (int32 I = 0; I < 4; ++I)
            {
                CornerSusp[I] = FMath::Clamp(CornerSusp[I], 0.0, Cap);
            }
            if (NewMode != EDamageMode::Light)
            {
                bRecovering = 0;
            }
        }

        // Physical multipliers (guaranteed exact 1.0 / 0.0 when Mode == Off or undamaged):
        double FrontDownforceScale() const noexcept
        {
            if (!IsEnabled() || FrontAero <= Constants::MinDamageActiveEps) return 1.0;
            return 1.0 - Constants::FrontDownforceLossMax * FMath::Clamp(FrontAero, 0.0, 1.0);
        }

        double RearDownforceScale() const noexcept
        {
            if (!IsEnabled() || RearAero <= Constants::MinDamageActiveEps) return 1.0;
            return 1.0 - Constants::RearDownforceLossMax * FMath::Clamp(RearAero, 0.0, 1.0);
        }

        double AeroDragScale() const noexcept
        {
            if (!IsEnabled() || (FrontAero <= Constants::MinDamageActiveEps && RearAero <= Constants::MinDamageActiveEps))
                return 1.0;
            return 1.0
                + Constants::FrontDragIncreaseMax * FMath::Clamp(FrontAero, 0.0, 1.0)
                + Constants::RearDragIncreaseMax * FMath::Clamp(RearAero, 0.0, 1.0);
        }

        double CornerDamperScale(int32 Corner) const noexcept
        {
            if (!IsEnabled()) return 1.0;
            const double D = CornerSusp[FMath::Clamp(Corner, 0, 3)];
            if (D <= Constants::MinDamageActiveEps) return 1.0;
            return 1.0 - Constants::CornerDamperLossMax * FMath::Clamp(D, 0.0, 1.0);
        }

        double CornerRollingScale(int32 Corner) const noexcept
        {
            if (!IsEnabled()) return 1.0;
            const double D = CornerSusp[FMath::Clamp(Corner, 0, 3)];
            if (D <= Constants::MinDamageActiveEps) return 1.0;
            return 1.0 + Constants::CornerRollingIncreaseMax * FMath::Clamp(D, 0.0, 1.0);
        }

        double SteerBiasDeg() const noexcept
        {
            if (!IsEnabled()) return 0.0;
            const double Diff = CornerSusp[1] - CornerSusp[0]; // FR - FL (+ = pulls right)
            if (FMath::Abs(Diff) <= Constants::MinDamageActiveEps) return 0.0;
            const double MaxDeg = Constants::MaxSteerBiasDeg * ModeCap();
            return FMath::Clamp(Diff * Constants::MaxSteerBiasDeg, -MaxDeg, MaxDeg);
        }

        double SteerBiasRad() const noexcept
        {
            return FMath::DegreesToRadians(SteerBiasDeg());
        }

        double SteerTorqueBiasNm(double SpeedMps = Constants::SteerTorqueSpeedFullMps) const noexcept
        {
            if (!IsEnabled()) return 0.0;
            const double Diff = CornerSusp[1] - CornerSusp[0];
            if (FMath::Abs(Diff) <= Constants::MinDamageActiveEps) return 0.0;
            const double SafeV = FMath::IsFinite(SpeedMps) ? FMath::Abs(SpeedMps) : 0.0;
            const double Gate = FMath::SmoothStep(
                Constants::SteerTorqueSpeedOnsetMps, Constants::SteerTorqueSpeedFullMps, SafeV);
            if (Gate <= 0.0) return 0.0;
            const double MaxNm = Constants::MaxSteerTorqueBiasNm * ModeCap();
            return FMath::Clamp(Diff * Constants::MaxSteerTorqueBiasNm, -MaxNm, MaxNm) * Gate;
        }
    };

    static_assert(std::is_trivially_copyable_v<FState>,
        "TourDamage::FState must remain trivially copyable POD for lock-free PT/GT transport.");

    inline double MaterialAbsorptionCoeff(uint8 MaterialByte) noexcept
    {
        switch (static_cast<TourCollisionModel::ECollisionSurface>(MaterialByte))
        {
        case TourCollisionModel::ECollisionSurface::TyreBarrier:  return Constants::MatCoeffTyreBarrier;
        case TourCollisionModel::ECollisionSurface::CarChassis:   return Constants::MatCoeffCarChassis;
        case TourCollisionModel::ECollisionSurface::ArmcoBarrier: return Constants::MatCoeffArmcoBarrier;
        case TourCollisionModel::ECollisionSurface::ConcreteWall: return Constants::MatCoeffConcreteWall;
        default:                                                  return Constants::MatCoeffDefault;
        }
    }

    inline double ComputeRawSeverity(const FTourCollisionEvent& Ev) noexcept
    {
        if (!Ev.bValid) return 0.0;
        const double DvMag = (FMath::IsFinite(Ev.LocalDeltaVMps.X) && FMath::IsFinite(Ev.LocalDeltaVMps.Y)
            && FMath::IsFinite(Ev.LocalDeltaVMps.Z))
            ? Ev.LocalDeltaVMps.Size() : 0.0;
        const double ClosingVn = (FMath::IsFinite(Ev.ClosingVnMps) && Ev.ClosingVnMps > 0.0)
            ? Ev.ClosingVnMps : 0.0;
        const double VEff = FMath::Max(DvMag, Constants::ClosingVnWeight * ClosingVn);
        if (VEff <= Constants::VOnsetMps) return 0.0;
        const double U = FMath::SmoothStep(Constants::VOnsetMps, Constants::VFullMps, VEff);
        if (U <= 0.0) return 0.0;
        return MaterialAbsorptionCoeff(Ev.Material) * FMath::Pow(U, Constants::SeverityExponent);
    }

    // Pure PT-safe collision damage accumulator with 0.20 s per-zone peak-latch debounce.
    // Returns true if any zone damage increased.
    inline bool AccumulateCollision(FState& State, const FTourCollisionEvent& Ev,
        const FConfig& Cfg, double SimTimeS) noexcept
    {
        if (!State.IsEnabled() || !Ev.bValid) return false;
        const double RawTotal = ComputeRawSeverity(Ev);
        if (RawTotal <= Constants::MinDamageActiveEps) return false;

        const double SafeTimeS = FMath::IsFinite(SimTimeS) ? SimTimeS : State.SimTimeS;
        const double HalfLen = FMath::Max(Constants::MinHalfLengthM,
            FMath::IsFinite(Cfg.HalfLengthM) ? Cfg.HalfLengthM : Constants::DefaultHalfLengthM);
        const double HalfWid = FMath::Max(Constants::MinHalfWidthM,
            FMath::IsFinite(Cfg.HalfWidthM) ? Cfg.HalfWidthM : Constants::DefaultHalfWidthM);

        const double PtX = FMath::IsFinite(Ev.LocalPointM.X) ? Ev.LocalPointM.X : 0.0;
        const double PtY = FMath::IsFinite(Ev.LocalPointM.Y) ? Ev.LocalPointM.Y : 0.0;
        const double XNorm = FMath::Clamp(PtX / HalfLen, -1.0, 1.0);
        const double YNorm = FMath::Clamp(PtY / HalfWid, -1.0, 1.0);

        const double DvX = FMath::IsFinite(Ev.LocalDeltaVMps.X) ? Ev.LocalDeltaVMps.X : 0.0;
        const double DvY = FMath::IsFinite(Ev.LocalDeltaVMps.Y) ? Ev.LocalDeltaVMps.Y : 0.0;
        const double DvMag = FMath::IsFinite(Ev.LocalDeltaVMps.Z) ? Ev.LocalDeltaVMps.Size() : FMath::Sqrt(DvX * DvX + DvY * DvY);

        double ZoneWeight[Constants::ZoneCount] = {};

        // 1. Front aero (nose/splitter impact).
        const bool bFrontHit = (XNorm > Constants::FrontRearXNormThreshold)
            || (DvMag > 1.0e-3 && (-DvX) > Constants::FrontRearDvAxisRatio * DvMag);
        if (bFrontHit)
        {
            ZoneWeight[Constants::ZoneFrontAero] = 1.0;
            if (YNorm < -Constants::SideBiasYDeadband)
            {
                ZoneWeight[Constants::ZoneCornerFL] = FMath::Max(
                    ZoneWeight[Constants::ZoneCornerFL], Constants::FrontHitCornerSpillWeight);
            }
            else if (YNorm > Constants::SideBiasYDeadband)
            {
                ZoneWeight[Constants::ZoneCornerFR] = FMath::Max(
                    ZoneWeight[Constants::ZoneCornerFR], Constants::FrontHitCornerSpillWeight);
            }
            else
            {
                ZoneWeight[Constants::ZoneCornerFL] = FMath::Max(
                    ZoneWeight[Constants::ZoneCornerFL], Constants::FrontHitCornerSpillWeight);
                ZoneWeight[Constants::ZoneCornerFR] = FMath::Max(
                    ZoneWeight[Constants::ZoneCornerFR], Constants::FrontHitCornerSpillWeight);
            }
        }

        // 2. Rear aero (rear diffuser/wing impact).
        const bool bRearHit = (XNorm < -Constants::FrontRearXNormThreshold)
            || (DvMag > 1.0e-3 && DvX > Constants::FrontRearDvAxisRatio * DvMag);
        if (bRearHit)
        {
            ZoneWeight[Constants::ZoneRearAero] = 1.0;
        }

        // 3. Corner suspension (side impact mapped to quadrant).
        const bool bSideHit = (FMath::Abs(YNorm) > Constants::SideYNormThreshold)
            || (FMath::Abs(DvY) > Constants::SideLateralDvThresholdMps);
        if (bSideHit)
        {
            bool bRight = false;
            if (YNorm > Constants::SideSelectYDeadband)       bRight = true;
            else if (YNorm < -Constants::SideSelectYDeadband) bRight = false;
            else                                              bRight = (DvY < 0.0);

            const int32 FrontIdx = bRight ? Constants::ZoneCornerFR : Constants::ZoneCornerFL;
            const int32 RearIdx  = bRight ? Constants::ZoneCornerRR : Constants::ZoneCornerRL;
            if (XNorm >= Constants::MidSideXBand)
            {
                ZoneWeight[FrontIdx] = FMath::Max(ZoneWeight[FrontIdx], 1.0);
            }
            else if (XNorm <= -Constants::MidSideXBand)
            {
                ZoneWeight[RearIdx] = FMath::Max(ZoneWeight[RearIdx], 1.0);
            }
            else
            {
                ZoneWeight[FrontIdx] = FMath::Max(ZoneWeight[FrontIdx], Constants::MidSideCornerWeight);
                ZoneWeight[RearIdx]  = FMath::Max(ZoneWeight[RearIdx], Constants::MidSideCornerWeight);
            }
        }

        // Fallback for unusual impact vectors exceeding VOnset.
        double SumW = 0.0;
        for (int32 Z = 0; Z < Constants::ZoneCount; ++Z) SumW += ZoneWeight[Z];
        if (SumW <= 0.0)
        {
            ZoneWeight[(XNorm >= 0.0) ? Constants::ZoneFrontAero : Constants::ZoneRearAero] =
                Constants::FallbackAeroWeight;
        }

        const double Cap = State.ModeCap();
        double* ZoneSlot[Constants::ZoneCount] = {
            &State.FrontAero, &State.RearAero,
            &State.CornerSusp[0], &State.CornerSusp[1], &State.CornerSusp[2], &State.CornerSusp[3]
        };

        bool bAnyIncreased = false;
        for (int32 Z = 0; Z < Constants::ZoneCount; ++Z)
        {
            if (ZoneWeight[Z] <= 0.0) continue;
            const double ZoneRaw = RawTotal * ZoneWeight[Z] * Cap;
            if (ZoneRaw <= Constants::MinDamageActiveEps) continue;

            double Delta = 0.0;
            const double Elapsed = SafeTimeS - State.LastHitTimeS[Z];
            if (Elapsed >= 0.0 && Elapsed < Constants::DebounceWindowS)
            {
                if (ZoneRaw > State.PeakRawInWindow[Z])
                {
                    Delta = ZoneRaw - State.PeakRawInWindow[Z];
                    State.PeakRawInWindow[Z] = ZoneRaw;
                }
            }
            else
            {
                Delta = ZoneRaw;
                State.LastHitTimeS[Z] = SafeTimeS;
                State.PeakRawInWindow[Z] = ZoneRaw;
            }

            if (Delta > 0.0)
            {
                const double Prev = *ZoneSlot[Z];
                const double Next = FMath::Clamp(Prev + Delta, 0.0, Cap);
                *ZoneSlot[Z] = Next;
                if (Next > Prev) bAnyIncreased = true;
            }
        }

        // Any super-threshold impact resets the Light auto-repair quiet timer.
        State.TimeSinceLastAnyHitS = 0.0;
        State.bRecovering = 0;
        return bAnyIncreased;
    }

    // Advances damage clock & Light-mode linear auto-repair (exact 0-ops when Mode == Off).
    inline void StepRecovery(FState& State, double DtS) noexcept
    {
        if (!State.IsEnabled() || !FMath::IsFinite(DtS) || !(DtS > 0.0)) return;
        State.SimTimeS += DtS;

        if (State.GetMode() != EDamageMode::Light)
        {
            State.bRecovering = 0;
            return;
        }
        if (!State.HasAnyDamage())
        {
            State.bRecovering = 0;
            State.TimeSinceLastAnyHitS = 0.0;
            return;
        }

        State.TimeSinceLastAnyHitS += DtS;
        if (State.TimeSinceLastAnyHitS < Constants::LightRecoveryDelayS)
        {
            State.bRecovering = 0;
            return;
        }

        const double DecayStep = (Constants::LightDamageCap / Constants::LightRecoveryDurationS) * DtS;
        State.FrontAero = FMath::Max(0.0, State.FrontAero - DecayStep);
        State.RearAero  = FMath::Max(0.0, State.RearAero - DecayStep);
        for (int32 I = 0; I < 4; ++I)
        {
            State.CornerSusp[I] = FMath::Max(0.0, State.CornerSusp[I] - DecayStep);
        }
        State.bRecovering = State.HasAnyDamage() ? 1 : 0;
    }
}
