#pragma once

#include "CoreMinimal.h"
#include "TourWetPhysics.h"
#include <type_traits>

// Physics 1.1 Pillar B — Unified Single-Source-of-Truth (SSOT) Track Surface Table.
//
// Consolidates the three previously divergent surface friction tables
// (TourTire, TourSurface, TourBrakeSurface) into one pure-SI constexpr POD table:
//   * Zero UObject / World / heap dependencies; deterministic across 30..960 Hz.
//   * Primary indices 0..6 are strictly 1:1 aligned with TourTire::ESurface and
//     TourSlip::ESurfaceKind (obeying the Rain Wave 0 ABI freeze contract):
//       0=DryAsphalt, 1=WetAsphalt, 2=Kerb, 3=Grass, 4=Gravel, 5=PavedRunoff, 6=PaintedLine.
//   * Auxiliary indices 7..9 cover braking/collision special surfaces:
//       7=StandingWater, 8=Debris, 9=Wall.
//   * Enforces the Rain Wave 1B 7-tier wet friction monotonicity across all compounds
//     (SU7-PS4S, GT3-DHE, GT3-WHB):
//       WetOffline > WetRubbered (0.87x) > WetPavedRunoff (0.86x) > WetKerb
//         > WetPaintedLine > WetGravel > WetGrass.
//   * Ready for direct zero-cost inclusion by 60 Hz AI (AI 4.4 / Rain Wave 2B) so
//     AI and 960 Hz physics have 0.000% surface-friction divergence.
namespace TourSurfaceTable
{
    enum class ETourSurfaceId : uint8
    {
        DryAsphalt    = 0,
        WetAsphalt    = 1,
        Kerb          = 2,
        Grass         = 3,
        Gravel        = 4,
        PavedRunoff   = 5,
        PaintedLine   = 6,
        StandingWater = 7,
        Debris        = 8,
        Wall          = 9
    };

    inline constexpr int32 PrimarySurfaceCount = 7;
    inline constexpr int32 TotalSurfaceCount   = 10;

    namespace Constants
    {
        // --- Reference Baseline & Relative Surface Ratios ---
        // [Real] Reference road-sport dry asphalt peak mu (calibrated to TourUltra::FSpec / PS4S).
        inline constexpr double ReferenceDryMu = 1.22; // dimensionless
        // [Real] Reference grooved road-sport wet asphalt peak mu.
        inline constexpr double ReferenceWetMu = 0.92; // dimensionless
        // [Real/Estimated] Clean non-rubbered FIA paved asphalt runoff apron friction fraction
        // relative to rubbered-in racing tarmac (~95% dry grip, 0% grass/gravel debris pickup).
        inline constexpr double PavedRunoffMuFraction = 0.95; // dimensionless
        // [Real] Paved runoff apron dry rolling resistance coefficient (slightly rougher ISO Class B).
        inline constexpr double PavedRunoffRolling = 0.014; // dimensionless
        // [Estimated] Paved runoff lateral relaxation length multiplier.
        inline constexpr double PavedRunoffRelaxScale = 1.02; // dimensionless
        // [Real/Estimated] Acrylic painted track-edge white lines & starting grid box dry friction
        // fraction relative to dry asphalt (~84% dry grip).
        inline constexpr double PaintedLineMuFraction = 0.84; // dimensionless
        // [Real] Painted line dry rolling resistance coefficient (matches smooth asphalt).
        inline constexpr double PaintedLineRolling = 0.013; // dimensionless
        // [Estimated] Painted line lateral relaxation length multiplier.
        inline constexpr double PaintedLineRelaxScale = 1.00; // dimensionless

        // --- Rain Wave 1B Wet Surface Attenuation (British Pendulum Number BPN Data) ---
        // [Real/Calibrated] Clean paved runoff wet upper bound relative to compound WetAsphalt
        // (strictly below wet rubbered racing line 0.87x).
        inline constexpr double PavedRunoffWetRelScale = 0.86; // dimensionless
        // [Real/Calibrated] Painted/ribbed FIA kerb wet friction loss (1 - 0.42 = 0.58 retention -> 0.626 in [0.62, 0.68]).
        inline constexpr double KerbWetSensitivity = 0.42; // dimensionless
        inline constexpr double KerbWetRetain = 1.0 - KerbWetSensitivity; // dimensionless (0.58)
        // [Real/Calibrated] Upper cap on wet kerb mu relative to compound WetAsphalt (keeps DHE wet kerb < runoff).
        inline constexpr double KerbWetAsphaltCapRatio = 0.72; // dimensionless
        // [Real/Calibrated] Acrylic white line wet friction loss (1 - 0.43 = 0.57 retention -> 0.584 in [0.56, 0.62]).
        inline constexpr double PaintedWetSensitivity = 0.43; // dimensionless
        inline constexpr double PaintedLineWetRetain = 1.0 - PaintedWetSensitivity; // dimensionless (0.57)
        // [Real/Calibrated] Upper cap on wet painted line mu relative to compound WetAsphalt (keeps DHE wet paint < kerb).
        inline constexpr double PaintedWetAsphaltCapRatio = 0.65; // dimensionless
        // [Real/Calibrated] Unified wet gravel friction retention (resolves legacy 0.86/0.95/0.70 3-table conflict).
        inline constexpr double GravelWetRetain = 0.86; // dimensionless
        // [Real/Calibrated] Unified wet grass friction retention (resolves legacy 0.82/0.89/0.70 3-table conflict).
        inline constexpr double GrassWetRetain = 0.82; // dimensionless
        // [Real/Estimated] Standing water puddle additional wet attenuation (below base 0.58 scale before hydroplaning).
        inline constexpr double StandingWaterWetRetain = 0.85; // dimensionless
        // [Real/Estimated] Track-edge marble/debris band wet retention.
        inline constexpr double DebrisWetRetain = 0.72; // dimensionless
        // [Real/Calibrated] Fallback proxy water-film depth (mm) when legacy callers omit WaterDepthMm.
        inline constexpr double LegacyWetFilmDepthProxyMm = 0.50; // mm

        // --- Wet Rolling Resistance Multipliers (at Wetness == 1.0) ---
        // [Real/Estimated] Water-film viscous rolling resistance increase on smooth/paved surfaces.
        inline constexpr double AsphaltWetRollingMult = 1.18; // dimensionless
        // [Real/Estimated] Wet painted-line & grass rolling resistance increase.
        inline constexpr double PaintedWetRollingMult = 1.12; // dimensionless
        // [Real/Estimated] Wet kerb rolling resistance increase.
        inline constexpr double KerbWetRollingMult = 1.08; // dimensionless
        // [Real/Estimated] Wet grass rolling resistance increase.
        inline constexpr double GrassWetRollingMult = 1.12; // dimensionless
        // [Real/Estimated] Wet gravel rolling resistance increase.
        inline constexpr double GravelWetRollingMult = 1.10; // dimensionless
        // [Real/Estimated] Standing water / debris wet rolling resistance increase.
        inline constexpr double AuxiliaryWetRollingMult = 1.15; // dimensionless

        // --- Safety Clamps & Struct Row Defaults ---
        // [Tuned] Bounds on per-wheel brake-surface combined mu multiplier.
        inline constexpr double MinBrakeSurfaceMuScale = 0.05; // dimensionless
        inline constexpr double MaxBrakeSurfaceMuScale = 1.60; // dimensionless
        // [Tuned] Epsilon guard against zero/tiny friction or blend weights.
        inline constexpr double SmallPositiveEps = 1.0e-6; // dimensionless
        // [Real/Estimated] Reference dry-asphalt FSurfaceRow defaults shared by TourSurface & TourBrakeSurface.
        inline constexpr double DefaultRollingCrr = 0.013;           // dimensionless
        inline constexpr double DefaultKerbFreqHzPerMps = 0.60;      // Hz/(m/s)
        inline constexpr double DefaultHydroplaneSpeedMps = 80.0;    // m/s
        inline constexpr double DefaultRestitution = 0.15;           // dimensionless
        inline constexpr double DefaultWallFriction = 0.40;          // dimensionless
    }

    // Complete physical & braking/collision descriptor for one surface kind (trivially copyable POD).
    struct FSurfaceRow
    {
        ETourSurfaceId Id       = ETourSurfaceId::DryAsphalt;
        const TCHAR* Name       = TEXT("dry");
        double DryMu            = Constants::ReferenceDryMu;        // dimensionless (at ReferenceDryMu = 1.22 baseline)
        double DryMuRatio       = 1.0;                              // dimensionless (DryMu / ReferenceDryMu)
        double RollingCrr       = Constants::DefaultRollingCrr;     // dimensionless, dry rolling resistance
        double WetRollingMult   = Constants::AsphaltWetRollingMult; // dimensionless, wet rolling multiplier at Wetness=1
        double RelaxScale       = 1.0;                              // dimensionless, relaxation-length multiplier
        double WetRetain        = 1.0;                              // dimensionless, wet mu retention at Wetness=1
        double WetAsphaltCapRatio = 0.0;                            // dimensionless, >0 caps wet target at WetAsphalt*ratio
        double KerbRumbleM      = 0.0;                              // m, vertical kerb rumble profile amplitude
        double KerbFreqHz       = 0.0;                              // Hz, nominal kerb rumble frequency at 30 m/s
        double KerbRumbleAmpN   = 0.0;                              // N, brake-surface vertical buzz amplitude
        double KerbFreqHzPerMps = Constants::DefaultKerbFreqHzPerMps;     // Hz/(m/s), rumble spatial pitch slope
        double HydroplaneSpeedMps = Constants::DefaultHydroplaneSpeedMps; // m/s, legacy reference hydroplaning speed
        double DebrisGainPerS   = 0.0;                              // s^-1, loose-surface dirty-tire pickup rate
        double CoolingScale     = 1.0;                              // dimensionless, brake-duct airflow cooling scale
        double LockFrictionLoss = 0.0;                              // dimensionless, locked-wheel loose-surface loss
        double FlatspotRatePerS = 0.0;                              // s^-1, locked-wheel flat-spot buildup rate
        double FlatspotRecoveryPerS = 0.0;                          // s^-1, rolling flat-spot recovery rate
        double Restitution      = Constants::DefaultRestitution;    // dimensionless, surface impact restitution
        double WallFriction     = Constants::DefaultWallFriction;   // dimensionless, tangential sliding friction
    };
    static_assert(std::is_trivially_copyable_v<FSurfaceRow>,
        "TourSurfaceTable::FSurfaceRow must remain trivially copyable POD.");

    // Single-source constexpr surface descriptor table (SI units; [Real]/[Estimated]/[Tuned]).
    inline constexpr FSurfaceRow Table[TotalSurfaceCount] = {
        // 0: DryAsphalt — [Real] rubbered-in circuit tarmac (1.22 PS4S ref; blends cleanly to WetAsphalt when wet).
        {
            ETourSurfaceId::DryAsphalt, TEXT("dry"),
            Constants::ReferenceDryMu, 1.0,
            0.013, Constants::AsphaltWetRollingMult, 1.00,
            Constants::ReferenceWetMu / Constants::ReferenceDryMu, 1.00,
            0.0, 0.0, 0.0, 0.60, 80.0,
            0.0, 1.00, 0.00, 0.00, 0.00,
            0.15, 0.40
        },
        // 1: WetAsphalt — [Real] wet circuit asphalt (0.92 PS4S ref; already wet -> WetRetain=1.0, zero double-derate).
        {
            ETourSurfaceId::WetAsphalt, TEXT("wet"),
            Constants::ReferenceWetMu, Constants::ReferenceWetMu / Constants::ReferenceDryMu,
            0.016, 1.00, 1.15,
            1.00, 0.0,
            0.0, 0.0, 0.0, 0.60, 65.0,
            0.0, 1.00, 0.00, 0.00, 0.00,
            0.15, 0.40
        },
        // 2: Kerb — [Real/Calibrated] painted/ribbed FIA concrete kerb (1.08 dry; 0.58 wet retention, 0.72 WetAsphalt cap).
        {
            ETourSurfaceId::Kerb, TEXT("kerb"),
            1.08, 1.08 / Constants::ReferenceDryMu,
            0.015, Constants::KerbWetRollingMult, 0.85,
            Constants::KerbWetRetain, Constants::KerbWetAsphaltCapRatio,
            0.022, 18.0, 380.0, 0.60, 80.0,
            0.0, 0.95, 0.00, 0.00, 0.00,
            0.15, 0.40
        },
        // 3: Grass — [Real/Calibrated] circuit grass verge (0.50 dry; unified 0.82 wet retention; loose-surface pickup).
        {
            ETourSurfaceId::Grass, TEXT("grass"),
            0.50, 0.50 / Constants::ReferenceDryMu,
            0.045, Constants::GrassWetRollingMult, 1.35,
            Constants::GrassWetRetain, 0.0,
            0.0, 0.0, 0.0, 0.55, 80.0,
            0.50, 0.60, 0.10, 0.08, 0.010,
            0.05, 0.50
        },
        // 4: Gravel — [Real/Calibrated] FIA loose gravel trap (0.60 dry; unified 0.86 wet retention; dirty-tire pickup).
        {
            ETourSurfaceId::Gravel, TEXT("gravel"),
            0.60, 0.60 / Constants::ReferenceDryMu,
            0.060, Constants::GravelWetRollingMult, 1.50,
            Constants::GravelWetRetain, 0.0,
            0.0, 0.0, 0.0, 0.55, 80.0,
            0.55, 0.55, 0.08, 0.10, 0.015,
            0.05, 0.55
        },
        // 5: PavedRunoff — [Real/Estimated] clean non-rubbered FIA paved runoff (0.95x dry; 0.86x WetAsphalt; 0% debris).
        {
            ETourSurfaceId::PavedRunoff, TEXT("paved_runoff"),
            Constants::ReferenceDryMu * Constants::PavedRunoffMuFraction, Constants::PavedRunoffMuFraction,
            Constants::PavedRunoffRolling, Constants::AsphaltWetRollingMult, Constants::PavedRunoffRelaxScale,
            Constants::PavedRunoffWetRelScale, Constants::PavedRunoffWetRelScale,
            0.0, 0.0, 0.0, 0.60, 80.0,
            0.0, 1.00, 0.00, 0.00, 0.00,
            0.15, 0.40
        },
        // 6: PaintedLine — [Real/Calibrated] acrylic white edge/grid lines (0.84x dry; 0.57 wet retention, 0.65 WetAsphalt cap).
        {
            ETourSurfaceId::PaintedLine, TEXT("painted"),
            Constants::ReferenceDryMu * Constants::PaintedLineMuFraction, Constants::PaintedLineMuFraction,
            Constants::PaintedLineRolling, Constants::PaintedWetRollingMult, Constants::PaintedLineRelaxScale,
            Constants::PaintedLineWetRetain, Constants::PaintedWetAsphaltCapRatio,
            0.0, 0.0, 0.0, 0.60, 75.0,
            0.0, 1.00, 0.00, 0.00, 0.00,
            0.15, 0.40
        },
        // 7: StandingWater — [Real/Calibrated] deep standing-water puddle (0.58x base, 0.85 wet retain; NASA hydroplaning layered on top).
        {
            ETourSurfaceId::StandingWater, TEXT("standing_water"),
            Constants::ReferenceDryMu * 0.58, 0.58,
            0.020, Constants::AuxiliaryWetRollingMult, 1.25,
            Constants::StandingWaterWetRetain, 0.0,
            0.0, 0.0, 0.0, 0.60, 55.0,
            0.0, 1.04, 0.00, 0.00, 0.00,
            0.15, 0.40
        },
        // 8: Debris — [Estimated] off-line marbles / track debris strip (0.72x base; light pickup & cooling loss).
        {
            ETourSurfaceId::Debris, TEXT("debris"),
            Constants::ReferenceDryMu * 0.72, 0.72,
            0.020, Constants::AuxiliaryWetRollingMult, 1.20,
            Constants::DebrisWetRetain, 0.0,
            0.0, 0.0, 0.0, 0.60, 70.0,
            0.02, 0.65, 0.06, 0.00, 0.020,
            0.10, 0.45
        },
        // 9: Wall — [Real/Estimated] concrete / Armco barrier contact descriptor.
        {
            ETourSurfaceId::Wall, TEXT("wall"),
            0.80, 0.80 / Constants::ReferenceDryMu,
            0.000, 1.00, 1.00,
            1.00, 0.0,
            0.0, 0.0, 0.0, 0.60, 80.0,
            0.0, 1.00, 0.00, 0.00, 0.00,
            0.20, 0.35
        }
    };

    FORCEINLINE constexpr int32 ToIndex(ETourSurfaceId Id)
    {
        const int32 Raw = static_cast<int32>(Id);
        return (Raw < 0) ? 0 : ((Raw >= TotalSurfaceCount) ? (TotalSurfaceCount - 1) : Raw);
    }

    FORCEINLINE constexpr const FSurfaceRow& GetRow(ETourSurfaceId Id)
    {
        return Table[ToIndex(Id)];
    }

    FORCEINLINE constexpr const TCHAR* Name(ETourSurfaceId Id)
    {
        return GetRow(Id).Name;
    }

    // Converts legacy SurfaceKind (0..6 or <0 fallback via bAsphaltFallback) to canonical ETourSurfaceId.
    FORCEINLINE constexpr ETourSurfaceId FromSurfaceKind(int32 SurfaceKind, bool bAsphaltFallback = true)
    {
        if (SurfaceKind < 0)
        {
            return bAsphaltFallback ? ETourSurfaceId::DryAsphalt : ETourSurfaceId::Grass;
        }
        const int32 Clamped = (SurfaceKind >= PrimarySurfaceCount) ? 0 : SurfaceKind;
        return static_cast<ETourSurfaceId>(Clamped);
    }

    // Single-source surface friction evaluation (pure SI, compound-aware when CompoundSurfaceMu != nullptr).
    // Preserves Rain Wave 1B 7-tier wet hierarchy across all compounds (PS4S, DHE, WHB) and yields
    // identical dry & wet mu across TourTire, TourSurface, TourBrakeSurface, UltraDrive, and AI.
    inline double EvaluateSurfaceMu(
        ETourSurfaceId Id,
        double Wetness,
        const double CompoundSurfaceMu[PrimarySurfaceCount] = nullptr)
    {
        const int32 Idx = ToIndex(Id);
        const FSurfaceRow& Row = Table[Idx];
        const bool bPrimary = (Idx < PrimarySurfaceCount);
        const double Base = (CompoundSurfaceMu != nullptr && bPrimary)
            ? ((CompoundSurfaceMu[Idx] > 0.0) ? CompoundSurfaceMu[Idx] : 1.0)
            : Row.DryMu;
        const double W = FMath::IsFinite(Wetness) ? FMath::Clamp(Wetness, 0.0, 1.0) : 0.0;
        if (W <= 0.0)
        {
            return Base;
        }

        const double WetAsph = (CompoundSurfaceMu != nullptr)
            ? ((CompoundSurfaceMu[static_cast<int32>(ETourSurfaceId::WetAsphalt)] > 0.0)
                ? CompoundSurfaceMu[static_cast<int32>(ETourSurfaceId::WetAsphalt)]
                : Base)
            : Table[static_cast<int32>(ETourSurfaceId::WetAsphalt)].DryMu;

        if (Id == ETourSurfaceId::DryAsphalt)
        {
            return FMath::Lerp(Base, WetAsph, W);
        }
        if (Id == ETourSurfaceId::PavedRunoff)
        {
            const double WetTarget = FMath::Min(Base, WetAsph * Row.WetAsphaltCapRatio);
            return FMath::Lerp(Base, WetTarget, W);
        }
        if (Row.WetAsphaltCapRatio > 0.0)
        {
            const double WetTarget = FMath::Min(Base * Row.WetRetain, WetAsph * Row.WetAsphaltCapRatio);
            return FMath::Lerp(Base, WetTarget, W);
        }
        return Base * FMath::Lerp(1.0, Row.WetRetain, W);
    }

    // Single-source compound surface friction including painted-line blend and polished racing-line
    // wet rubber inversion via TourWetPhysics::RubberLineWetFactor (Rain Wave 1B + AI 4.4 / Wave 2B SSOT).
    inline double EvaluateCompoundSurfaceMu(
        ETourSurfaceId Id,
        double Wetness,
        double WaterDepthMm,
        double RubberDensity,
        double PaintFraction,
        const double CompoundSurfaceMu[PrimarySurfaceCount] = nullptr)
    {
        double Mu = EvaluateSurfaceMu(Id, Wetness, CompoundSurfaceMu);
        const double Paint = FMath::IsFinite(PaintFraction) ? FMath::Clamp(PaintFraction, 0.0, 1.0) : 0.0;
        if (Paint > Constants::SmallPositiveEps && Id != ETourSurfaceId::PaintedLine)
        {
            const double PaintMu = EvaluateSurfaceMu(ETourSurfaceId::PaintedLine, Wetness, CompoundSurfaceMu);
            Mu = FMath::Lerp(Mu, PaintMu, Paint);
        }
        const double Rubber = FMath::IsFinite(RubberDensity) ? FMath::Clamp(RubberDensity, 0.0, 1.0) : 0.0;
        if (Rubber > Constants::SmallPositiveEps
            && (Id == ETourSurfaceId::DryAsphalt || Id == ETourSurfaceId::WetAsphalt || Id == ETourSurfaceId::StandingWater))
        {
            const double SafeDepthMm = FMath::IsFinite(WaterDepthMm) ? FMath::Max(0.0, WaterDepthMm) : 0.0;
            Mu *= TourWetPhysics::RubberLineWetFactor(Rubber, SafeDepthMm);
        }
        return Mu;
    }

    // Single-source rolling resistance evaluation (pure SI, compound-aware when CompoundRolling != nullptr).
    inline double EvaluateRollingResistance(
        ETourSurfaceId Id,
        double Wetness,
        const double CompoundRolling[PrimarySurfaceCount] = nullptr)
    {
        const int32 Idx = ToIndex(Id);
        const FSurfaceRow& Row = Table[Idx];
        const bool bPrimary = (Idx < PrimarySurfaceCount);
        const double Base = (CompoundRolling != nullptr && bPrimary)
            ? FMath::Max(0.0, CompoundRolling[Idx])
            : FMath::Max(0.0, Row.RollingCrr);
        const double W = FMath::IsFinite(Wetness) ? FMath::Clamp(Wetness, 0.0, 1.0) : 0.0;
        if (W <= 0.0)
        {
            return Base;
        }
        return Base * FMath::Lerp(1.0, Row.WetRollingMult, W);
    }
}
