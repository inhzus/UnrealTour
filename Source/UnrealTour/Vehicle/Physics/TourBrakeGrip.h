#pragma once
#include "CoreMinimal.h"
#include "TourSurfaceTable.h"
#include "TourTire.h"
#include "TourWetPhysics.h"
#include <type_traits>

// Tire compound table and traction-envelope coordination for the braking overhaul.
//
// Physics 1.1 Pillar B: All 6 tire compounds are defined in one constexpr POD table
// (CompoundTable[CompoundCount]) with SI provenance, delegating base road surface
// friction and rolling resistance to TourSurfaceTable SSOT. The GT3 race compound
// raises dry braking/cornering grip (mu 1.44, lower load sensitivity) for SU7 Ultra
// active mode while the launch envelope keeps forward drive on the calibrated
// 0-400 m road-tyre curve (0-100 2.388 s, 400 m 9.245 s, top speed 361.8 km/h).
namespace TourBrakeGrip
{
    enum class ECompoundId : uint8
    {
        RoadPS4S        = 0,
        RaceSlickGT3    = 1,
        PirelliDheGT3   = 2,
        PirelliWhbGT3   = 3,
        WetIntermediate = 4,
        EnduranceSlick  = 5
    };
    inline constexpr int32 CompoundCount = 6;

    namespace Constants
    {
        // [Real] Standard gravity & ISA sea-level dry air density (SI).
        inline constexpr double StandardGravityMps2 = 9.81;        // m/s^2
        inline constexpr double AirDensityKgPerM3 = 1.225;         // kg/m^3
        // [Real] SU7 Ultra reference vehicle mass, wheelbase, CG height & static axle balance (SI).
        inline constexpr double ReferenceMassKg = 2435.0;          // kg
        inline constexpr double ReferenceWheelbaseM = 3.0;         // m
        inline constexpr double ReferenceCgHeightM = 0.45;         // m
        inline constexpr double ReferenceStaticFrontShare = 0.40;  // dimensionless
        inline constexpr double ReferenceStaticRearShare = 0.60;   // dimensionless
        inline constexpr double ReferenceAeroClA = 0.48;           // m^2
        inline constexpr double ReferenceAeroCdA = 0.72;           // m^2
        inline constexpr double ReferenceAeroFrontShare = 0.44;    // dimensionless
        // [Real/Calibrated] SU7 Ultra active-mode RaceSlickGT3 dry-grip scale relative to RoadPS4S (1.44 / 1.22).
        inline constexpr double RaceSlickDryMu = 1.44;             // dimensionless
        inline constexpr double RaceSlickScale = RaceSlickDryMu / TourSurfaceTable::Constants::ReferenceDryMu;
        // [Real] Default RoadPS4S load-sensitivity & slip parameters.
        inline constexpr double DefaultLoadRefN = 6000.0;          // N
        inline constexpr double DefaultLoadSlope = 0.08;           // dimensionless
        inline constexpr double DefaultLoadClampMin = 0.72;        // dimensionless
        inline constexpr double DefaultLoadClampMax = 1.10;        // dimensionless
        inline constexpr double DefaultPeakSlipRatio = 0.10;       // dimensionless
        inline constexpr double DefaultRelaxLongM = 0.03;          // m
        inline constexpr double DefaultRelaxLatM = 0.26;           // m
        // [Tuned] Launch traction envelope defaults (SU7 Ultra 0-400 m calibration).
        inline constexpr double LaunchLowSpeedScale = 0.84;        // dimensionless
        inline constexpr double LaunchTractionGain = 1.02;         // dimensionless
        inline constexpr double LaunchBlendStartMps = 27.0;        // m/s
        inline constexpr double LaunchBlendEndMps = 36.0;          // m/s
        inline constexpr double LaunchFallbackStartMps = 42.0;     // m/s, non-finite fallback
        inline constexpr double LaunchFallbackEndMps = 64.0;       // m/s, non-finite fallback
        inline constexpr double LaunchMinLowScale = 0.30;          // dimensionless
        inline constexpr double LaunchMinOutputScale = 0.20;       // dimensionless
        // [Tuned] ApplyCompound & physics helper safety bounds (SI).
        inline constexpr double MinSurfaceDryMu = 0.10;            // dimensionless
        inline constexpr double MinSurfaceOffroadMu = 0.05;        // dimensionless
        inline constexpr double MinRollingCrr = 0.005;             // dimensionless
        inline constexpr double MinLoadRefN = 500.0;               // N
        inline constexpr double MinLoadClampMin = 0.20;            // dimensionless
        inline constexpr double MinLoadClampMax = 0.50;            // dimensionless
        inline constexpr double MaxLoadClampMax = 1.50;            // dimensionless
        inline constexpr double MinPeakSlipRatio = 0.02;           // dimensionless
        inline constexpr double MinWheelbaseM = 0.50;              // m
        inline constexpr double MinCgHeightM = 0.05;               // m
        inline constexpr double MaxCgHeightM = 1.50;               // m
        inline constexpr double MinEvalMu = 0.05;                  // dimensionless
        inline constexpr double MinMaxDecelGripFactor = 0.30;      // dimensionless
        inline constexpr double MaxMaxDecelGripFactor = 1.20;      // dimensionless
        inline constexpr double MinConstantDecelG = 0.05;          // g
        inline constexpr double MinStopMassKg = 100.0;             // kg
        inline constexpr double MinStopEndSpeedMps = 0.01;         // m/s
        inline constexpr double MinAeroShare = 0.20;               // dimensionless
        inline constexpr double MaxAeroShare = 0.80;               // dimensionless
        inline constexpr double StopIntegrateDtS = 1.0 / 120.0;    // s, 120 Hz braking integrator
        inline constexpr int32 StopIntegrateMaxSteps = 120 * 30;   // 30 s upper integration cap
        inline constexpr int32 StopFixedPointIters = 12;           // load-transfer fixed-point iterations
        inline constexpr double StopInitialDecelGuessMps2 = 10.0;  // m/s^2
    }

    struct FCompoundSpec
    {
        double DryMu = TourSurfaceTable::Constants::ReferenceDryMu;
        double WetMu = TourSurfaceTable::Constants::ReferenceWetMu;
        double KerbMu = TourSurfaceTable::Table[2].DryMu;
        double GrassMu = TourSurfaceTable::Table[3].DryMu;
        double GravelMu = TourSurfaceTable::Table[4].DryMu;
        double LoadRefN = Constants::DefaultLoadRefN;
        double LoadSlope = Constants::DefaultLoadSlope;
        double LoadClampMin = Constants::DefaultLoadClampMin;
        double LoadClampMax = Constants::DefaultLoadClampMax;
        double PeakSlipRatio = Constants::DefaultPeakSlipRatio;
        double RelaxLongM = Constants::DefaultRelaxLongM;
        double RelaxLatM = Constants::DefaultRelaxLatM;
        double RollingCrr = TourSurfaceTable::Table[0].RollingCrr;
        double BrakeMuScale = 1.0;
        double CornerMuScale = 1.0;
        // Wave 1B: Physical tread drainage geometry & full-wet compound tag (pure SI, shared with TourWetPhysics).
        TourWetPhysics::FTireWetDrainSpec WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
        bool bFullWetCompound = false;

        static constexpr const FCompoundSpec& FromId(ECompoundId Id);
        static FCompoundSpec RoadPS4S();
        static FCompoundSpec RaceSlickGT3();
        static FCompoundSpec PirelliDheGT3();
        static FCompoundSpec PirelliWhbGT3();
        static FCompoundSpec WetIntermediate();
        static FCompoundSpec EnduranceSlick();
    };
    static_assert(std::is_trivially_copyable_v<FCompoundSpec>,
        "TourBrakeGrip::FCompoundSpec must remain trivially copyable POD.");

    // Single-source constexpr POD table of all 6 tire compounds (SI units; [Real]/[Estimated]/[Tuned]).
    inline constexpr FCompoundSpec CompoundTable[CompoundCount] = {
        // 0: RoadPS4S — [Real] Michelin Pilot Sport 4S road-sport reference (TourSurfaceTable 1.22 dry baseline).
        {
            TourSurfaceTable::Table[0].DryMu,  // DryMu = 1.22
            TourSurfaceTable::Table[1].DryMu,  // WetMu = 0.92
            TourSurfaceTable::Table[2].DryMu,  // KerbMu = 1.08
            TourSurfaceTable::Table[3].DryMu,  // GrassMu = 0.50
            TourSurfaceTable::Table[4].DryMu,  // GravelMu = 0.60
            Constants::DefaultLoadRefN, Constants::DefaultLoadSlope,
            Constants::DefaultLoadClampMin, Constants::DefaultLoadClampMax,
            Constants::DefaultPeakSlipRatio, Constants::DefaultRelaxLongM, Constants::DefaultRelaxLatM,
            TourSurfaceTable::Table[0].RollingCrr, 1.0, 1.0,
            TourWetPhysics::FTireWetDrainSpec::RoadSport(), false
        },
        // 1: RaceSlickGT3 — [Tuned] SU7 Ultra active-mode compound (1.44/1.22 scaled table; preserves SU7 EV lock).
        {
            Constants::RaceSlickDryMu,                                      // DryMu = 1.44
            TourSurfaceTable::Table[1].DryMu * Constants::RaceSlickScale,   // WetMu = 0.92 * 1.44 / 1.22
            TourSurfaceTable::Table[2].DryMu * Constants::RaceSlickScale,   // KerbMu = 1.08 * 1.44 / 1.22
            TourSurfaceTable::Table[3].DryMu * Constants::RaceSlickScale,   // GrassMu = 0.50 * 1.44 / 1.22
            TourSurfaceTable::Table[4].DryMu * Constants::RaceSlickScale,   // GravelMu = 0.60 * 1.44 / 1.22
            6600.0, 0.06, 0.74, 1.08,
            0.10, 0.03, 0.24,
            TourSurfaceTable::Table[0].RollingCrr, 1.0, 1.0,
            TourWetPhysics::FTireWetDrainSpec::RoadSport(), false
        },
        // 2: PirelliDheGT3 — [Real/Estimated] Pirelli P Zero DHE FIA GT3 dry racing slick (305/645-18 F, 325/705-18 R).
        {
            1.58,  // DryMu [Real/Estimated] rubbered-in track slick peak mu
            0.78,  // WetMu [Real/Estimated] un-grooved dry slick on wet asphalt
            1.30,  // KerbMu [Real/Estimated] dry painted FIA kerb mu (~82% dry asphalt)
            0.46,  // GrassMu [Real/Estimated] treadless slick on grass verge
            0.58,  // GravelMu [Real/Estimated] treadless slick on loose gravel
            3200.0, 0.104, 0.74, 1.04,
            0.10, 0.03, 0.24,
            0.013, 1.0, 1.0,
            TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick(), false
        },
        // 3: PirelliWhbGT3 — [Real] Pirelli P Zero WHB FIA GT3 Full-Wet (32% void, 6.5 mm grooves, 2.40 mm drain).
        {
            1.26,  // DryMu [Real] ~20% below DHE due to 32% void-ratio blocks
            1.14,  // WetMu [Real] soft high-silica wet rubber on 0.5 mm wet asphalt
            1.06,  // KerbMu [Real/Estimated] dry painted kerb mu
            0.54,  // GrassMu [Real/Estimated] 6.5 mm tread blocks on grass
            0.64,  // GravelMu [Real/Estimated] 6.5 mm tread blocks on gravel
            3200.0, 0.095, 0.74, 1.04,
            0.115, 0.045, 0.34,
            0.017, 1.0, 1.0,
            TourWetPhysics::FTireWetDrainSpec::Gt3FullWet(), true
        },
        // 4: WetIntermediate — [Estimated] Grooved intermediate compound for wet-mode braking & SU7 wet preset.
        {
            1.32, 1.20, 1.18, 0.52, 0.62,
            6400.0, 0.07, 0.74, 1.08,
            0.10, 0.03, 0.24,
            TourSurfaceTable::Table[0].RollingCrr, 1.0, 1.0,
            TourWetPhysics::FTireWetDrainSpec::Gt3FullWet(), true
        },
        // 5: EnduranceSlick — [Estimated] Harder endurance slick compound between road and sprint slick.
        {
            1.38,
            TourSurfaceTable::Table[1].DryMu * Constants::RaceSlickScale,
            TourSurfaceTable::Table[2].DryMu * Constants::RaceSlickScale,
            TourSurfaceTable::Table[3].DryMu * Constants::RaceSlickScale,
            TourSurfaceTable::Table[4].DryMu * Constants::RaceSlickScale,
            6500.0, 0.065, 0.74, 1.08,
            0.10, 0.03, 0.24,
            TourSurfaceTable::Table[0].RollingCrr, 1.0, 1.0,
            TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick(), false
        }
    };

    FORCEINLINE constexpr const FCompoundSpec& FCompoundSpec::FromId(ECompoundId Id)
    {
        const int32 Raw = static_cast<int32>(Id);
        const int32 Clamped = (Raw < 0) ? 0 : ((Raw >= CompoundCount) ? (CompoundCount - 1) : Raw);
        return CompoundTable[Clamped];
    }

    struct FLaunchEnvelopeSpec
    {
        bool bEnabled = true;
        double RoadMu = TourSurfaceTable::Constants::ReferenceDryMu;
        double RoadLoadRefN = Constants::DefaultLoadRefN;
        double RoadLoadSlope = Constants::DefaultLoadSlope;
        double LowSpeedScale = Constants::LaunchLowSpeedScale;
        double TractionGain = Constants::LaunchTractionGain; // fine calibration of the launch traction cap
        double BlendStartMps = Constants::LaunchBlendStartMps;
        double BlendEndMps = Constants::LaunchBlendEndMps;
        static FLaunchEnvelopeSpec Default();
    };

    void ApplyCompound(const FCompoundSpec& Compound, TourTire::FParams& Params);
    double GripAtLoad(double LoadN, double MuSurface, double LoadRefN, double LoadSlope,
        double ClampMin = Constants::DefaultLoadClampMin, double ClampMax = Constants::DefaultLoadClampMax);
    double AxleCapacityN(const FCompoundSpec& Compound, double FrontLoadN, double RearLoadN,
        double& OutFrontN, double& OutRearN);
    double WeightTransferN(double MassKg, double DecelG, double CgHeightM, double WheelbaseM);
    double MaxDecelG(double Mu, double LoadRefN, double LoadSlope, double MassKg,
        double DownforceN, double DragN, double Crr);
    double LaunchEnvelopeScale(double SpeedMps, const FLaunchEnvelopeSpec& Spec = FLaunchEnvelopeSpec::Default());
    double EstimatedStopDistanceM(double V0Mps, double V1Mps, double Mu, double LoadRefN,
        double LoadSlope, double TotalClA, double TotalCdA, double MassKg,
        double DownforceFrontShare = Constants::ReferenceAeroFrontShare,
        double Crr = TourSurfaceTable::Table[0].RollingCrr,
        double CgHeightM = Constants::ReferenceCgHeightM);
    double RequiredDecelG(double V0Mps, double V1Mps, double DistanceM);
    double ConstantDecelDistanceM(double V0Mps, double V1Mps, double DecelG);
}
