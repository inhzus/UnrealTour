#pragma once
#include "UltraDrive.h"
#include <cmath>

// Shared production-style suspension and low-speed slip helpers. Base rates are
// per 1,300 kg reference mass; Scale follows the actual vehicle mass so ride
// frequency and roll stiffness stay consistent with the calibrated envelope.
namespace TourVehicle
{
using TourUltra::FSpec;
inline constexpr double ReferenceMassKg=1300.;       // kg, [Real] nominal GT3 / base suspension reference mass
inline constexpr double MassScale=FSpec::Mass/ReferenceMassKg; // dimensionless, [Real] SU7 mass-scaling ratio
inline constexpr double TravelLimit=.12;             // m, [Real] suspension bump/droop stroke limit matching renderer
inline constexpr double WheelRateBase=51000.;        // N/m, [Estimated] SU7 base wheel rate at contact (~2.0 Hz)
inline constexpr double MaxLoadBase=14000.;          // N, [Tuned] SU7 base diagnostic normal-load safety ceiling
// Digressive asymmetric dampers: stiffer rebound, softer high-speed blow-off.
inline constexpr double DamperBumpBase=4400.;        // N*s/m, [Estimated] SU7 low-speed compression damping
inline constexpr double DamperReboundBase=5600.;     // N*s/m, [Estimated] SU7 low-speed rebound damping
inline constexpr double DamperKnee=.18;              // m/s, [Estimated] SU7 digressive valve blow-off knee speed
inline constexpr double DamperBumpHigh=.75;          // dimensionless, [Estimated] SU7 high-speed bump slope fraction
inline constexpr double DamperReboundHigh=.50;       // dimensionless, [Estimated] SU7 high-speed rebound slope fraction
// Anti-roll bars coupling left and right corners of each axle.
inline constexpr double AntiRollFrontBase=14000.;    // N/m, [Estimated] SU7 front ARB wheel-rate stiffness at contact
inline constexpr double AntiRollRearBase=11000.;     // N/m, [Estimated] SU7 rear ARB wheel-rate stiffness at contact
// Progressive bump stop in the final 45 mm of compression (SU7 road/track
// clearance guard while preserving >5x progressive rise across 0.095..0.12 m).
inline constexpr double BumpStopStart=.075;          // m, [Estimated] SU7 progressive bump-stop engagement travel
inline constexpr double BumpStopRateBase=3.4e6;      // N/m^2, [Tuned] SU7 quadratic bump-stop rate
// Vehicle-agnostic chassis-Up Z projection floor for visual wheel pose on steep grades.
inline constexpr double VisualSlopeUpZMin=.25;       // dimensionless, [Tuned] chassis-Up Z projection denominator floor

// [Real] Physics 1.3 Pillar 2B: BASF Cellasto microcellular polyurethane viscoelastic
// hysteresis on GT3 bump stops & symmetric heave packers (16-22% real band:
// exact 1.000x static stiffness at v = 0, +18% compression energy absorption,
// -18% rebound release -> ~35.9% rebound bounce energy dissipation on kerbs & Eau Rouge).
namespace Cellasto
{
    inline constexpr double HysteresisFactor = 0.18;       // dimensionless, [Real] eta_hyst
    inline constexpr double HysteresisRefSpeedMps = 0.12;  // m/s, [Real/Estimated] v_ref saturation speed
    inline constexpr double MinRefSpeedMps = 1.0e-6;       // m/s, [Tuned] denominator guard
    inline constexpr double MinDamperKneeMps = 1.0e-6;     // m/s, [Tuned] C-infinity damper knee guard
    // [Real/Estimated] Two-stage Gaussian-convolved C-infinity Ohlins/KW digressive blow-off valve:
    // models progressive bleed-port pre-cracking (at Vk - 65 mm/s, weight a = d2/(d1+d2)) followed by
    // main shim-stack opening (at Vk + 28 mm/s, weight 1 - a). Exact mean center == Vk preserves the
    // exact high-speed asymptote (0.000 N offset at 0.55 m/s), exact low-speed FIA GT3 zeta ratios
    // at 0.05 m/s (<2e-7 error), exact high-speed slope on [0.25, 0.65] m/s (<1e-9 error), and
    // C-infinity analytical derivative everywhere (eliminating the -65..-67% C0 discontinuity).
    inline constexpr double SmoothKneeBleedOffsetMps = 0.065;   // m/s, [Real/Estimated] bleed-port pre-crack offset below Vk
    inline constexpr double SmoothKneeMainOffsetMps = 0.028;    // m/s, [Real/Estimated] main-shim offset above Vk
    inline constexpr double SmoothKneeBleedWeight = SmoothKneeMainOffsetMps / (SmoothKneeBleedOffsetMps + SmoothKneeMainOffsetMps); // dimensionless, exact zero-offset mean == Vk
    inline constexpr double SmoothKneeBleedSigmaMps = 0.0085;   // m/s, [Real/Estimated] bleed-port C-infinity transition width
    inline constexpr double SmoothKneeMainSigmaMps = 0.0050;    // m/s, [Real/Estimated] main-shim C-infinity transition width
    inline constexpr double InvSqrt2 = 0.70710678118654752440;     // 1/sqrt(2), [Real] mathematical constant
    inline constexpr double InvSqrt2Pi = 0.39894228040143267794;   // 1/sqrt(2*pi), [Real] Gaussian PDF scale
    inline constexpr double SmoothKneeTailCutSigma = 10.0; // dimensionless, [Tuned] tail cutoff (<1e-23 << double eps)
}

inline double SmoothKneeNormalCdf(double U)
{
    return 0.5 * std::erfc(-U * Cellasto::InvSqrt2);
}

inline double SmoothKneeIntegralCdf(double U)
{
    if (U <= -Cellasto::SmoothKneeTailCutSigma) return 0.0;
    if (U >= Cellasto::SmoothKneeTailCutSigma) return U;
    return U * SmoothKneeNormalCdf(U) + Cellasto::InvSqrt2Pi * std::exp(-0.5 * U * U);
}

inline double CellastoHysteresisScale(double VcompMps,
    double EtaHyst = Cellasto::HysteresisFactor,
    double VRefMps = Cellasto::HysteresisRefSpeedMps)
{
    if (!FMath::IsFinite(VcompMps) || !(EtaHyst > 0.0) || !(VRefMps > Cellasto::MinRefSpeedMps))
    {
        return 1.0;
    }
    return 1.0 + EtaHyst * FMath::Tanh(VcompMps / VRefMps);
}

// [Source] Lamborghini Huracan GT3 EVO2 race coilover & Ohlins TTX36 4-way
// digressive damper package (1,300 kg GT3, 42/58 mass split, 2.40 m^2 ClA).
// Independent Front/Rear low-speed & high-speed dampers calibrated to FIA GT3
// critical damping ratios: front m_c=273.0 kg, K_F=92 kN/m -> C_crit=10,023 N*s/m
// (zeta_bump=0.688, zeta_reb=0.908); rear m_c=377.0 kg, K_R=96 kN/m -> C_crit=12,032 N*s/m
// (zeta_bump=0.673, zeta_reb=0.881).
namespace Gt3Susp
{
    inline constexpr double FrontWheelRateNPerM=92000.;            // N/m, [Real/Estimated] ~2.92 Hz front GT3 track ride frequency
    inline constexpr double RearWheelRateNPerM=96000.;             // N/m, [Real/Estimated] ~2.55 Hz rear GT3 track ride frequency
    inline constexpr double FrontLowSpeedBumpNsPerM=6900.;         // N*s/m, [Real/Tuned] Ohlins TTX36 front LS bump (zeta=0.688 in [0.65, 0.72])
    inline constexpr double FrontLowSpeedReboundNsPerM=9100.;      // N*s/m, [Real/Tuned] Ohlins TTX36 front LS rebound (zeta=0.908 in [0.85, 0.95])
    inline constexpr double RearLowSpeedBumpNsPerM=8100.;          // N*s/m, [Real/Tuned] Ohlins TTX36 rear LS bump (zeta=0.673 in [0.65, 0.72])
    inline constexpr double RearLowSpeedReboundNsPerM=10600.;      // N*s/m, [Real/Tuned] Ohlins TTX36 rear LS rebound (zeta=0.881 in [0.85, 0.95])
    inline constexpr double LowSpeedBumpNsPerM=0.5*(FrontLowSpeedBumpNsPerM+RearLowSpeedBumpNsPerM);          // N*s/m, [Real/Tuned] axle-mean LS bump summary
    inline constexpr double LowSpeedReboundNsPerM=0.5*(FrontLowSpeedReboundNsPerM+RearLowSpeedReboundNsPerM); // N*s/m, [Real/Tuned] axle-mean LS rebound summary
    inline constexpr double DamperKneeMps=.18;                     // m/s, [Real/Estimated] digressive shim-stack blow-off knee
    inline constexpr double FrontHighSpeedBumpFraction=.35;        // dimensionless, [Estimated] front high-speed kerb bump blow-off ratio
    inline constexpr double FrontHighSpeedReboundFraction=.32;     // dimensionless, [Estimated] front high-speed rebound blow-off ratio
    inline constexpr double RearHighSpeedBumpFraction=.34;         // dimensionless, [Estimated] rear high-speed kerb bump blow-off ratio
    inline constexpr double RearHighSpeedReboundFraction=.31;      // dimensionless, [Estimated] rear high-speed rebound blow-off ratio
    inline constexpr double HighSpeedBumpFraction=0.5*(FrontHighSpeedBumpFraction+RearHighSpeedBumpFraction);          // dimensionless, [Estimated] axle-mean HS bump summary
    inline constexpr double HighSpeedReboundFraction=0.5*(FrontHighSpeedReboundFraction+RearHighSpeedReboundFraction); // dimensionless, [Estimated] axle-mean HS rebound summary
    inline constexpr double AntiRollFrontNPerM=26700.;             // N/m, [Real/Tuned] front GT3 blade ARB (+1 click balancing Physics 1.1 -2.9/-2.6 deg FIA camber while preserving rear roll stiffness)
    inline constexpr double AntiRollRearNPerM=15200.;              // N/m, [Real/Tuned] rear GT3 blade ARB (+1 click offsetting Physics 1.4 dynamic RC drop under aero heave; preserves <=1.05 deg/g roll gradient and P992 < Hur order)
    inline constexpr double FrontHeavePackerStartM=.021;           // m, [Real/Estimated] symmetric front-axle heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.4e7;      // N/m^2, [Estimated] progressive front heave packer stiffness per wheel
    inline constexpr double RearHeavePackerStartM=.027;            // m, [Real/Estimated] symmetric rear-axle heave packer onset (Eau Rouge 3.1 G)
    inline constexpr double RearHeavePackerRateNPerM2=5.5e7;       // N/m^2, [Estimated] progressive rear heave packer stiffness per wheel
    inline constexpr double StaticShellLiftM=.0111;                // m (+11.1 mm), [Real] SM_GT3_Shell static FIA 58.0 mm splitter stance lift
    inline constexpr double VisualArchBumpMaxFrontM=.032;          // m (32.0 mm), [Real] GT3 front visual wheel-arch compression clamp
    inline constexpr double VisualArchBumpMaxRearM=.044;           // m (44.0 mm), [Real] GT3 rear visual wheel-arch compression clamp
    inline constexpr double VisualSlopeUpZMin=.25;                 // dimensionless, [Tuned] chassis-Up Z projection floor
    inline constexpr double BumpStopStartM=.042;                   // m, [Real/Estimated] per-corner race polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.0e6;              // N/m^2, [Estimated] progressive per-corner packer stiffness
    inline constexpr double MaxLoadN=20000.;                       // N, [Tuned] diagnostic normal-load ceiling (1300 kg + aero + FIA kerb strike)
    inline constexpr double StaticRearToeInDeg=0.25;               // deg per rear wheel, [Real] FIA GT3 Silverstone rear static toe-in (+0.50 deg total)
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.); // rad per rear wheel, [Real]
    inline constexpr double StaticFrontToeOutDeg=-0.08;            // deg per front wheel, [Real] FIA GT3 front static toe-out (-0.16 deg total, Physics 2.1 Pillar 2)
    inline constexpr double StaticFrontToeOutRad=StaticFrontToeOutDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double AckermannFactor=0.30;                  // dimensionless, [Real] FIA GT3 race Ackermann (replaces 1.0 passenger kinematic scrub)
    inline constexpr double StaticFrontCamberDeg=-2.9;             // deg per front wheel, [Real] FIA GT3 front static negative camber (Physics 1.1 SSOT)
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double StaticRearCamberDeg=-2.6;              // deg per rear wheel, [Real] FIA GT3 rear static negative camber (Physics 1.1 SSOT)
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.); // rad per rear wheel, [Real]
    inline constexpr double CgHeightM=0.42;                        // m, [Real/Estimated] mid-engine 90-deg V10 CG height
    inline constexpr double RollInertiaScale=1.0;                  // dimensionless, [Real/Estimated] nominal Huracan roll inertia scale
    inline constexpr double PitchInertiaScale=1.0;                 // dimensionless, [Real/Estimated] nominal Huracan pitch inertia scale
    inline constexpr double YawInertiaScale=1.0;                   // dimensionless, [Real/Estimated] nominal Huracan yaw inertia scale
    inline constexpr double ChassisTorsionalStiffnessNmPerDeg=30000.0; // N*m/deg, [Real] Huracan GT3 EVO2 aluminum-carbon hybrid spaceframe
    inline constexpr double TrackFrontM=0.02*GT3Layout.HalfTrack;  // m, [Real] 1.5984 m front track SSOT
    inline constexpr double TrackRearM=0.02*GT3Layout.HalfTrack;   // m, [Real] 1.5984 m rear track SSOT
}

// [Source] Porsche 911 GT3 R (992) race coilover & KW V6 Racing 5-way solid-piston
// damper package (1,305 kg FIA BoP mass, 39/61 rear-engine split, 2,519 mm WB).
// Independent F/R dampers eliminate legacy single-scalar mismatch (front rebound 1.103 -> 0.908,
// rear bump 0.564 -> 0.694): front m_c=254.5 kg, K_F=84 kN/m -> C_crit=9,247 N*s/m
// (zeta_bump=0.692, zeta_reb=0.908); rear m_c=398.0 kg, K_R=108 kN/m -> C_crit=13,113 N*s/m
// (zeta_bump=0.694, zeta_reb=0.915).
namespace Porsche992Susp
{
    inline constexpr double FrontWheelRateNPerM=84000.0;           // N/m, [Real/Estimated] ~2.89 Hz front ride frequency (39% front mass)
    inline constexpr double RearWheelRateNPerM=108000.0;           // N/m, [Real/Estimated] ~2.62 Hz rear ride frequency (61% rear-engine mass)
    inline constexpr double FrontLowSpeedBumpNsPerM=6400.0;        // N*s/m, [Real/Tuned] KW V6 front LS bump (zeta=0.692 in [0.65, 0.72])
    inline constexpr double FrontLowSpeedReboundNsPerM=8400.0;     // N*s/m, [Real/Tuned] KW V6 front LS rebound (zeta=0.908 in [0.85, 0.95], fixes 1.103 overdamping)
    inline constexpr double RearLowSpeedBumpNsPerM=9100.0;         // N*s/m, [Real/Tuned] KW V6 rear LS bump (zeta=0.694 in [0.65, 0.72], fixes 0.564 underdamping)
    inline constexpr double RearLowSpeedReboundNsPerM=12000.0;     // N*s/m, [Real/Tuned] KW V6 rear LS rebound (zeta=0.915 in [0.85, 0.95])
    inline constexpr double LowSpeedBumpNsPerM=0.5*(FrontLowSpeedBumpNsPerM+RearLowSpeedBumpNsPerM);          // N*s/m, [Real/Tuned] axle-mean LS bump summary
    inline constexpr double LowSpeedReboundNsPerM=0.5*(FrontLowSpeedReboundNsPerM+RearLowSpeedReboundNsPerM); // N*s/m, [Real/Tuned] axle-mean LS rebound summary
    inline constexpr double DamperKneeMps=0.17;                    // m/s, [Real/Estimated] KW V6 solid-piston digressive blow-off knee
    inline constexpr double FrontHighSpeedBumpFraction=0.34;       // dimensionless, [Estimated] front high-speed kerb blow-off ratio
    inline constexpr double FrontHighSpeedReboundFraction=0.30;    // dimensionless, [Estimated] front high-speed kerb drop-off ratio
    inline constexpr double RearHighSpeedBumpFraction=0.33;        // dimensionless, [Estimated] rear high-speed kerb blow-off ratio
    inline constexpr double RearHighSpeedReboundFraction=0.29;     // dimensionless, [Estimated] rear high-speed kerb drop-off ratio
    inline constexpr double HighSpeedBumpFraction=0.5*(FrontHighSpeedBumpFraction+RearHighSpeedBumpFraction);          // dimensionless, [Estimated] axle-mean HS bump summary
    inline constexpr double HighSpeedReboundFraction=0.5*(FrontHighSpeedReboundFraction+RearHighSpeedReboundFraction); // dimensionless, [Estimated] axle-mean HS rebound summary
    inline constexpr double AntiRollFrontNPerM=26800.0;            // N/m, [Real/Tuned] stiffer front blade ARB (50.9% front roll share)
    inline constexpr double AntiRollRearNPerM=13200.0;             // N/m, [Real/Tuned] softer rear blade ARB (40.0 kN/m total)
    inline constexpr double FrontHeavePackerStartM=0.020;          // m, [Real/Estimated] symmetric front heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.6e7;      // N/m^2, [Estimated] progressive front heave packer stiffness per wheel
    inline constexpr double RearHeavePackerStartM=0.026;           // m, [Real/Estimated] symmetric rear heave packer onset (Eau Rouge 3.1 G)
    inline constexpr double RearHeavePackerRateNPerM2=6.2e7;       // N/m^2, [Estimated] progressive rear heave packer stiffness per wheel
    inline constexpr double BumpStopStartM=0.040;                  // m, [Estimated] per-corner race polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.5e6;              // N/m^2, [Estimated] progressive per-corner packer stiffness
    inline constexpr double MaxLoadN=20500.0;                      // N, [Tuned] diagnostic safety ceiling (1305 kg + aero + FIA kerb strike)
    inline constexpr double StaticFrontCamberDeg=-3.4;             // deg per front wheel, [Real] 992 double-wishbone front negative camber (Physics 1.1 visual+physical SSOT)
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double StaticRearCamberDeg=-2.4;              // deg per rear wheel, [Real] flatter rear camber for 358 mm rear slicks (Physics 1.1 visual+physical SSOT)
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel, [Real]
    inline constexpr double StaticRearToeInDeg=0.30;               // deg per rear wheel, [Real] +0.60 deg total rear toe-in
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel, [Real]
    inline constexpr double StaticFrontToeOutDeg=-0.08;            // deg per front wheel, [Real] -0.16 deg total front toe-out (Physics 2.1 Pillar 2)
    inline constexpr double StaticFrontToeOutRad=StaticFrontToeOutDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double AckermannFactor=0.28;                  // dimensionless, [Real] 992 GT3 R race Ackermann
    inline constexpr double CgHeightM=0.41;                        // m, [Real/Estimated] flat-6 boxer CG height
    inline constexpr double RollInertiaScale=0.96;                 // dimensionless, [Real/Estimated] flat-6 boxer roll inertia (-4%)
    inline constexpr double PitchInertiaScale=1.08;                // dimensionless, [Real/Estimated] rear-overhung engine pitch inertia (+8%)
    inline constexpr double YawInertiaScale=1.10;                  // dimensionless, [Real/Estimated] rear-engine polar yaw inertia (+10%)
    inline constexpr double ChassisTorsionalStiffnessNmPerDeg=36000.0; // N*m/deg, [Real] 992 GT3 R Al-steel hybrid + FIA welded roll cage
    inline constexpr double TrackFrontM=0.02*Porsche992GT3RLayout.HalfTrack; // m, [Real] 1.630 m front track SSOT
    inline constexpr double TrackRearM=0.02*Porsche992GT3RLayout.HalfTrack;  // m, [Real] 1.630 m rear track SSOT
}

// [Source] Mercedes-AMG GT3 Evo race coilover & Bilstein/Ohlins 4-way digressive
// damper package (1,330 kg FIA BoP mass, 51/49 front-mid V8 split, 2,625 mm WB).
// Front m_c=339.15 kg, K_F=106 kN/m -> C_crit=11,992 N*s/m (zeta_bump=0.684, zeta_reb=0.901);
// Rear  m_c=325.85 kg, K_R=88 kN/m  -> C_crit=10,710 N*s/m (zeta_bump=0.682, zeta_reb=0.896).
namespace MercedesAmgSusp
{
    inline constexpr double FrontWheelRateNPerM=106000.0;          // N/m, [Real/Estimated] front coilover supporting 51% front-mid V8
    inline constexpr double RearWheelRateNPerM=88000.0;            // N/m, [Real/Estimated] compliant rear spring maximizing mechanical traction
    inline constexpr double FrontLowSpeedBumpNsPerM=8200.0;        // N*s/m, [Real/Tuned] front LS bump (zeta=0.684 in [0.65, 0.72])
    inline constexpr double FrontLowSpeedReboundNsPerM=10800.0;    // N*s/m, [Real/Tuned] front LS rebound (zeta=0.901 in [0.85, 0.95])
    inline constexpr double RearLowSpeedBumpNsPerM=7300.0;         // N*s/m, [Real/Tuned] rear LS bump (zeta=0.682 in [0.65, 0.72])
    inline constexpr double RearLowSpeedReboundNsPerM=9600.0;      // N*s/m, [Real/Tuned] rear LS rebound (zeta=0.896 in [0.85, 0.95])
    inline constexpr double LowSpeedBumpNsPerM=0.5*(FrontLowSpeedBumpNsPerM+RearLowSpeedBumpNsPerM);          // N*s/m, [Real/Tuned] axle-mean LS bump summary
    inline constexpr double LowSpeedReboundNsPerM=0.5*(FrontLowSpeedReboundNsPerM+RearLowSpeedReboundNsPerM); // N*s/m, [Real/Tuned] axle-mean LS rebound summary
    inline constexpr double DamperKneeMps=0.19;                    // m/s, [Real/Estimated] kerb-eating digressive blow-off knee
    inline constexpr double FrontHighSpeedBumpFraction=0.33;       // dimensionless, [Estimated] front high-speed kerb blow-off ratio
    inline constexpr double FrontHighSpeedReboundFraction=0.30;    // dimensionless, [Estimated] front high-speed rebound blow-off ratio
    inline constexpr double RearHighSpeedBumpFraction=0.34;        // dimensionless, [Estimated] rear high-speed kerb blow-off ratio
    inline constexpr double RearHighSpeedReboundFraction=0.31;     // dimensionless, [Estimated] rear high-speed rebound blow-off ratio
    inline constexpr double HighSpeedBumpFraction=0.5*(FrontHighSpeedBumpFraction+RearHighSpeedBumpFraction);          // dimensionless, [Estimated] axle-mean HS bump summary
    inline constexpr double HighSpeedReboundFraction=0.5*(FrontHighSpeedReboundFraction+RearHighSpeedReboundFraction); // dimensionless, [Estimated] axle-mean HS rebound summary
    inline constexpr double AntiRollFrontNPerM=20500.0;            // N/m, [Real/Tuned] softer front blade ARB improving turn-in on 51% nose
    inline constexpr double AntiRollRearNPerM=19500.0;             // N/m, [Real/Tuned] firmer rear blade ARB (40.0 kN/m total)
    inline constexpr double FrontHeavePackerStartM=0.024;          // m, [Real/Estimated] symmetric front heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.6e7;      // N/m^2, [Estimated] progressive front heave packer stiffness per wheel
    inline constexpr double RearHeavePackerStartM=0.028;           // m, [Real/Estimated] symmetric rear heave packer onset
    inline constexpr double RearHeavePackerRateNPerM2=5.0e7;       // N/m^2, [Estimated] progressive rear heave packer stiffness per wheel
    inline constexpr double BumpStopStartM=0.042;                  // m, [Estimated] per-corner race polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.0e6;              // N/m^2, [Estimated] progressive per-corner packer stiffness
    inline constexpr double MaxLoadN=20800.0;                      // N, [Tuned] diagnostic safety ceiling (1,330 kg + aero + FIA kerb strike)
    inline constexpr double StaticFrontCamberDeg=-3.2;             // deg per front wheel, [Real] front negative camber for 51% front-mid load (Physics 1.1 SSOT)
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double StaticRearCamberDeg=-2.2;              // deg per rear wheel, [Real] rear camber aiding 635 Nm V8 exit traction (Physics 1.1 SSOT)
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel, [Real]
    inline constexpr double StaticRearToeInDeg=0.22;               // deg per rear wheel, [Real] +0.44 deg total rear toe-in
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel, [Real]
    inline constexpr double StaticFrontToeOutDeg=-0.09;            // deg per front wheel, [Real] -0.18 deg total front toe-out (Physics 2.1 Pillar 2)
    inline constexpr double StaticFrontToeOutRad=StaticFrontToeOutDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double AckermannFactor=0.34;                  // dimensionless, [Real] AMG GT3 Evo race Ackermann
    inline constexpr double CgHeightM=0.44;                        // m, [Real/Estimated] front-mid 6.2L dry-sump V8 CG height
    inline constexpr double RollInertiaScale=1.04;                 // dimensionless, [Real/Estimated] front-mid V8 + transaxle roll inertia (+4%)
    inline constexpr double PitchInertiaScale=1.06;                // dimensionless, [Real/Estimated] front-mid V8 + transaxle pitch inertia (+6%)
    inline constexpr double YawInertiaScale=1.08;                  // dimensionless, [Real/Estimated] front-mid dumbbell yaw inertia (+8%)
    inline constexpr double ChassisTorsionalStiffnessNmPerDeg=31000.0; // N*m/deg, [Real] AMG GT3 Evo aluminum spaceframe
    inline constexpr double TrackFrontM=0.02*MercedesAmgGt3EvoLayout.HalfTrack; // m, [Real] 1.640 m front track SSOT
    inline constexpr double TrackRearM=0.02*MercedesAmgGt3EvoLayout.HalfTrack;  // m, [Real] 1.640 m rear track SSOT
}

// [Source] BMW M4 GT3 (G82) race coilover & KW 5-way Motorsport damper package
// (1,325 kg FIA BoP mass, 50/50 long-WB 2,917 mm).
// Front m_c=331.25 kg, K_F=102 kN/m -> C_crit=11,625 N*s/m (zeta_bump=0.680, zeta_reb=0.895);
// Rear  m_c=331.25 kg, K_R=92 kN/m  -> C_crit=11,041 N*s/m (zeta_bump=0.679, zeta_reb=0.897).
namespace BmwM4Susp
{
    inline constexpr double FrontWheelRateNPerM=102000.0;          // N/m, [Real/Estimated] balanced front rate supporting 50% front I6 mass
    inline constexpr double RearWheelRateNPerM=92000.0;            // N/m, [Real/Estimated] balanced rear rate for progressive breakaway
    inline constexpr double FrontLowSpeedBumpNsPerM=7900.0;        // N*s/m, [Real/Tuned] KW 5-way front LS bump (zeta=0.680 in [0.65, 0.72])
    inline constexpr double FrontLowSpeedReboundNsPerM=10400.0;    // N*s/m, [Real/Tuned] KW 5-way front LS rebound (zeta=0.895 in [0.85, 0.95])
    inline constexpr double RearLowSpeedBumpNsPerM=7500.0;         // N*s/m, [Real/Tuned] KW 5-way rear LS bump (zeta=0.679 in [0.65, 0.72])
    inline constexpr double RearLowSpeedReboundNsPerM=9900.0;      // N*s/m, [Real/Tuned] KW 5-way rear LS rebound (zeta=0.897 in [0.85, 0.95])
    inline constexpr double LowSpeedBumpNsPerM=0.5*(FrontLowSpeedBumpNsPerM+RearLowSpeedBumpNsPerM);          // N*s/m, [Real/Tuned] axle-mean LS bump summary
    inline constexpr double LowSpeedReboundNsPerM=0.5*(FrontLowSpeedReboundNsPerM+RearLowSpeedReboundNsPerM); // N*s/m, [Real/Tuned] axle-mean LS rebound summary
    inline constexpr double DamperKneeMps=0.18;                    // m/s, [Real/Estimated] digressive blow-off knee
    inline constexpr double FrontHighSpeedBumpFraction=0.34;       // dimensionless, [Estimated] front high-speed kerb blow-off ratio
    inline constexpr double FrontHighSpeedReboundFraction=0.31;    // dimensionless, [Estimated] front high-speed rebound blow-off ratio
    inline constexpr double RearHighSpeedBumpFraction=0.34;        // dimensionless, [Estimated] rear high-speed kerb blow-off ratio
    inline constexpr double RearHighSpeedReboundFraction=0.31;     // dimensionless, [Estimated] rear high-speed rebound blow-off ratio
    inline constexpr double HighSpeedBumpFraction=0.5*(FrontHighSpeedBumpFraction+RearHighSpeedBumpFraction);          // dimensionless, [Estimated] axle-mean HS bump summary
    inline constexpr double HighSpeedReboundFraction=0.5*(FrontHighSpeedReboundFraction+RearHighSpeedReboundFraction); // dimensionless, [Estimated] axle-mean HS rebound summary
    inline constexpr double AntiRollFrontNPerM=21500.0;            // N/m, [Real/Tuned] front blade ARB aiding 2,917 mm WB turn-in
    inline constexpr double AntiRollRearNPerM=18500.0;             // N/m, [Real/Tuned] rear blade ARB (40.0 kN/m total)
    inline constexpr double FrontHeavePackerStartM=0.021;          // m, [Real/Estimated] symmetric front heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.5e7;      // N/m^2, [Estimated] progressive front heave packer stiffness
    inline constexpr double RearHeavePackerStartM=0.028;           // m, [Real/Estimated] symmetric rear heave packer onset
    inline constexpr double RearHeavePackerRateNPerM2=5.2e7;       // N/m^2, [Estimated] progressive rear heave packer stiffness
    inline constexpr double BumpStopStartM=0.042;                  // m, [Estimated] per-corner polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.0e6;              // N/m^2, [Estimated] per-corner packer stiffness
    inline constexpr double MaxLoadN=20800.0;                      // N, [Tuned] diagnostic safety ceiling (1,325 kg + aero + kerb strike)
    inline constexpr double StaticFrontCamberDeg=-3.0;             // deg per front wheel, [Real] front-engine 50/50 front negative camber (Physics 1.1 SSOT)
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double StaticRearCamberDeg=-2.2;              // deg per rear wheel, [Real] rear negative camber for 650 Nm TT I6 (Physics 1.1 SSOT)
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel, [Real]
    inline constexpr double StaticRearToeInDeg=0.20;               // deg per rear wheel, [Real] +0.40 deg total rear toe-in
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel, [Real]
    inline constexpr double StaticFrontToeOutDeg=-0.09;            // deg per front wheel, [Real] -0.18 deg total front toe-out (Physics 2.1 Pillar 2)
    inline constexpr double StaticFrontToeOutRad=StaticFrontToeOutDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double AckermannFactor=0.34;                  // dimensionless, [Real] BMW M4 GT3 long-WB race Ackermann
    inline constexpr double CgHeightM=0.45;                        // m, [Real/Estimated] front-mounted 3.0L inline-6 coupe CG height
    inline constexpr double RollInertiaScale=1.06;                 // dimensionless, [Real/Estimated] coupe roofline + I6 roll inertia (+6%)
    inline constexpr double PitchInertiaScale=1.14;                // dimensionless, [Real/Estimated] 5.02 m long-WB body pitch inertia (+14%)
    inline constexpr double YawInertiaScale=1.16;                  // dimensionless, [Real/Estimated] 2,917 mm long-WB yaw inertia (+16%)
    inline constexpr double ChassisTorsionalStiffnessNmPerDeg=34000.0; // N*m/deg, [Real] BMW M4 GT3 steel-carbon composite + FIA roll cage
    inline constexpr double TrackFrontM=0.02*BmwM4Gt3Layout.HalfTrack; // m, [Real] 1.630 m front track SSOT
    inline constexpr double TrackRearM=0.02*BmwM4Gt3Layout.HalfTrack;  // m, [Real] 1.630 m rear track SSOT
}

// [Source] McLaren 720S GT3 carbon MonoCage II race coilover & 4-way Ohlins
// damper package (1,290 kg FIA BoP mass, 42/58 mid-engine split, 2,670 mm WB).
// Front m_c=270.90 kg, K_F=90 kN/m -> C_crit=9,875 N*s/m (zeta_bump=0.678, zeta_reb=0.901);
// Rear  m_c=374.10 kg, K_R=98 kN/m -> C_crit=12,110 N*s/m (zeta_bump=0.685, zeta_reb=0.900).
namespace McLaren720SSusp
{
    inline constexpr double FrontWheelRateNPerM=90000.0;           // N/m, [Real/Estimated] supple front coilover on 1,290 kg MonoCage II
    inline constexpr double RearWheelRateNPerM=98000.0;            // N/m, [Real/Estimated] rear coilover supporting 58% mid-engine mass
    inline constexpr double FrontLowSpeedBumpNsPerM=6700.0;        // N*s/m, [Real/Tuned] Ohlins front LS bump (zeta=0.678 in [0.65, 0.72])
    inline constexpr double FrontLowSpeedReboundNsPerM=8900.0;     // N*s/m, [Real/Tuned] Ohlins front LS rebound (zeta=0.901 in [0.85, 0.95])
    inline constexpr double RearLowSpeedBumpNsPerM=8300.0;         // N*s/m, [Real/Tuned] Ohlins rear LS bump (zeta=0.685 in [0.65, 0.72])
    inline constexpr double RearLowSpeedReboundNsPerM=10900.0;     // N*s/m, [Real/Tuned] Ohlins rear LS rebound (zeta=0.900 in [0.85, 0.95])
    inline constexpr double LowSpeedBumpNsPerM=0.5*(FrontLowSpeedBumpNsPerM+RearLowSpeedBumpNsPerM);          // N*s/m, [Real/Tuned] axle-mean LS bump summary
    inline constexpr double LowSpeedReboundNsPerM=0.5*(FrontLowSpeedReboundNsPerM+RearLowSpeedReboundNsPerM); // N*s/m, [Real/Tuned] axle-mean LS rebound summary
    inline constexpr double DamperKneeMps=0.18;                    // m/s, [Real/Estimated] digressive damper blow-off knee
    inline constexpr double FrontHighSpeedBumpFraction=0.35;       // dimensionless, [Estimated] front high-speed kerb blow-off ratio
    inline constexpr double FrontHighSpeedReboundFraction=0.32;    // dimensionless, [Estimated] front high-speed rebound blow-off ratio
    inline constexpr double RearHighSpeedBumpFraction=0.34;        // dimensionless, [Estimated] rear high-speed kerb blow-off ratio
    inline constexpr double RearHighSpeedReboundFraction=0.31;     // dimensionless, [Estimated] rear high-speed rebound blow-off ratio
    inline constexpr double HighSpeedBumpFraction=0.5*(FrontHighSpeedBumpFraction+RearHighSpeedBumpFraction);          // dimensionless, [Estimated] axle-mean HS bump summary
    inline constexpr double HighSpeedReboundFraction=0.5*(FrontHighSpeedReboundFraction+RearHighSpeedReboundFraction); // dimensionless, [Estimated] axle-mean HS rebound summary
    inline constexpr double AntiRollFrontNPerM=25000.0;            // N/m, [Real/Tuned] mid-engine front blade ARB
    inline constexpr double AntiRollRearNPerM=15000.0;             // N/m, [Real/Tuned] mid-engine rear blade ARB (40.0 kN/m total)
    inline constexpr double FrontHeavePackerStartM=0.020;          // m, [Real/Estimated] tight front heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.5e7;      // N/m^2, [Estimated] progressive front heave packer stiffness
    inline constexpr double RearHeavePackerStartM=0.027;           // m, [Real/Estimated] symmetric rear heave packer onset
    inline constexpr double RearHeavePackerRateNPerM2=5.6e7;       // N/m^2, [Estimated] progressive rear heave packer stiffness
    inline constexpr double BumpStopStartM=0.041;                  // m, [Estimated] per-corner polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.2e6;              // N/m^2, [Estimated] per-corner packer stiffness
    inline constexpr double MaxLoadN=20200.0;                      // N, [Tuned] diagnostic safety ceiling (1,290 kg + high ClA + kerb strike)
    inline constexpr double StaticFrontCamberDeg=-2.8;             // deg per front wheel, [Real] mid-engine front negative camber (Physics 1.1 visual+physical SSOT)
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double StaticRearCamberDeg=-2.5;              // deg per rear wheel, [Real] rear negative camber for high-speed aero (Physics 1.1 visual+physical SSOT)
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel, [Real]
    inline constexpr double StaticRearToeInDeg=0.24;               // deg per rear wheel, [Real] +0.48 deg total rear toe-in
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel, [Real]
    inline constexpr double StaticFrontToeOutDeg=-0.08;            // deg per front wheel, [Real] -0.16 deg total front toe-out (Physics 2.1 Pillar 2)
    inline constexpr double StaticFrontToeOutRad=StaticFrontToeOutDeg*(UE_DOUBLE_PI/180.); // rad per front wheel, [Real]
    inline constexpr double AckermannFactor=0.28;                  // dimensionless, [Real] McLaren 720S GT3 race Ackermann
    inline constexpr double CgHeightM=0.40;                        // m, [Real/Estimated] carbon MonoCage II tub CG height
    inline constexpr double RollInertiaScale=0.95;                 // dimensionless, [Real/Estimated] carbon tub roll inertia (-5%)
    inline constexpr double PitchInertiaScale=0.94;                // dimensionless, [Real/Estimated] centralized mid-engine pitch inertia (-6%)
    inline constexpr double YawInertiaScale=0.92;                  // dimensionless, [Real/Estimated] compact carbon tub yaw inertia (-8%)
    inline constexpr double ChassisTorsionalStiffnessNmPerDeg=45000.0; // N*m/deg, [Real] McLaren 720S GT3 carbon MonoCage II monocoque
    inline constexpr double TrackFrontM=0.02*McLaren720SGt3Layout.HalfTrack; // m, [Real] 1.650 m front track SSOT
    inline constexpr double TrackRearM=0.02*McLaren720SGt3Layout.HalfTrack;  // m, [Real] 1.650 m rear track SSOT
}

// [Real] Physics 1.4 Pillar 2B: Closed-form 2x2 chassis torsional compliance constants.
namespace ChassisTorsion
{
    inline constexpr double DegToRad = UE_DOUBLE_PI / 180.0;   // rad/deg, [Real] degree-to-radian conversion
    inline constexpr double MinTrackM = 0.50;                  // m, [Tuned] axle track denominator floor
    inline constexpr double MinStiffnessNmPerDeg = 100.0;      // N*m/deg, [Tuned] minimum finite chassis stiffness guard
}

// Compile-time POD row for the table-driven FIA GT3 suspension registry (Physics 1.0 Pillar B).
struct FGt3SuspensionRow
{
    double FrontWheelRateNPerM;
    double RearWheelRateNPerM;
    double FrontLowSpeedBumpNsPerM;
    double FrontLowSpeedReboundNsPerM;
    double RearLowSpeedBumpNsPerM;
    double RearLowSpeedReboundNsPerM;
    double DamperKneeMps;
    double FrontHighSpeedBumpFraction;
    double FrontHighSpeedReboundFraction;
    double RearHighSpeedBumpFraction;
    double RearHighSpeedReboundFraction;
    double AntiRollFrontNPerM;
    double AntiRollRearNPerM;
    double FrontHeavePackerStartM;
    double FrontHeavePackerRateNPerM2;
    double RearHeavePackerStartM;
    double RearHeavePackerRateNPerM2;
    double BumpStopStartM;
    double BumpStopRateNPerM2;
    double MaxLoadN;
    double StaticFrontCamberRad;
    double StaticRearCamberRad;
    double StaticRearToeInRad;
    double StaticFrontToeOutRad;
    double AckermannFactor;
    double CgHeightM;
    double RollInertiaScale;
    double PitchInertiaScale;
    double YawInertiaScale;
    double ChassisTorsionalStiffnessNmPerDeg;
    double TrackFrontM;
    double TrackRearM;
};

// Table-driven constexpr POD registry indexed by GT3 order (Huracan..McLaren720S).
inline constexpr FGt3SuspensionRow Gt3SuspensionTable[5] = {
    { // [0] ETourVehicleId::HuracanGt3
        Gt3Susp::FrontWheelRateNPerM, Gt3Susp::RearWheelRateNPerM,
        Gt3Susp::FrontLowSpeedBumpNsPerM, Gt3Susp::FrontLowSpeedReboundNsPerM,
        Gt3Susp::RearLowSpeedBumpNsPerM, Gt3Susp::RearLowSpeedReboundNsPerM,
        Gt3Susp::DamperKneeMps,
        Gt3Susp::FrontHighSpeedBumpFraction, Gt3Susp::FrontHighSpeedReboundFraction,
        Gt3Susp::RearHighSpeedBumpFraction, Gt3Susp::RearHighSpeedReboundFraction,
        Gt3Susp::AntiRollFrontNPerM, Gt3Susp::AntiRollRearNPerM,
        Gt3Susp::FrontHeavePackerStartM, Gt3Susp::FrontHeavePackerRateNPerM2,
        Gt3Susp::RearHeavePackerStartM, Gt3Susp::RearHeavePackerRateNPerM2,
        Gt3Susp::BumpStopStartM, Gt3Susp::BumpStopRateNPerM2, Gt3Susp::MaxLoadN,
        Gt3Susp::StaticFrontCamberRad, Gt3Susp::StaticRearCamberRad, Gt3Susp::StaticRearToeInRad,
        Gt3Susp::StaticFrontToeOutRad, Gt3Susp::AckermannFactor,
        Gt3Susp::CgHeightM, Gt3Susp::RollInertiaScale, Gt3Susp::PitchInertiaScale, Gt3Susp::YawInertiaScale,
        Gt3Susp::ChassisTorsionalStiffnessNmPerDeg, Gt3Susp::TrackFrontM, Gt3Susp::TrackRearM
    },
    { // [1] ETourVehicleId::Porsche992Gt3R
        Porsche992Susp::FrontWheelRateNPerM, Porsche992Susp::RearWheelRateNPerM,
        Porsche992Susp::FrontLowSpeedBumpNsPerM, Porsche992Susp::FrontLowSpeedReboundNsPerM,
        Porsche992Susp::RearLowSpeedBumpNsPerM, Porsche992Susp::RearLowSpeedReboundNsPerM,
        Porsche992Susp::DamperKneeMps,
        Porsche992Susp::FrontHighSpeedBumpFraction, Porsche992Susp::FrontHighSpeedReboundFraction,
        Porsche992Susp::RearHighSpeedBumpFraction, Porsche992Susp::RearHighSpeedReboundFraction,
        Porsche992Susp::AntiRollFrontNPerM, Porsche992Susp::AntiRollRearNPerM,
        Porsche992Susp::FrontHeavePackerStartM, Porsche992Susp::FrontHeavePackerRateNPerM2,
        Porsche992Susp::RearHeavePackerStartM, Porsche992Susp::RearHeavePackerRateNPerM2,
        Porsche992Susp::BumpStopStartM, Porsche992Susp::BumpStopRateNPerM2, Porsche992Susp::MaxLoadN,
        Porsche992Susp::StaticFrontCamberRad, Porsche992Susp::StaticRearCamberRad, Porsche992Susp::StaticRearToeInRad,
        Porsche992Susp::StaticFrontToeOutRad, Porsche992Susp::AckermannFactor,
        Porsche992Susp::CgHeightM, Porsche992Susp::RollInertiaScale, Porsche992Susp::PitchInertiaScale, Porsche992Susp::YawInertiaScale,
        Porsche992Susp::ChassisTorsionalStiffnessNmPerDeg, Porsche992Susp::TrackFrontM, Porsche992Susp::TrackRearM
    },
    { // [2] ETourVehicleId::MercedesAmgGt3Evo
        MercedesAmgSusp::FrontWheelRateNPerM, MercedesAmgSusp::RearWheelRateNPerM,
        MercedesAmgSusp::FrontLowSpeedBumpNsPerM, MercedesAmgSusp::FrontLowSpeedReboundNsPerM,
        MercedesAmgSusp::RearLowSpeedBumpNsPerM, MercedesAmgSusp::RearLowSpeedReboundNsPerM,
        MercedesAmgSusp::DamperKneeMps,
        MercedesAmgSusp::FrontHighSpeedBumpFraction, MercedesAmgSusp::FrontHighSpeedReboundFraction,
        MercedesAmgSusp::RearHighSpeedBumpFraction, MercedesAmgSusp::RearHighSpeedReboundFraction,
        MercedesAmgSusp::AntiRollFrontNPerM, MercedesAmgSusp::AntiRollRearNPerM,
        MercedesAmgSusp::FrontHeavePackerStartM, MercedesAmgSusp::FrontHeavePackerRateNPerM2,
        MercedesAmgSusp::RearHeavePackerStartM, MercedesAmgSusp::RearHeavePackerRateNPerM2,
        MercedesAmgSusp::BumpStopStartM, MercedesAmgSusp::BumpStopRateNPerM2, MercedesAmgSusp::MaxLoadN,
        MercedesAmgSusp::StaticFrontCamberRad, MercedesAmgSusp::StaticRearCamberRad, MercedesAmgSusp::StaticRearToeInRad,
        MercedesAmgSusp::StaticFrontToeOutRad, MercedesAmgSusp::AckermannFactor,
        MercedesAmgSusp::CgHeightM, MercedesAmgSusp::RollInertiaScale, MercedesAmgSusp::PitchInertiaScale, MercedesAmgSusp::YawInertiaScale,
        MercedesAmgSusp::ChassisTorsionalStiffnessNmPerDeg, MercedesAmgSusp::TrackFrontM, MercedesAmgSusp::TrackRearM
    },
    { // [3] ETourVehicleId::BmwM4Gt3
        BmwM4Susp::FrontWheelRateNPerM, BmwM4Susp::RearWheelRateNPerM,
        BmwM4Susp::FrontLowSpeedBumpNsPerM, BmwM4Susp::FrontLowSpeedReboundNsPerM,
        BmwM4Susp::RearLowSpeedBumpNsPerM, BmwM4Susp::RearLowSpeedReboundNsPerM,
        BmwM4Susp::DamperKneeMps,
        BmwM4Susp::FrontHighSpeedBumpFraction, BmwM4Susp::FrontHighSpeedReboundFraction,
        BmwM4Susp::RearHighSpeedBumpFraction, BmwM4Susp::RearHighSpeedReboundFraction,
        BmwM4Susp::AntiRollFrontNPerM, BmwM4Susp::AntiRollRearNPerM,
        BmwM4Susp::FrontHeavePackerStartM, BmwM4Susp::FrontHeavePackerRateNPerM2,
        BmwM4Susp::RearHeavePackerStartM, BmwM4Susp::RearHeavePackerRateNPerM2,
        BmwM4Susp::BumpStopStartM, BmwM4Susp::BumpStopRateNPerM2, BmwM4Susp::MaxLoadN,
        BmwM4Susp::StaticFrontCamberRad, BmwM4Susp::StaticRearCamberRad, BmwM4Susp::StaticRearToeInRad,
        BmwM4Susp::StaticFrontToeOutRad, BmwM4Susp::AckermannFactor,
        BmwM4Susp::CgHeightM, BmwM4Susp::RollInertiaScale, BmwM4Susp::PitchInertiaScale, BmwM4Susp::YawInertiaScale,
        BmwM4Susp::ChassisTorsionalStiffnessNmPerDeg, BmwM4Susp::TrackFrontM, BmwM4Susp::TrackRearM
    },
    { // [4] ETourVehicleId::McLaren720SGt3
        McLaren720SSusp::FrontWheelRateNPerM, McLaren720SSusp::RearWheelRateNPerM,
        McLaren720SSusp::FrontLowSpeedBumpNsPerM, McLaren720SSusp::FrontLowSpeedReboundNsPerM,
        McLaren720SSusp::RearLowSpeedBumpNsPerM, McLaren720SSusp::RearLowSpeedReboundNsPerM,
        McLaren720SSusp::DamperKneeMps,
        McLaren720SSusp::FrontHighSpeedBumpFraction, McLaren720SSusp::FrontHighSpeedReboundFraction,
        McLaren720SSusp::RearHighSpeedBumpFraction, McLaren720SSusp::RearHighSpeedReboundFraction,
        McLaren720SSusp::AntiRollFrontNPerM, McLaren720SSusp::AntiRollRearNPerM,
        McLaren720SSusp::FrontHeavePackerStartM, McLaren720SSusp::FrontHeavePackerRateNPerM2,
        McLaren720SSusp::RearHeavePackerStartM, McLaren720SSusp::RearHeavePackerRateNPerM2,
        McLaren720SSusp::BumpStopStartM, McLaren720SSusp::BumpStopRateNPerM2, McLaren720SSusp::MaxLoadN,
        McLaren720SSusp::StaticFrontCamberRad, McLaren720SSusp::StaticRearCamberRad, McLaren720SSusp::StaticRearToeInRad,
        McLaren720SSusp::StaticFrontToeOutRad, McLaren720SSusp::AckermannFactor,
        McLaren720SSusp::CgHeightM, McLaren720SSusp::RollInertiaScale, McLaren720SSusp::PitchInertiaScale, McLaren720SSusp::YawInertiaScale,
        McLaren720SSusp::ChassisTorsionalStiffnessNmPerDeg, McLaren720SSusp::TrackFrontM, McLaren720SSusp::TrackRearM
    },
};

// Per-vehicle race suspension POD descriptor with independent Front/Rear progressive dampers.
struct FSuspensionSpec
{
    bool bUseSpec = false; // false -> legacy SU7 MassScale path
    double FrontWheelRateNPerM = Gt3Susp::FrontWheelRateNPerM;
    double RearWheelRateNPerM = Gt3Susp::RearWheelRateNPerM;
    // Independent per-axle digressive damper rates (Physics 1.0 Pillar B).
    double FrontLowSpeedBumpNsPerM = Gt3Susp::FrontLowSpeedBumpNsPerM;
    double FrontLowSpeedReboundNsPerM = Gt3Susp::FrontLowSpeedReboundNsPerM;
    double RearLowSpeedBumpNsPerM = Gt3Susp::RearLowSpeedBumpNsPerM;
    double RearLowSpeedReboundNsPerM = Gt3Susp::RearLowSpeedReboundNsPerM;
    // Axle-average summary fields preserved for telemetry & backward compatibility.
    double LowSpeedBumpNsPerM = Gt3Susp::LowSpeedBumpNsPerM;
    double LowSpeedReboundNsPerM = Gt3Susp::LowSpeedReboundNsPerM;
    double DamperKneeMps = Gt3Susp::DamperKneeMps;
    double FrontHighSpeedBumpFraction = Gt3Susp::FrontHighSpeedBumpFraction;
    double FrontHighSpeedReboundFraction = Gt3Susp::FrontHighSpeedReboundFraction;
    double RearHighSpeedBumpFraction = Gt3Susp::RearHighSpeedBumpFraction;
    double RearHighSpeedReboundFraction = Gt3Susp::RearHighSpeedReboundFraction;
    double HighSpeedBumpFraction = Gt3Susp::HighSpeedBumpFraction;
    double HighSpeedReboundFraction = Gt3Susp::HighSpeedReboundFraction;
    double AntiRollFrontNPerM = Gt3Susp::AntiRollFrontNPerM;
    double AntiRollRearNPerM = Gt3Susp::AntiRollRearNPerM;
    double FrontHeavePackerStartM = Gt3Susp::FrontHeavePackerStartM;
    double FrontHeavePackerRateNPerM2 = Gt3Susp::FrontHeavePackerRateNPerM2;
    double RearHeavePackerStartM = Gt3Susp::RearHeavePackerStartM;
    double RearHeavePackerRateNPerM2 = Gt3Susp::RearHeavePackerRateNPerM2;
    double BumpStopStartM = Gt3Susp::BumpStopStartM;
    double BumpStopRateNPerM2 = Gt3Susp::BumpStopRateNPerM2;
    double MaxLoadN = Gt3Susp::MaxLoadN;
    double StaticFrontCamberRad = Gt3Susp::StaticFrontCamberRad;
    double StaticRearCamberRad = Gt3Susp::StaticRearCamberRad;
    double StaticRearToeInRad = Gt3Susp::StaticRearToeInRad;
    double StaticFrontToeOutRad = 0.0; // rad per front wheel (0.0 default => 0-ULP SU7; populated via FromRow for GT3)
    double AckermannFactor = 1.0;      // dimensionless (1.0 default => 0-ULP SU7; 0.28..0.34 via FromRow for GT3)
    double CgHeightM = Gt3Susp::CgHeightM;
    FVector InertiaTensorScale = FVector(1., 1., 1.);
    // Physics 1.3 Pillar 2B: Opt-in C-infinity smooth digressive blow-off valve &
    // Cellasto viscoelastic bump-stop/packer hysteresis (true for GT3 via FromRow; false for SU7 EV).
    bool bSmoothDigressiveKnee = false;
    bool bCellastoHysteresis = false;
    double CellastoHysteresisEta = Cellasto::HysteresisFactor;
    double CellastoRefSpeedMps = Cellasto::HysteresisRefSpeedMps;
    // Physics 1.4 Pillar 2B: Opt-in closed-form 2x2 chassis torsional compliance
    // (true for FIA GT3 via FromRow; false for SU7 EV -> 0-ULP isolation).
    bool bChassisTorsionActive = false;
    double ChassisTorsionalStiffnessNmPerDeg = Gt3Susp::ChassisTorsionalStiffnessNmPerDeg;
    double TrackFrontM = Gt3Susp::TrackFrontM;
    double TrackRearM = Gt3Susp::TrackRearM;

    static FSuspensionSpec FromRow(const FGt3SuspensionRow& R)
    {
        FSuspensionSpec S;
        S.bUseSpec = true;
        S.FrontWheelRateNPerM = R.FrontWheelRateNPerM;
        S.RearWheelRateNPerM = R.RearWheelRateNPerM;
        S.FrontLowSpeedBumpNsPerM = R.FrontLowSpeedBumpNsPerM;
        S.FrontLowSpeedReboundNsPerM = R.FrontLowSpeedReboundNsPerM;
        S.RearLowSpeedBumpNsPerM = R.RearLowSpeedBumpNsPerM;
        S.RearLowSpeedReboundNsPerM = R.RearLowSpeedReboundNsPerM;
        S.LowSpeedBumpNsPerM = 0.5 * (R.FrontLowSpeedBumpNsPerM + R.RearLowSpeedBumpNsPerM);
        S.LowSpeedReboundNsPerM = 0.5 * (R.FrontLowSpeedReboundNsPerM + R.RearLowSpeedReboundNsPerM);
        S.DamperKneeMps = R.DamperKneeMps;
        S.FrontHighSpeedBumpFraction = R.FrontHighSpeedBumpFraction;
        S.FrontHighSpeedReboundFraction = R.FrontHighSpeedReboundFraction;
        S.RearHighSpeedBumpFraction = R.RearHighSpeedBumpFraction;
        S.RearHighSpeedReboundFraction = R.RearHighSpeedReboundFraction;
        S.HighSpeedBumpFraction = 0.5 * (R.FrontHighSpeedBumpFraction + R.RearHighSpeedBumpFraction);
        S.HighSpeedReboundFraction = 0.5 * (R.FrontHighSpeedReboundFraction + R.RearHighSpeedReboundFraction);
        S.AntiRollFrontNPerM = R.AntiRollFrontNPerM;
        S.AntiRollRearNPerM = R.AntiRollRearNPerM;
        S.FrontHeavePackerStartM = R.FrontHeavePackerStartM;
        S.FrontHeavePackerRateNPerM2 = R.FrontHeavePackerRateNPerM2;
        S.RearHeavePackerStartM = R.RearHeavePackerStartM;
        S.RearHeavePackerRateNPerM2 = R.RearHeavePackerRateNPerM2;
        S.BumpStopStartM = R.BumpStopStartM;
        S.BumpStopRateNPerM2 = R.BumpStopRateNPerM2;
        S.MaxLoadN = R.MaxLoadN;
        S.StaticFrontCamberRad = R.StaticFrontCamberRad;
        S.StaticRearCamberRad = R.StaticRearCamberRad;
        S.StaticRearToeInRad = R.StaticRearToeInRad;
        S.StaticFrontToeOutRad = R.StaticFrontToeOutRad;
        S.AckermannFactor = R.AckermannFactor;
        S.CgHeightM = R.CgHeightM;
        S.InertiaTensorScale = FVector(R.RollInertiaScale, R.PitchInertiaScale, R.YawInertiaScale);
        S.bSmoothDigressiveKnee = true;
        S.bCellastoHysteresis = true;
        S.CellastoHysteresisEta = Cellasto::HysteresisFactor;
        S.CellastoRefSpeedMps = Cellasto::HysteresisRefSpeedMps;
        S.bChassisTorsionActive = true;
        S.ChassisTorsionalStiffnessNmPerDeg = R.ChassisTorsionalStiffnessNmPerDeg;
        S.TrackFrontM = R.TrackFrontM;
        S.TrackRearM = R.TrackRearM;
        return S;
    }

    static FSuspensionSpec HuracanGt3()        { return FromRow(Gt3SuspensionTable[0]); }
    static FSuspensionSpec Porsche992Gt3R()    { return FromRow(Gt3SuspensionTable[1]); }
    static FSuspensionSpec MercedesAmgGt3Evo() { return FromRow(Gt3SuspensionTable[2]); }
    static FSuspensionSpec BmwM4Gt3()          { return FromRow(Gt3SuspensionTable[3]); }
    static FSuspensionSpec McLaren720SGt3()    { return FromRow(Gt3SuspensionTable[4]); }

    static FSuspensionSpec ForVehicle(ETourVehicleId Id)
    {
        if (Id == ETourVehicleId::Su7Ultra)
        {
            return FSuspensionSpec{}; // bUseSpec == false -> legacy SU7 path
        }
        const int32 RawIdx = static_cast<int32>(Id) - 1;
        const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3SuspensionTable)) ? RawIdx : 0;
        return FromRow(Gt3SuspensionTable[RowIdx]);
    }
};

// Step 12 Part 2: 4-wheel unsprung corner assembly & vertical tire carcass
// compliance wired into the 960 Hz contact solver.
namespace Unsprung
{
    inline constexpr double MassKg=45.0;                       // kg, [Real] FIA GT3 corner unsprung mass (wheel+slick+rotor/caliper+upright)
    inline constexpr double TireRateNPerM=220000.0;            // N/m, [Real] Pirelli P Zero DHE vertical radial carcass spring rate (13.3 Hz hop)
    inline constexpr double TireDampNsPerM=650.0;              // N*s/m, [Estimated] tire sidewall vertical hysteresis damping
    inline constexpr double StopRateMultiplier=8.0;            // dimensionless, [Estimated] hard suspension bump/droop stop stiffness multiplier
    inline constexpr double HubOverTravelMarginM=0.02;         // m, [Estimated] max unsprung hub over-travel guard past TravelLimit
    inline constexpr double MinStopBaseRateNPerM=1000.0;       // N/m, [Tuned] minimum base spring stiffness floor for hard hub stop engagement
    inline constexpr double TeleportResetThresholdM=0.50;      // m, [Tuned] hub-to-body teleport re-initialization threshold
    inline constexpr double MinSlopeNormalZ=0.20;              // dimensionless, [Tuned] minimum road-normal Z denominator for slope velocity
    inline constexpr double PressureStiffnessSensitivity=0.45; // dimensionless, [Real/Estimated] Pacejka/Milliken radial tire inflation law k_pz
    inline constexpr double PressureDeltaClamp=0.50;           // dimensionless, [Tuned] symmetric clamp on normalized pressure deviation dp_i
    inline constexpr double MinPressureStiffnessScale=0.75;    // dimensionless, [Tuned] lower safety bound on pressure-scaled vertical tire rate
    inline constexpr double MaxPressureStiffnessScale=1.25;    // dimensionless, [Tuned] upper safety bound on pressure-scaled vertical tire rate

    // Physics 1.3 Pillar 2B: Per-car axle-split FIA GT3 unsprung corner mass & vertical
    // tire carcass radial stiffness/damping (front: no half-shaft 40-42 kg, 305/315 slick
    // 248-255 kN/m; rear: half-shaft/CV joint 45-47 kg, 325/335 slick 268-276 kN/m;
    // WHB full-wet 6.5 mm tread block vertical compliance ~202 kN/m via 0.78x scale).
    // Legacy MassKg (45.0 kg) and TireRateNPerM (220 kN/m) remain untouched for SU7 EV & Step 12 tests.
    inline constexpr double WhbVerticalTireRateScale = 0.78;   // dimensionless, [Real/Estimated] ~195-215 kN/m full-wet radial compliance
    inline constexpr double WhbVerticalTireDampScale = 1.12;   // dimensionless, [Real/Estimated] +12% soft wet-block vertical hysteresis damping

    inline constexpr double HuracanFrontMassKg = 42.0;         // kg, [Real/Estimated] front corner unsprung mass (no half-shaft)
    inline constexpr double HuracanFrontTireRateNPerM = 248000.0; // N/m, [Real/Estimated] 305/645-18 DHE radial stiffness (14.32 Hz hop)
    inline constexpr double HuracanFrontTireDampNsPerM = 700.0;// N*s/m, [Estimated] front slick sidewall vertical damping
    inline constexpr double HuracanRearMassKg = 46.5;          // kg, [Real/Estimated] rear corner unsprung mass (with half-shaft/CV)
    inline constexpr double HuracanRearTireRateNPerM = 270000.0;  // N/m, [Real/Estimated] 325/705-18 DHE radial stiffness (14.12 Hz hop)
    inline constexpr double HuracanRearTireDampNsPerM = 740.0; // N*s/m, [Estimated] rear slick sidewall vertical damping

    inline constexpr double Porsche992FrontMassKg = 41.0;      // kg, [Real/Estimated] 992 double-wishbone front corner mass
    inline constexpr double Porsche992FrontTireRateNPerM = 248000.0; // N/m, [Real/Estimated] 30/68-18 DHE front (14.32 Hz hop)
    inline constexpr double Porsche992FrontTireDampNsPerM = 690.0;   // N*s/m, [Estimated]
    inline constexpr double Porsche992RearMassKg = 47.0;       // kg, [Real/Estimated] 992 5-link rear corner + wide 31/71 wheel
    inline constexpr double Porsche992RearTireRateNPerM = 276000.0;  // N/m, [Real/Estimated] 31/71-18 DHE rear (14.39 Hz hop)
    inline constexpr double Porsche992RearTireDampNsPerM = 750.0;    // N*s/m, [Estimated]

    inline constexpr double MercedesAmgFrontMassKg = 42.0;     // kg, [Real/Estimated] AMG front-mid heavy-duty upright/brake hub
    inline constexpr double MercedesAmgFrontTireRateNPerM = 252000.0; // N/m, [Real/Estimated] 315/680-18 DHE front (14.69 Hz hop)
    inline constexpr double MercedesAmgFrontTireDampNsPerM = 710.0;   // N*s/m, [Estimated]
    inline constexpr double MercedesAmgRearMassKg = 46.5;      // kg, [Real/Estimated] AMG rear corner with driveshaft
    inline constexpr double MercedesAmgRearTireRateNPerM = 272000.0;  // N/m, [Real/Estimated] 335/705-18 DHE rear (14.00 Hz hop)
    inline constexpr double MercedesAmgRearTireDampNsPerM = 740.0;    // N*s/m, [Estimated]

    inline constexpr double BmwM4FrontMassKg = 42.0;           // kg, [Real/Estimated] M4 GT3 front corner assembly
    inline constexpr double BmwM4FrontTireRateNPerM = 252000.0;// N/m, [Real/Estimated] 315/680-18 DHE front (14.61 Hz hop)
    inline constexpr double BmwM4FrontTireDampNsPerM = 710.0;  // N*s/m, [Estimated]
    inline constexpr double BmwM4RearMassKg = 46.5;            // kg, [Real/Estimated] M4 GT3 rear corner with driveshaft
    inline constexpr double BmwM4RearTireRateNPerM = 272000.0; // N/m, [Real/Estimated] 335/705-18 DHE rear (14.08 Hz hop)
    inline constexpr double BmwM4RearTireDampNsPerM = 740.0;   // N*s/m, [Estimated]

    inline constexpr double McLaren720SFrontMassKg = 41.0;     // kg, [Real/Estimated] lightweight 720S forged upright front corner
    inline constexpr double McLaren720SFrontTireRateNPerM = 248000.0; // N/m, [Real/Estimated] 305/680-18 DHE front (14.45 Hz hop)
    inline constexpr double McLaren720SFrontTireDampNsPerM = 690.0;   // N*s/m, [Estimated]
    inline constexpr double McLaren720SRearMassKg = 45.5;      // kg, [Real/Estimated] lightweight 720S rear corner with driveshaft
    inline constexpr double McLaren720SRearTireRateNPerM = 268000.0;  // N/m, [Real/Estimated] 335/705-18 DHE rear (14.27 Hz hop)
    inline constexpr double McLaren720SRearTireDampNsPerM = 730.0;    // N*s/m, [Estimated]

    struct FAxleUnsprungParams
    {
        double MassKg = Unsprung::MassKg;
        double TireRateNPerM = Unsprung::TireRateNPerM;
        double TireDampNsPerM = Unsprung::TireDampNsPerM;
    };

    struct FGt3UnsprungRow
    {
        FAxleUnsprungParams Front;
        FAxleUnsprungParams Rear;
    };

    // Table-driven constexpr POD registry indexed by GT3 order (Huracan..McLaren720S).
    inline constexpr FGt3UnsprungRow Gt3UnsprungTable[5] = {
        { // [0] ETourVehicleId::HuracanGt3
            { HuracanFrontMassKg,     HuracanFrontTireRateNPerM,     HuracanFrontTireDampNsPerM },
            { HuracanRearMassKg,      HuracanRearTireRateNPerM,      HuracanRearTireDampNsPerM }
        },
        { // [1] ETourVehicleId::Porsche992Gt3R
            { Porsche992FrontMassKg,  Porsche992FrontTireRateNPerM,  Porsche992FrontTireDampNsPerM },
            { Porsche992RearMassKg,   Porsche992RearTireRateNPerM,   Porsche992RearTireDampNsPerM }
        },
        { // [2] ETourVehicleId::MercedesAmgGt3Evo
            { MercedesAmgFrontMassKg, MercedesAmgFrontTireRateNPerM, MercedesAmgFrontTireDampNsPerM },
            { MercedesAmgRearMassKg,  MercedesAmgRearTireRateNPerM,  MercedesAmgRearTireDampNsPerM }
        },
        { // [3] ETourVehicleId::BmwM4Gt3
            { BmwM4FrontMassKg,       BmwM4FrontTireRateNPerM,       BmwM4FrontTireDampNsPerM },
            { BmwM4RearMassKg,        BmwM4RearTireRateNPerM,        BmwM4RearTireDampNsPerM }
        },
        { // [4] ETourVehicleId::McLaren720SGt3
            { McLaren720SFrontMassKg, McLaren720SFrontTireRateNPerM, McLaren720SFrontTireDampNsPerM },
            { McLaren720SRearMassKg,  McLaren720SRearTireRateNPerM,  McLaren720SRearTireDampNsPerM }
        },
    };

    inline constexpr FAxleUnsprungParams ResolveAxleUnsprungParams(
        ETourVehicleId VehicleId, bool bFront, bool bFullWet = false)
    {
        if (VehicleId == ETourVehicleId::Su7Ultra)
        {
            return FAxleUnsprungParams{ MassKg, TireRateNPerM, TireDampNsPerM };
        }
        const int32 RawIdx = static_cast<int32>(VehicleId) - 1;
        const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3UnsprungTable)) ? RawIdx : 0;
        FAxleUnsprungParams Out = bFront ? Gt3UnsprungTable[RowIdx].Front : Gt3UnsprungTable[RowIdx].Rear;
        if (bFullWet)
        {
            Out.TireRateNPerM *= WhbVerticalTireRateScale;
            Out.TireDampNsPerM *= WhbVerticalTireDampScale;
        }
        return Out;
    }

    inline double PressureScaledTireRateNPerM(double BaseTireRateNPerM, double PressureKPa, double NominalPressureKPa)
    {
        if (!FMath::IsFinite(BaseTireRateNPerM) || !(BaseTireRateNPerM > 0.0))
        {
            BaseTireRateNPerM = TireRateNPerM;
        }
        if (!FMath::IsFinite(PressureKPa) || !FMath::IsFinite(NominalPressureKPa)
            || !(PressureKPa > 0.0) || !(NominalPressureKPa > 0.0))
        {
            return BaseTireRateNPerM;
        }
        const double Dpi = FMath::Clamp(
            (PressureKPa - NominalPressureKPa) / NominalPressureKPa,
            -PressureDeltaClamp, PressureDeltaClamp);
        const double Scale = FMath::Clamp(
            1.0 + PressureStiffnessSensitivity * Dpi,
            MinPressureStiffnessScale,
            MaxPressureStiffnessScale);
        return BaseTireRateNPerM * Scale;
    }

    // Physics 2.0 Wave 2 (Seam #1): Series spring/ARB/damper conversion for true 2-DOF
    // quarter-car unsprung/sprung coupling. Converts calibrated effective wheel-to-ground
    // rates K_eff into true wheel-to-hub coilover rates K_s = (K_eff * K_t) / (K_t - K_eff)
    // so static ride height, aero heave drop, and 1g roll gradient match Wave 1 baseline
    // while the unsprung hub genuinely couples to the sprung chassis.
    inline constexpr double SeriesMinMarginRatio = 0.15;       // dimensionless, [Tuned] min (K_t - K_eff)/K_t safety margin
    inline constexpr double MaxCarcassDynamicSpikeN = 5200.0; // N, [Real/Estimated] physical tire sidewall dynamic spike guardrail above sprung chassis load before rim-bottoming
    inline constexpr double CarcassProgStartM = 0.009;        // m (9.0 mm), [Real/Estimated] radial tire deflection onset for C1 progressive sidewall belt/bead stiffening (pure linear K_t below 9 mm: rest, 1g roll, Class A roughness)
    inline constexpr double CarcassProgBlendM = 0.005;        // m (5.0 mm), [Estimated] C1 smooth quadratic-to-linear transition span into reinforced sidewall stiffness
    inline constexpr double CarcassProgMaxExtraK = 225000.0;  // N/m, [Real/Estimated] capped additional radial stiffness above linear K_t preventing high-load pinch-flat without spiking kerb FFB
    inline constexpr double SeriesFrontPackerStartScale = 0.85; // dimensionless, [Tuned] front third-element packer onset scale in series hub travel preserving Wave 1 fender/splitter clearance
    inline constexpr double MaxwellBodyDampCompGain = 1.48;   // dimensionless, [Estimated/Tuned] high-dive symmetric axle heave-bump Maxwell damping compensation above onset speed
    inline constexpr double MaxwellHeaveOnsetMps = 0.06;      // m/s (60 mm/s), [Estimated/Tuned] symmetric axle heave-bump onset speed keeping roll unwind, corner exit, kerbs, and roughness strictly 0.0 N

    // C1 smooth progressive sidewall radial stiffening: exact zero below CarcassProgStartM,
    // quadratic stiffness ramp across CarcassProgBlendM, then bounded extra slope CarcassProgMaxExtraK.
    inline void EvaluateProgressiveCarcass(
        double TireDefM, double& OutExtraForceN, double& OutExtraTangentK)
    {
        const double Over = TireDefM - CarcassProgStartM;
        if (!(Over > 0.0))
        {
            OutExtraForceN = 0.0;
            OutExtraTangentK = 0.0;
            return;
        }
        if (Over < CarcassProgBlendM)
        {
            const double Slope = CarcassProgMaxExtraK / CarcassProgBlendM;
            OutExtraForceN = 0.5 * Slope * Over * Over;
            OutExtraTangentK = Slope * Over;
        }
        else
        {
            OutExtraForceN = CarcassProgMaxExtraK * (Over - 0.5 * CarcassProgBlendM);
            OutExtraTangentK = CarcassProgMaxExtraK;
        }
    }

    inline FSuspensionSpec ConvertToSeries2DofSpec(
        const FSuspensionSpec& EffSpec,
        double NomFrontTireRateNPerM,
        double NomRearTireRateNPerM)
    {
        if (!EffSpec.bUseSpec)
        {
            return EffSpec;
        }
        const double KtF = (FMath::IsFinite(NomFrontTireRateNPerM) && NomFrontTireRateNPerM > 1.0)
            ? NomFrontTireRateNPerM : TireRateNPerM;
        const double KtR = (FMath::IsFinite(NomRearTireRateNPerM) && NomRearTireRateNPerM > 1.0)
            ? NomRearTireRateNPerM : TireRateNPerM;

        const double ScaleF = FMath::Clamp((KtF - EffSpec.FrontWheelRateNPerM) / KtF, SeriesMinMarginRatio, 1.0);
        const double ScaleR = FMath::Clamp((KtR - EffSpec.RearWheelRateNPerM) / KtR, SeriesMinMarginRatio, 1.0);
        const double ScaleMean = 0.5 * (ScaleF + ScaleR);
        const double SqrtScaleF = FMath::Sqrt(ScaleF);
        const double SqrtScaleR = FMath::Sqrt(ScaleR);

        const double KsF = EffSpec.FrontWheelRateNPerM / ScaleF;
        const double KsR = EffSpec.RearWheelRateNPerM / ScaleR;

        // Preserve exact wheel-to-ground roll stiffness K_roll_eff = K_eff + 2 * K_arb_eff
        // when the ARB acts across the two wheel hubs in series with tire radial stiffness K_t.
        const double KrollEffF = EffSpec.FrontWheelRateNPerM + 2.0 * EffSpec.AntiRollFrontNPerM;
        const double KrollEffR = EffSpec.RearWheelRateNPerM + 2.0 * EffSpec.AntiRollRearNPerM;
        const double RollScaleF = FMath::Clamp((KtF - KrollEffF) / KtF, SeriesMinMarginRatio, 1.0);
        const double RollScaleR = FMath::Clamp((KtR - KrollEffR) / KtR, SeriesMinMarginRatio, 1.0);
        const double KrollSF = KrollEffF / RollScaleF;
        const double KrollSR = KrollEffR / RollScaleR;

        FSuspensionSpec Out = EffSpec;
        Out.FrontWheelRateNPerM = KsF;
        Out.RearWheelRateNPerM = KsR;
        Out.AntiRollFrontNPerM = FMath::Max(EffSpec.AntiRollFrontNPerM, 0.5 * (KrollSF - KsF));
        Out.AntiRollRearNPerM = FMath::Max(EffSpec.AntiRollRearNPerM, 0.5 * (KrollSR - KsR));

        // Compensate low-speed body-control damping for hub-to-body velocity split (v_susp = Scale * v_body)
        // while scaling high-speed blow-off fraction by sqrt(Scale) so C_high = EffC_high / sqrt(Scale)
        // matches the exact sqrt((Ks+Kt)/Kt) rise in hub critical damping (paired with MaxwellBodyDampCompGain
        // for exact Newton-3rd-law pitch/heave body control without overdamping hub rebound).
        const double ScaleF2 = ScaleF * ScaleF;
        const double ScaleR2 = ScaleR * ScaleR;
        Out.FrontLowSpeedBumpNsPerM = EffSpec.FrontLowSpeedBumpNsPerM / ScaleF;
        Out.FrontLowSpeedReboundNsPerM = EffSpec.FrontLowSpeedReboundNsPerM / ScaleF;
        Out.RearLowSpeedBumpNsPerM = EffSpec.RearLowSpeedBumpNsPerM / ScaleR;
        Out.RearLowSpeedReboundNsPerM = EffSpec.RearLowSpeedReboundNsPerM / ScaleR;
        Out.LowSpeedBumpNsPerM = 0.5 * (Out.FrontLowSpeedBumpNsPerM + Out.RearLowSpeedBumpNsPerM);
        Out.LowSpeedReboundNsPerM = 0.5 * (Out.FrontLowSpeedReboundNsPerM + Out.RearLowSpeedReboundNsPerM);
        Out.FrontHighSpeedBumpFraction = EffSpec.FrontHighSpeedBumpFraction * SqrtScaleF;
        Out.FrontHighSpeedReboundFraction = EffSpec.FrontHighSpeedReboundFraction * SqrtScaleF;
        Out.RearHighSpeedBumpFraction = EffSpec.RearHighSpeedBumpFraction * SqrtScaleR;
        Out.RearHighSpeedReboundFraction = EffSpec.RearHighSpeedReboundFraction * SqrtScaleR;
        Out.HighSpeedBumpFraction = 0.5 * (Out.FrontHighSpeedBumpFraction + Out.RearHighSpeedBumpFraction);
        Out.HighSpeedReboundFraction = 0.5 * (Out.FrontHighSpeedReboundFraction + Out.RearHighSpeedReboundFraction);
        Out.DamperKneeMps = EffSpec.DamperKneeMps;

        // Scale heave-packer and bump-stop engagement in hub-travel space so total chassis+tire
        // drop under 250 km/h braking and Eau Rouge 3.1 G compression protects fender & splitter clearance.
        const double ScaleF3 = ScaleF2 * ScaleF;
        const double ScaleR3 = ScaleR2 * ScaleR;
        const double ScaleMean3 = ScaleMean * ScaleMean * ScaleMean;
        Out.FrontHeavePackerStartM = EffSpec.FrontHeavePackerStartM * ScaleF * SeriesFrontPackerStartScale;
        Out.FrontHeavePackerRateNPerM2 = EffSpec.FrontHeavePackerRateNPerM2 / ScaleF3;
        Out.RearHeavePackerStartM = EffSpec.RearHeavePackerStartM * ScaleR;
        Out.RearHeavePackerRateNPerM2 = EffSpec.RearHeavePackerRateNPerM2 / ScaleR3;
        Out.BumpStopStartM = EffSpec.BumpStopStartM * ScaleMean;
        Out.BumpStopRateNPerM2 = EffSpec.BumpStopRateNPerM2 / ScaleMean3;
        return Out;
    }

    inline double PressureScaledTireRateNPerM(double PressureKPa, double NominalPressureKPa)
    {
        return PressureScaledTireRateNPerM(TireRateNPerM, PressureKPa, NominalPressureKPa);
    }
}

// Regularises the lateral slip denominator near rest. The explicit 30 Hz
// straight path requires the low-speed lateral slope to stay bounded.
inline constexpr double SlipRegularisation=9.; // m/s, [Tuned] legacy 30 Hz low-speed lateral slip denominator floor

inline double DamperForceBase(double Vcomp)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?DamperBumpBase:DamperReboundBase;
    const double High=Compress?DamperBumpHigh:DamperReboundHigh;
    const double Force=Speed<=DamperKnee ? Low*Speed : Low*DamperKnee+High*Low*(Speed-DamperKnee);
    return Compress?Force:-Force;
}

inline double DamperTangentBase(double Vcomp,double Scale)
{
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?DamperBumpBase:DamperReboundBase;
    const double High=Compress?DamperBumpHigh:DamperReboundHigh;
    return Scale*(FMath::Abs(Vcomp)<=DamperKnee ? Low : High*Low);
}

inline double BumpStopForceBase(double Travel)
{
    const double Over=Travel-BumpStopStart;
    return Over>0. ? BumpStopRateBase*Over*Over : 0.;
}

struct FCornerLoad
{
    double Spring=0., Damper=0., BumpStop=0., Load=0.;
};

inline FCornerLoad CornerLoad(double StaticLoad,double Travel,double Vcomp,double Scale)
{
    FCornerLoad C;
    C.Spring=StaticLoad+Scale*WheelRateBase*Travel;
    C.Damper=Scale*DamperForceBase(Vcomp);
    C.BumpStop=Scale*BumpStopForceBase(Travel);
    C.Load=FMath::Clamp(C.Spring+C.Damper+C.BumpStop,0.,MaxLoadBase*Scale);
    return C;
}

// Adds equal and opposite left/right bar forces to the supported pair. The
// transfer is clamped by the available inner load so the total axle load and
// the non-negative normal load are preserved.
inline void AntiRoll(double Scale,const double Travel[4],double Load[4],double Arb[4])
{
    for (int32 Axle=0; Axle<2; ++Axle)
    {
        const int32 L=Axle*2, R=L+1;
        const double K=(Axle==0?AntiRollFrontBase:AntiRollRearBase)*Scale;
        const double Transfer=FMath::Clamp(K*(Travel[L]-Travel[R]),-Load[L],Load[R]);
        Load[L]+=Transfer;
        Load[R]-=Transfer;
        Arb[L]+=Transfer;
        Arb[R]-=Transfer;
    }
    for (int32 I=0; I<4; ++I) Load[I]=FMath::Clamp(Load[I],0.,MaxLoadBase*Scale);
}

// Independent Front/Rear digressive damper evaluation for FIA GT3 suspension specs.
// Physics 1.3 Pillar 2B: When S.bSmoothDigressiveKnee is true (GT3), uses a C-infinity smooth
// Gaussian-convolved Ohlins/KW shim-stack blow-off valve with exact analytical derivative in
// DamperTangentSpec (eliminates the -65..-67% C0 derivative cliff while preserving exact
// low-speed FIA GT3 critical damping ratios and exact high-speed blow-off slopes).
inline double DamperForceSpec(const FSuspensionSpec& S,double Vcomp,bool bFront=true)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=bFront
        ? (Compress ? S.FrontLowSpeedBumpNsPerM : S.FrontLowSpeedReboundNsPerM)
        : (Compress ? S.RearLowSpeedBumpNsPerM  : S.RearLowSpeedReboundNsPerM);
    const double High=bFront
        ? (Compress ? S.FrontHighSpeedBumpFraction : S.FrontHighSpeedReboundFraction)
        : (Compress ? S.RearHighSpeedBumpFraction  : S.RearHighSpeedReboundFraction);
    if (S.bSmoothDigressiveKnee)
    {
        const double Vk=FMath::Max(Cellasto::MinDamperKneeMps,S.DamperKneeMps);
        const double M1=FMath::Max(Cellasto::MinDamperKneeMps,Vk-Cellasto::SmoothKneeBleedOffsetMps);
        const double M2=Vk+Cellasto::SmoothKneeMainOffsetMps;
        const double S1=Cellasto::SmoothKneeBleedSigmaMps;
        const double S2=Cellasto::SmoothKneeMainSigmaMps;
        const double W1=Cellasto::SmoothKneeBleedWeight;
        const double HighC=High*Low;
        const double I1=S1*(SmoothKneeIntegralCdf((Speed-M1)/S1)-SmoothKneeIntegralCdf(-M1/S1));
        const double I2=S2*(SmoothKneeIntegralCdf((Speed-M2)/S2)-SmoothKneeIntegralCdf(-M2/S2));
        const double Force=Low*Speed-(Low-HighC)*(W1*I1+(1.-W1)*I2);
        return Compress?Force:-Force;
    }
    const double Force=Speed<=S.DamperKneeMps
        ? Low*Speed
        : Low*S.DamperKneeMps+High*Low*(Speed-S.DamperKneeMps);
    return Compress?Force:-Force;
}

inline double DamperTangentSpec(const FSuspensionSpec& S,double Vcomp,bool bFront=true)
{
    const bool Compress=Vcomp>=0.;
    const double Low=bFront
        ? (Compress ? S.FrontLowSpeedBumpNsPerM : S.FrontLowSpeedReboundNsPerM)
        : (Compress ? S.RearLowSpeedBumpNsPerM  : S.RearLowSpeedReboundNsPerM);
    const double High=bFront
        ? (Compress ? S.FrontHighSpeedBumpFraction : S.FrontHighSpeedReboundFraction)
        : (Compress ? S.RearHighSpeedBumpFraction  : S.RearHighSpeedReboundFraction);
    if (S.bSmoothDigressiveKnee)
    {
        const double Speed=FMath::Abs(Vcomp);
        const double Vk=FMath::Max(Cellasto::MinDamperKneeMps,S.DamperKneeMps);
        const double M1=FMath::Max(Cellasto::MinDamperKneeMps,Vk-Cellasto::SmoothKneeBleedOffsetMps);
        const double M2=Vk+Cellasto::SmoothKneeMainOffsetMps;
        const double W1=Cellasto::SmoothKneeBleedWeight;
        const double HighC=High*Low;
        const double C1=SmoothKneeNormalCdf((Speed-M1)/Cellasto::SmoothKneeBleedSigmaMps);
        const double C2=SmoothKneeNormalCdf((Speed-M2)/Cellasto::SmoothKneeMainSigmaMps);
        return Low-(Low-HighC)*(W1*C1+(1.-W1)*C2);
    }
    return FMath::Abs(Vcomp)<=S.DamperKneeMps ? Low : High*Low;
}

inline double BumpStopForceSpec(const FSuspensionSpec& S,double Travel,double Vcomp=0.)
{
    const double Over=Travel-S.BumpStopStartM;
    if (!(Over>0.)) return 0.;
    const double StaticForceN=S.BumpStopRateNPerM2*Over*Over;
    return S.bCellastoHysteresis
        ? StaticForceN*CellastoHysteresisScale(Vcomp,S.CellastoHysteresisEta,S.CellastoRefSpeedMps)
        : StaticForceN;
}

inline FCornerLoad CornerLoadSpec(const FSuspensionSpec& S,double StaticLoad,double Travel,double Vcomp,bool bFront)
{
    FCornerLoad C;
    const double K=bFront ? S.FrontWheelRateNPerM : S.RearWheelRateNPerM;
    C.Spring=StaticLoad+K*Travel;
    C.Damper=DamperForceSpec(S,Vcomp,bFront);
    C.BumpStop=BumpStopForceSpec(S,Travel,Vcomp);
    C.Load=FMath::Clamp(C.Spring+C.Damper+C.BumpStop,0.,S.MaxLoadN);
    return C;
}

// Physics 1.4 Pillar 2B: Closed-form 2x2 series-spring chassis torsional compliance.
// Computes equal-and-opposite internal warp relief forces on front and rear axles
// (zero net external roll moment, exact zero-sum left/right vertical load conservation,
// and exact 0.0 perturbation during pure steady-state roll where phi_F == phi_R).
inline void ComputeChassisWarpRelief(const FSuspensionSpec& S, const double Travel[4],
    double& OutFrontDeltaFzN, double& OutRearDeltaFzN)
{
    OutFrontDeltaFzN = 0.;
    OutRearDeltaFzN = 0.;
    if (!S.bChassisTorsionActive || !(S.ChassisTorsionalStiffnessNmPerDeg > ChassisTorsion::MinStiffnessNmPerDeg))
    {
        return;
    }
    const double Tf = FMath::Max(ChassisTorsion::MinTrackM, S.TrackFrontM);
    const double Tr = FMath::Max(ChassisTorsion::MinTrackM, S.TrackRearM);
    const double PhiF = (Travel[0] - Travel[1]) / Tf;
    const double PhiR = (Travel[2] - Travel[3]) / Tr;
    const double PhiWarp = PhiF - PhiR;
    if (PhiWarp == 0.)
    {
        return;
    }
    const double Kf = (0.5 * S.FrontWheelRateNPerM + S.AntiRollFrontNPerM) * Tf * Tf;
    const double Kr = (0.5 * S.RearWheelRateNPerM + S.AntiRollRearNPerM) * Tr * Tr;
    const double SumK = Kf + Kr;
    if (!(SumK > 0.) || !(Kf > 0.) || !(Kr > 0.))
    {
        return;
    }
    const double KSeries = (Kf * Kr) / SumK;
    const double KChassisNmPerRad = S.ChassisTorsionalStiffnessNmPerDeg / ChassisTorsion::DegToRad;
    const double DeltaMNm = (KSeries * KSeries / (KChassisNmPerRad + KSeries)) * PhiWarp;
    OutFrontDeltaFzN = -DeltaMNm / Tf;
    OutRearDeltaFzN  = +DeltaMNm / Tr;
}

inline void AntiRollSpec(const FSuspensionSpec& S,const double Travel[4],double Load[4],double Arb[4],const double* Vcomp=nullptr)
{
    const double FrontHeave=.5*(Travel[0]+Travel[1]);
    const double HeaveOver=FrontHeave-S.FrontHeavePackerStartM;
    if (HeaveOver>0.)
    {
        const double FrontHeaveV=(Vcomp!=nullptr) ? (.5*(Vcomp[0]+Vcomp[1])) : 0.;
        const double FrontHyst=S.bCellastoHysteresis
            ? CellastoHysteresisScale(FrontHeaveV,S.CellastoHysteresisEta,S.CellastoRefSpeedMps)
            : 1.;
        const double PackerN=S.FrontHeavePackerRateNPerM2*HeaveOver*HeaveOver*FrontHyst;
        if (Load[0]>0.) Load[0]+=PackerN;
        if (Load[1]>0.) Load[1]+=PackerN;
    }
    const double RearHeave=.5*(Travel[2]+Travel[3]);
    const double RearOver=RearHeave-S.RearHeavePackerStartM;
    if (RearOver>0.)
    {
        const double RearHeaveV=(Vcomp!=nullptr) ? (.5*(Vcomp[2]+Vcomp[3])) : 0.;
        const double RearHyst=S.bCellastoHysteresis
            ? CellastoHysteresisScale(RearHeaveV,S.CellastoHysteresisEta,S.CellastoRefSpeedMps)
            : 1.;
        const double RearPackerN=S.RearHeavePackerRateNPerM2*RearOver*RearOver*RearHyst;
        if (Load[2]>0.) Load[2]+=RearPackerN;
        if (Load[3]>0.) Load[3]+=RearPackerN;
    }
    double WarpDeltaFz[2] = { 0., 0. };
    ComputeChassisWarpRelief(S, Travel, WarpDeltaFz[0], WarpDeltaFz[1]);
    for (int32 Axle=0; Axle<2; ++Axle)
    {
        const int32 L=Axle*2, R=L+1;
        const double K=(Axle==0?S.AntiRollFrontNPerM:S.AntiRollRearNPerM);
        const double RawTransfer=K*(Travel[L]-Travel[R])+WarpDeltaFz[Axle];
        const double Transfer=FMath::Clamp(RawTransfer,-Load[L],Load[R]);
        Load[L]+=Transfer;
        Load[R]-=Transfer;
        Arb[L]+=Transfer;
        Arb[R]-=Transfer;
    }
    for (int32 I=0; I<4; ++I) Load[I]=FMath::Clamp(Load[I],0.,S.MaxLoadN);
}

// Legacy Huracan GT3 forwarding shims (delegate to single table-driven *Spec implementations).
inline double DamperForceGT3(double Vcomp) { return DamperForceSpec(FSuspensionSpec::HuracanGt3(), Vcomp); }
inline double DamperTangentGT3(double Vcomp) { return DamperTangentSpec(FSuspensionSpec::HuracanGt3(), Vcomp); }
inline double BumpStopForceGT3(double Travel) { return BumpStopForceSpec(FSuspensionSpec::HuracanGt3(), Travel); }
inline FCornerLoad CornerLoadGT3(double StaticLoad,double Travel,double Vcomp,bool bFront) { return CornerLoadSpec(FSuspensionSpec::HuracanGt3(), StaticLoad, Travel, Vcomp, bFront); }
inline void AntiRollGT3(const double Travel[4],double Load[4],double Arb[4]) { AntiRollSpec(FSuspensionSpec::HuracanGt3(), Travel, Load, Arb); }

inline double SlipAngle(double LateralSpeed,double ForwardSpeed)
{
    return FMath::Atan2(LateralSpeed,FMath::Max(FMath::Abs(ForwardSpeed),SlipRegularisation));
}
}
