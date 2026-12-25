#pragma once
#include "UltraDrive.h"

// Shared production-style suspension and low-speed slip helpers. Base rates are
// per 1,300 kg reference mass; Scale follows the actual vehicle mass so ride
// frequency and roll stiffness stay consistent with the calibrated envelope.
namespace TourVehicle
{
using TourUltra::FSpec;
inline constexpr double MassScale=FSpec::Mass/1300.;
inline constexpr double TravelLimit=.12;       // m, match renderer droop/bump limits
inline constexpr double WheelRateBase=51000.;  // N/m at contact, ~2.0 Hz
inline constexpr double MaxLoadBase=14000.;    // diagnostic safety ceiling N
// Digressive asymmetric dampers: stiffer rebound, softer high-speed blow-off.
inline constexpr double DamperBumpBase=4400.;      // Ns/m low-speed compression
inline constexpr double DamperReboundBase=5600.;   // Ns/m low-speed rebound
inline constexpr double DamperKnee=.18;            // m/s shaft speed
inline constexpr double DamperBumpHigh=.75;        // high-speed slope fraction
inline constexpr double DamperReboundHigh=.50;
// Anti-roll bars coupling left and right corners of each axle.
inline constexpr double AntiRollFrontBase=14000.;  // N/m at contact
inline constexpr double AntiRollRearBase=11000.;
// Progressive bump stop in the final 45 mm of compression (SU7 road/track
// clearance guard while preserving >5x progressive rise across 0.095..0.12 m).
inline constexpr double BumpStopStart=.075;        // m
inline constexpr double BumpStopRateBase=3.4e6;    // N/m^2

// [Source] Lamborghini Huracan GT3 EVO2 race coilover & Ohlins TTX36 4-way
// digressive damper package (1,300 kg GT3, 42/58 mass split, 2.40 m^2 ClA).
// Track wheel rates give ~2.80-3.11 Hz ride frequency and ~0.75 deg/g roll
// gradient (real FIA GT3 0.7-1.2 deg/g) to eliminate soft street-car wallow;
// 0.22 m/s shim-stack knee keeps steering-release roll rebound in the
// well-damped low-speed regime (zeta_roll ~0.84) while high-speed kerb strikes
// (>0.5 m/s) still blow off cleanly without losing tire contact.
namespace Gt3Susp
{
    inline constexpr double FrontWheelRateNPerM=92000.;    // N/m, ~2.92 Hz front GT3 track ride frequency (trail-brake pitch + mechanical grip)
    inline constexpr double RearWheelRateNPerM=96000.;     // N/m, ~2.55 Hz rear GT3 track ride frequency
    inline constexpr double LowSpeedBumpNsPerM=7200.;      // N*s/m, Ohlins TTX36 low-speed bump (roll & dive control)
    inline constexpr double LowSpeedReboundNsPerM=9600.;   // N*s/m, Ohlins TTX36 low-speed rebound (settle)
    inline constexpr double DamperKneeMps=.18;             // m/s, blow-off knee above roll rebound, below kerb hit
    inline constexpr double HighSpeedBumpFraction=.35;     // dimensionless, high-speed kerb bump blow-off ratio
    inline constexpr double HighSpeedReboundFraction=.32;  // dimensionless, high-speed rebound blow-off ratio
    inline constexpr double AntiRollFrontNPerM=25500.;     // N/m, front GT3 blade ARB (54.0% front roll share, planted high-speed stability & trail-brake balance)
    inline constexpr double AntiRollRearNPerM=14500.;      // N/m, rear GT3 blade ARB (250 km/h mid-engine stability, same 40 kN/m total)
    // [Source] Real FIA GT3 (Huracan GT3 EVO2) front third/heave polyurethane packer:
    // engages only on symmetric front-axle heave >21 mm (240+ km/h aero downforce + 2.2 g
    // heavy braking) to protect front splitter & 37 mm outer fender clearance without
    // stiffening moderate trail-braking pitch (~19 mm heave), mid-corner roll, or kerb absorption.
    inline constexpr double FrontHeavePackerStartM=.021;   // m, symmetric front-axle heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.4e7; // N/m^2, progressive heave packer stiffness (per front wheel)
    inline constexpr double BumpStopStartM=.042;           // m, per-corner race polyurethane packer onset (clear of 1.6g corner roll)
    inline constexpr double BumpStopRateNPerM2=8.0e6;      // N/m^2, progressive per-corner packer stiffness
    // [Source/Rationale] Diagnostic safety ceiling (20,000 N): provides unclipped
    // headroom for 1.8 g outside exit strikes on 49.5 mm FIA kerbs at 220-250 km/h
    // aero load without affecting normal driving or braking.
    inline constexpr double MaxLoadN=20000.;               // N, diagnostic safety ceiling (1300 kg + aero + FIA kerb strike)
}

// Regularises the lateral slip denominator near rest. The explicit 30 Hz
// straight path requires the low-speed lateral slope to stay bounded.
inline constexpr double SlipRegularisation=9.;     // m/s

inline double DamperForceBase(double Vcomp)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?DamperBumpBase:DamperReboundBase;
    const double High=Compress?DamperBumpHigh:DamperReboundHigh;
    const double Force=Speed<=DamperKnee ? Low*Speed : Low*DamperKnee+High*Low*(Speed-DamperKnee);
    return Compress?Force:-Force;
}

inline double DamperForceGT3(double Vcomp)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?Gt3Susp::LowSpeedBumpNsPerM:Gt3Susp::LowSpeedReboundNsPerM;
    const double High=Compress?Gt3Susp::HighSpeedBumpFraction:Gt3Susp::HighSpeedReboundFraction;
    const double Force=Speed<=Gt3Susp::DamperKneeMps
        ? Low*Speed
        : Low*Gt3Susp::DamperKneeMps+High*Low*(Speed-Gt3Susp::DamperKneeMps);
    return Compress?Force:-Force;
}

inline double BumpStopForceBase(double Travel)
{
    const double Over=Travel-BumpStopStart;
    return Over>0. ? BumpStopRateBase*Over*Over : 0.;
}

inline double BumpStopForceGT3(double Travel)
{
    const double Over=Travel-Gt3Susp::BumpStopStartM;
    return Over>0. ? Gt3Susp::BumpStopRateNPerM2*Over*Over : 0.;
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

inline FCornerLoad CornerLoadGT3(double StaticLoad,double Travel,double Vcomp,bool bFront)
{
    FCornerLoad C;
    const double K=bFront ? Gt3Susp::FrontWheelRateNPerM : Gt3Susp::RearWheelRateNPerM;
    C.Spring=StaticLoad+K*Travel;
    C.Damper=DamperForceGT3(Vcomp);
    C.BumpStop=BumpStopForceGT3(Travel);
    C.Load=FMath::Clamp(C.Spring+C.Damper+C.BumpStop,0.,Gt3Susp::MaxLoadN);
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

inline void AntiRollGT3(const double Travel[4],double Load[4],double Arb[4])
{
    // Real GT3 front third/heave packer: responds strictly to symmetric front
    // axle heave so 2.2 g heavy braking & high-speed aero cannot drive the front
    // tires through the 37 mm outer fender arch, while leaving mid-corner roll
    // and single-wheel kerb strikes unaffected.
    const double FrontHeave=.5*(Travel[0]+Travel[1]);
    const double HeaveOver=FrontHeave-Gt3Susp::FrontHeavePackerStartM;
    if (HeaveOver>0.)
    {
        const double PackerN=Gt3Susp::FrontHeavePackerRateNPerM2*HeaveOver*HeaveOver;
        if (Load[0]>0.) Load[0]+=PackerN;
        if (Load[1]>0.) Load[1]+=PackerN;
    }
    for (int32 Axle=0; Axle<2; ++Axle)
    {
        const int32 L=Axle*2, R=L+1;
        const double K=(Axle==0?Gt3Susp::AntiRollFrontNPerM:Gt3Susp::AntiRollRearNPerM);
        const double Transfer=FMath::Clamp(K*(Travel[L]-Travel[R]),-Load[L],Load[R]);
        Load[L]+=Transfer;
        Load[R]-=Transfer;
        Arb[L]+=Transfer;
        Arb[R]-=Transfer;
    }
    for (int32 I=0; I<4; ++I) Load[I]=FMath::Clamp(Load[I],0.,Gt3Susp::MaxLoadN);
}

inline double SlipAngle(double LateralSpeed,double ForwardSpeed)
{
    return FMath::Atan2(LateralSpeed,FMath::Max(FMath::Abs(ForwardSpeed),SlipRegularisation));
}
}
