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
// Progressive bump stop in the final 35 mm of compression.
inline constexpr double BumpStopStart=.085;        // m
inline constexpr double BumpStopRateBase=2.8e6;    // N/m^2

// [Source] Lamborghini Huracan GT3 EVO2 race coilover & Ohlins TTX36 4-way
// digressive damper package (1,300 kg GT3, 42/58 mass split, 2.40 m^2 ClA).
// Wheel rates give ~2.45-2.60 Hz ride frequency to support high-speed aero
// downforce without bottoming; 0.10 m/s shim-stack knee gives tight low-speed
// pitch/roll control with soft high-speed blow-off for kerb strike absorption.
namespace Gt3Susp
{
    inline constexpr double FrontWheelRateNPerM=76000.;    // N/m, ~2.55 Hz front ride frequency
    inline constexpr double RearWheelRateNPerM=84000.;     // N/m, ~2.45 Hz rear ride frequency
    inline constexpr double LowSpeedBumpNsPerM=6000.;      // N*s/m, Ohlins TTX36 low-speed bump
    inline constexpr double LowSpeedReboundNsPerM=8200.;   // N*s/m, Ohlins TTX36 low-speed rebound
    inline constexpr double DamperKneeMps=.10;             // m/s, shim-stack high-speed blow-off knee
    inline constexpr double HighSpeedBumpFraction=.36;     // dimensionless, high-speed bump slope ratio
    inline constexpr double HighSpeedReboundFraction=.30;  // dimensionless, high-speed rebound slope ratio
    inline constexpr double AntiRollFrontNPerM=20000.;     // N/m, front race ARB at contact patch
    inline constexpr double AntiRollRearNPerM=15500.;      // N/m, rear race ARB at contact patch
    inline constexpr double BumpStopStartM=.075;           // m, race polyurethane packer onset (45 mm left)
    inline constexpr double BumpStopRateNPerM2=4.2e6;      // N/m^2, progressive race packer stiffness
    inline constexpr double MaxLoadN=16000.;               // N, diagnostic safety ceiling (1300 kg + aero)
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
