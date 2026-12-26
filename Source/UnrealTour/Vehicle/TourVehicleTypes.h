#pragma once

#include "CoreMinimal.h"

// Orthogonal multi-vehicle identity, class, drivetrain, audio profile, and wheel-layout POD types.
// Zero project dependencies so Physics, Audio, Vehicle, Track, HUD, and Menu share exact enums
// without circular header dependencies.

// 1. Unique Vehicle Identity (ordered catalogue key; Su7Ultra=0, HuracanGt3=1 preserved!).
enum class ETourVehicleId : uint8
{
    Su7Ultra       = 0,
    HuracanGt3     = 1,
    Porsche992Gt3R = 2,
    Count          = 3,

    // Backward-compatible enumerator aliases matching legacy TourVehicleRegistry::EKind.
    SU7Ultra   = Su7Ultra,
    HuracanGT3 = HuracanGt3,
};

// 2. Regulatory / Racing Class (drives FIA rules, HUD layout, Settings gating, AI pack matching).
enum class ETourVehicleClass : uint8
{
    EvTrack = 0, // Road/track electric hyper-saloon (Xiaomi SU7 Ultra)
    Gt3     = 1, // Homologated FIA GT3 race car (Huracan GT3 EVO2, Porsche 911 GT3 R 992, ...)
};

// 3. Drivetrain & Engine Architecture (drives physics defaults, telemetry badges, technical specs).
enum class ETourDrivetrainLayout : uint8
{
    AwdEv     = 0, // Tri-motor AWD EV (no gearbox, regen + electric torque vectoring)
    MidV10    = 1, // Mid-rear NA V10 RWD 6-spd sequential (Lamborghini Huracan GT3 EVO2)
    RearFlat6 = 2, // Rear-mounted NA Flat-6 RWD 6-spd sequential (Porsche 911 GT3 R 992)
    FrontMidV8 = 3, // Reserved future front-mid V8 RWD FIA GT3 architecture
};

// 4. Acoustic Profile ID (1:1 mapping into TourSound::EVehicleProfile / FEngineAudioProfile table).
enum class ETourAudioProfileId : uint8
{
    Gt3V10Huracan      = 0, // Matches TourSound::EVehicleProfile::GT3_V10
    EvSu7Ultra         = 1, // Matches TourSound::EVehicleProfile::EV_SU7Ultra
    Gt3Flat6Porsche992 = 2, // Matches TourSound::EVehicleProfile::GT3_Flat6
    Count              = 3,
};

FORCEINLINE bool IsValidVehicleId(ETourVehicleId Id)
{
    return static_cast<uint8>(Id) < static_cast<uint8>(ETourVehicleId::Count);
}

FORCEINLINE int32 VehicleIdIndex(ETourVehicleId Id)
{
    return IsValidVehicleId(Id) ? static_cast<int32>(Id) : 0;
}

FORCEINLINE bool IsGt3VehicleClass(ETourVehicleClass Class)
{
    return Class == ETourVehicleClass::Gt3;
}

// Chassis-local dimensions in cm. Shared by contact rays, steering, visual hubs and AO.
// Supports optional staggered rear half-track and rear rolling radius (<= 0 falls back to front).
struct FTourWheelLayout
{
    double Front = 155.;
    double Rear = 145.;
    double HalfTrack = 85.;
    double Radius = 36.;
    double HalfTrackRear = 0.;
    double RadiusRear = 0.;

    double Base() const { return Front + Rear; }
    double HalfTrackFor(int32 I) const { return (I >= 2 && HalfTrackRear > 0.) ? HalfTrackRear : HalfTrack; }
    double RadiusFor(int32 I) const { return (I >= 2 && RadiusRear > 0.) ? RadiusRear : Radius; }
    FVector Axle(int32 I) const { return FVector(I < 2 ? Front : -Rear, (I % 2 ? 1. : -1.) * HalfTrackFor(I), 0.); }
    FVector Hub(int32 I) const { return Axle(I) + FVector(0., 0., RadiusFor(I) - 50.); }
};

inline constexpr FTourWheelLayout SU7Layout{155., 145., 85., 36.};
inline constexpr FTourWheelLayout KestrelLayout{140., 130., 82., 34.};
// Lamborghini Huracan GT3 EVO2 (Docs/GT3Vehicle/Vehicle.md): 2,650 mm wheelbase,
// 42/58 weight split, 34 cm normalized rolling radius, 79.92 cm half track.
inline constexpr FTourWheelLayout GT3Layout{153.7, 111.3, 79.92, 34.0};
// Porsche 911 GT3 R (992) (Docs/Vehicles/Porsche992GT3R/Model-Spec.md): 2,519 mm wheelbase,
// 39/61 rear-engine weight split, 34 cm rolling radius, 81.50 cm half track (163.00 cm track).
inline constexpr FTourWheelLayout Porsche992GT3RLayout{153.66, 98.24, 81.50, 34.0};
