#pragma once

#include "CoreMinimal.h"
#include "../Vehicle/TourVehicleTypes.h"
#include <type_traits>

namespace TourSound
{
static constexpr int32 MaxHeroRivals = 4;
static constexpr int32 MaxMidFieldRivals = 3;
static constexpr int32 MaxRivals = MaxHeroRivals + MaxMidFieldRivals;
static constexpr int32 MaxImpactEvents = 4;
static constexpr int32 MaxPropImpactEvents = 4;
static constexpr int32 NumWheels = 4;
static constexpr int32 SubBlockMax = 32;

// [Tuned] Wave 0 3D crossover underpass early-reflection reverb boost (+0.25 wet over 0.15 s envelope).
inline constexpr float UnderpassReverbBoostMax    = 0.25f; // dimensionless, additive wet reverb send boost inside concrete underpass
inline constexpr float UnderpassReverbEnvelopeSec = 0.15f; // s, smooth attack/release envelope time constant

// [Tuned] Wave 3 trackside barrier / concrete pit-wall close-range slapback early reflection threshold.
inline constexpr float WallSlapbackMaxDistM           = 6.0f;  // m, exact 0.0 slapback when clearance >= 6.0 m (open track)
inline constexpr float WallSlapbackMinDelayMs         = 4.0f;  // ms, minimum early-reflection tap delay (~0.7 m wall)
inline constexpr float WallSlapbackMaxDelayMs         = 18.0f; // ms, legacy close-barrier tap delay (~3.1 m wall)
inline constexpr float WallSlapbackExtendedMaxDelayMs = 64.0f; // ms, physical round-trip up to ~11.0 m wall (BufSize=4096)

// [Tuned] Wave 2D frame-rate-independent TV broadcast hard-cut symmetric crossfade half-duration (12 ms out -> snap -> 12 ms in).
inline constexpr float TvHardCutFadeSec               = 0.012f; // s, C1 raised-cosine fade-out & fade-in duration

// 8-bus lock-free submix topology feeding Master (UIAndRaceSignals bypasses vehicle limiter).
enum class EAudioBus : uint8
{
    EgoPowertrain = 0,
    RivalPowertrain = 1,
    TiresAndSurface = 2,
    BrakesAndAssists = 3,
    ImpactsAndScrapes = 4,
    AeroWind = 5,
    AmbienceReverbBus = 6,
    UIAndRaceSignals = 7,
    Count = 8
};
static constexpr int32 NumAudioBuses = static_cast<int32>(EAudioBus::Count);

// 4-channel continuous contact scrape pool (ready for Stage 3 wall/door/floor skid).
enum class EScrapeChannel : uint8
{
    LeftWall = 0,
    RightWall = 1,
    DoorRub = 2,
    UnderbodyFloorSkid = 3,
    Count = 4
};
static constexpr int32 MaxScrapeChannels = static_cast<int32>(EScrapeChannel::Count);

enum class EVehicleProfile : uint8
{
    GT3_V10                 = 0, // Lamborghini Huracan GT3 EVO2 (5.2L NA V10 + straight-cut 6-spd sequential)
    EV_SU7Ultra             = 1, // Xiaomi SU7 Ultra (tri-motor track EV + inverter + regen)
    GT3_Flat6               = 2, // Porsche 911 GT3 R (992) (4.2L NA Flat-6 + 6-spd sequential)
    GT3_V8_AMG              = 3, // Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane 90-deg V8 M159 + transaxle 6-spd)
    GT3_TurboI6_BmwM4       = 4, // BMW M4 GT3 (3.0L Twin-Turbo Inline-6 P58 + turbo spool/BOV + 6-spd sequential)
    GT3_TurboV8_McLaren720S = 5, // McLaren 720S GT3 (4.0L Twin-Turbo Flat-Plane 180-deg V8 M840T + turbo spool/BOV)
    Count                   = 6
};

FORCEINLINE bool IsGt3IceProfile(EVehicleProfile Profile)
{
    return Profile != EVehicleProfile::EV_SU7Ultra;
}

FORCEINLINE EVehicleProfile ToAudioVehicleProfile(ETourAudioProfileId Id)
{
    switch (Id)
    {
    case ETourAudioProfileId::EvSu7Ultra:            return EVehicleProfile::EV_SU7Ultra;
    case ETourAudioProfileId::Gt3Flat6Porsche992:    return EVehicleProfile::GT3_Flat6;
    case ETourAudioProfileId::Gt3V8Amg:              return EVehicleProfile::GT3_V8_AMG;
    case ETourAudioProfileId::Gt3TurboI6BmwM4:       return EVehicleProfile::GT3_TurboI6_BmwM4;
    case ETourAudioProfileId::Gt3TurboV8McLaren720S: return EVehicleProfile::GT3_TurboV8_McLaren720S;
    case ETourAudioProfileId::Gt3V10Huracan:
    default:                                         return EVehicleProfile::GT3_V10;
    }
}

enum class EImpactMaterial : uint8
{
    CarToCar = 0,     // Carbon-fiber/bodywork crunch + chassis thump + door rub
    HardBarrier = 1,  // Armco corrugated steel guardrail: sharp metallic clang + ring + rail scrape
    TyreBarrier = 2,  // Deep rubber tyre-stack muffled low-frequency thump + elastic rebound
    ConcreteWall = 3  // Concrete / pit wall: heavy dry low-mid masonry thud + coarse grit (zero metallic ring)
};

enum class EPropMaterial : uint8
{
    Cone = 0,
    MarkerBoard = 1,
    PlasticBarrier = 2,
    Debris = 3
};

enum class EStartToneKind : uint8
{
    None = 0,
    RedLightBeep = 1,  // FIA red-light cadence beep: 660 Hz fundamental (148 ms)
    LightsOutGo = 2,   // FIA lights-out launch chime: 1320 Hz fundamental (433 ms)
    CheckeredFlag = 3, // Motorsport 3-note broadcast finish chime (E5 -> B5 -> E6, ~520 ms)
    NewBestLap = 4     // Subtle 2-note Qualifying personal-best lap chime (A5 -> E6, ~260 ms)
};

// Audio 1.1 multi-zone spatial track reflection classification.
enum class ESpatialZoneKind : uint8
{
    Open            = 0, // Open track: standard clean early reflections (dry Hood/Close, ambient Far)
    ArmcoBarrier    = 1, // Close corrugated steel Armco barrier: crisp bright slapback
    ConcreteWall    = 2, // Concrete pit wall / masonry corridor: dense dry mid-band slapback
    Grandstand      = 3, // Covered spectator grandstands / pit building: broad 22-68 ms terrace reflections
    UnderpassBridge = 4, // Overhead concrete bridge / Sopraelevata / Suzuka crossover: bilateral tunnel tail
    ForestCorridor  = 5  // Dense forest canopy corridor (Spa Ardennes, Monza Royal Park, Suzuka woodland): 45-110 ms diffuse scatter + >2.8 kHz foliage absorption
};

// Audio 3.0 Wave 3.0A Pillar 2: Circuit-aware acoustic geometry venue identity (data-driven FDN topology).
enum class ECircuitAcousticId : uint8
{
    Generic             = 0, // Legacy / synthetic test default (preserves 100% pre-3.0 parity)
    SilverstoneAirfield = 1, // Flat WWII airfield: 0.78x compact early cluster, dry dispersion, gusty crosswind
    SpaArdennesValley   = 2, // Ardennes valley bowl: 1.35x late hillside cluster, warm pine-canopy absorption
    SuzukaCoastalBowl   = 3, // Coastal hillside S-curves amphitheater + 3D figure-8 crossover bridge
    MonzaRoyalPark      = 4  // Historic Royal Park masonry straight (1.05x) + Sopraelevata viaduct
};

// Audio 4.0 Wave 4.0A: Explicit 6-camera physical perspective mode aligned 1:1 with Visuals 3.2B FTourChaseCamera::EView.
// Default Legacy (0) preserves 100% bit-identical behavior for all pre-4.0A unit tests setting only Hood/Far.
enum class EAudioCameraMode : uint8
{
    Legacy  = 0,
    Close   = 1, // Behind-tailpipe exterior chase (~5.4 m)
    Far     = 2, // Distant exterior chase (~6.5 m) / TV broadcast
    Hood    = 3, // Exterior cowl / bonnet-mounted mic (over firewall/airbox, open air)
    Roof    = 4, // FIA GT3 Roof-Pod / T-Cam exterior mic above roofline (zero cabin enclosure/raindrops)
    Onboard = 5, // FIA Roll-Cage Onboard inside monocoque behind windscreen (max enclosure/conduction/cabin drops)
    Bumper  = 6  // Front nose / splitter ground-level cam (~0.32 m asphalt proximity, zero cabin enclosure/raindrops)
};

// Audio 4.0 Wave 4.0A: Playback output transducer profile (0=Headphones binaural, 1=Stereo Speakers/TV).
enum class EAudioOutputMode : uint8
{
    Headphones = 0, // Binaural micro-ITD + analytical pinna EQ + far-ear ILD head shadow
    Speakers   = 1  // Bypasses headphone micro-ITD & narrow 6.5 kHz pinna notches to eliminate room-crosstalk comb filtering
};

// Audio 4.0 Wave 4.0A: Master playback dynamic range preset (0=FullSim default, 1=LivingRoom, 2=Night).
enum class EAudioDynamicRange : uint8
{
    FullSim    = 0, // Uncompressed simulation headroom (default, bit-identical to Audio 3.0B)
    LivingRoom = 1, // Moderate broadcast dynamic range for TV / living-room speakers
    Night      = 2  // Compact late-night ceiling (-6 dBFS) with quiet-cue clarity boost
};

// Audio 4.0 Wave 4.0A: Physical acoustic perspective weights derived from EAudioCameraMode + live CameraDistM.
struct FAudioPerspectiveWeights
{
    float Enclosure = 0.f;           // [0..1] Windscreen/cabin air isolation (CabinLp, CabinRes, Rival/Wall hood atten, Tire airborne soften)
    float StructureConduction = 0.f; // [0..1] Carbon-tub structural conduction (Gearbox, Mech, Clutch, Monocoque road/packer, Tire low cond)
    float RoadProximity = 0.f;       // [0..1] Asphalt/splitter ground proximity (Bumper=1.0 -> TireRoll, Kerb, GroundSeal boost)
    float IntakeBalance = 0.f;       // [0..1] Induction / front-airbox / ITB proximity (Onboard/Hood/Bumper/Roof)
    float ExhaustRearAtten = 0.f;    // [0..1] Bulkhead attenuation of rear exhaust relative to exterior chase
    float ExteriorDist = 0.f;        // [0..1] Exterior chase distance rolloff & valley ambience coupling (Close=0..Far=1 + CameraDistM)
    float OpenWindExposure = 1.f;    // [0..1.2] Exterior open-air wind exposure (Roof max, Onboard 0)
    float CabinWindBoom = 0.f;       // [0..1] Enclosed cockpit low-frequency pressure boom (Onboard=1, Hood=0.5, Roof/Bumper=0)
    float CabinRain = 0.f;           // [0..1] Windshield raindrop modal impacts & wheel-arch water drum (Onboard=1, Hood=0.65, Roof/Bumper/Chase=0)
};

FORCEINLINE FAudioPerspectiveWeights ResolvePerspectiveWeights(
    EAudioCameraMode Mode, float LegacyHood, float LegacyFar, float CameraDistM)
{
    FAudioPerspectiveWeights W;
    const float H = FMath::Clamp(FMath::IsFinite(LegacyHood) ? LegacyHood : 0.f, 0.f, 1.f);
    const float F = FMath::Clamp(FMath::IsFinite(LegacyFar) ? LegacyFar : 0.f, 0.f, 1.f);
    const float SafeDistM = FMath::IsFinite(CameraDistM) ? FMath::Clamp(CameraDistM, 0.f, 50.f) : 0.f;
    // Continuous exterior distance blend for Close<->Far chase transitions (4.8 m Close -> 7.0 m Far).
    const float DistExt = (SafeDistM > 3.5f) ? FMath::Clamp((SafeDistM - 4.8f) / 2.2f, 0.f, 1.f) : 0.f;

    switch (Mode)
    {
    case EAudioCameraMode::Close:
        W.Enclosure           = 0.00f;
        W.StructureConduction = 0.00f;
        W.RoadProximity       = 0.05f;
        W.IntakeBalance       = 0.00f;
        W.ExhaustRearAtten    = 0.00f;
        W.ExteriorDist        = (SafeDistM > 3.5f) ? (DistExt * 0.45f) : 0.00f;
        W.OpenWindExposure    = 1.00f;
        W.CabinWindBoom       = 0.00f;
        W.CabinRain           = 0.00f;
        break;
    case EAudioCameraMode::Far:
        W.Enclosure           = 0.00f;
        W.StructureConduction = 0.00f;
        W.RoadProximity       = 0.00f;
        W.IntakeBalance       = 0.00f;
        W.ExhaustRearAtten    = 0.00f;
        W.ExteriorDist        = (SafeDistM > 3.5f) ? FMath::Lerp(0.75f, 1.00f, DistExt) : 1.00f;
        W.OpenWindExposure    = 0.88f;
        W.CabinWindBoom       = 0.00f;
        W.CabinRain           = 0.00f;
        break;
    case EAudioCameraMode::Hood:
        W.Enclosure           = 0.65f;
        W.StructureConduction = 0.82f;
        W.RoadProximity       = 0.35f;
        W.IntakeBalance       = 0.92f;
        W.ExhaustRearAtten    = 0.72f;
        W.ExteriorDist        = 0.00f;
        W.OpenWindExposure    = 0.48f;
        W.CabinWindBoom       = 0.50f;
        W.CabinRain           = 0.65f;
        break;
    case EAudioCameraMode::Roof:
        W.Enclosure           = 0.00f;
        W.StructureConduction = 0.35f;
        W.RoadProximity       = 0.15f;
        W.IntakeBalance       = 0.45f;
        W.ExhaustRearAtten    = 0.10f;
        W.ExteriorDist        = 0.12f;
        W.OpenWindExposure    = 1.15f;
        W.CabinWindBoom       = 0.00f;
        W.CabinRain           = 0.00f;
        break;
    case EAudioCameraMode::Onboard:
        W.Enclosure           = 1.00f;
        W.StructureConduction = 1.00f;
        W.RoadProximity       = 0.40f;
        W.IntakeBalance       = 1.00f;
        W.ExhaustRearAtten    = 1.00f;
        W.ExteriorDist        = 0.00f;
        W.OpenWindExposure    = 0.00f;
        W.CabinWindBoom       = 1.00f;
        W.CabinRain           = 1.00f;
        break;
    case EAudioCameraMode::Bumper:
        W.Enclosure           = 0.00f;
        W.StructureConduction = 0.25f;
        W.RoadProximity       = 1.00f;
        W.IntakeBalance       = 0.78f;
        W.ExhaustRearAtten    = 0.38f;
        W.ExteriorDist        = 0.04f;
        W.OpenWindExposure    = 0.95f;
        W.CabinWindBoom       = 0.00f;
        W.CabinRain           = 0.00f;
        break;
    case EAudioCameraMode::Legacy:
    default:
        W.Enclosure           = H;
        W.StructureConduction = H;
        W.RoadProximity       = 0.00f;
        W.IntakeBalance       = H;
        W.ExhaustRearAtten    = H;
        W.ExteriorDist        = F;
        W.OpenWindExposure    = 1.0f - H;
        W.CabinWindBoom       = H;
        W.CabinRain           = H;
        break;
    }
    return W;
}

// Wave 0 960 Hz sequential gearbox shift phase contract (matches TourUltra::EShiftAudioPhase 1:1).
enum class EShiftPhase : uint8
{
    None          = 0,
    UpshiftCut    = 1,
    UpshiftEngage = 2,
    DownshiftBlip = 3,
    DownshiftSync = 4
};

// Lock-free standing-start cue event delivered through the frame triple buffer.
struct FStartToneEvent
{
    uint32 EventId = 0; // Monotonic deduplication ID
    EStartToneKind Kind = EStartToneKind::None;
    uint8 LightIndex = 0; // 1..5 for RedLightBeep, 0 for LightsOutGo
    float Gain = 0.85f;
};

// Accumulate per-wheel contributions on the game thread. A miss contributes nothing.
struct FRoad
{
    float Contact = 0.f, Scrub = 0.f, Turf = 0.f, TurfSlip = 0.f, Loose = 0.f, Kerb = 0.f;
    // Independent brake weight feeds the brake texture layer.
    float BrakeLoad = 0.f;
    void AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio = -1.f);
};

// Spatialized collision impact event delivered lock-free through the frame triple buffer.
struct FImpactEvent
{
    uint32 EventId = 0;
    EImpactMaterial Material = EImpactMaterial::CarToCar;
    float Intensity = 0.f;      // Normalized severity [0..1]
    float Pan = 0.f;            // Listener-relative lateral pan [-1 = left, +1 = right]
    float DistanceM = 0.f;      // 3D distance from listener anchor (m)
    float Scrape = 0.f;         // Tangential sliding scrape intensity [0..1]
    float VehicleMassKg = 0.f;  // Impacted chassis mass (kg); <= 0 uses reference GT3 mass (1300 kg)
};

// Spatialized knockable-prop impact event delivered lock-free through the frame triple buffer.
struct FPropImpactEvent
{
    uint32 EventId = 0;
    EPropMaterial Material = EPropMaterial::Cone;
    float Intensity = 0.f;  // Normalized severity [0..1]
    float Pan = 0.f;        // Listener-relative lateral pan [-1 = left, +1 = right]
    float DistanceM = 0.f;  // 3D distance from listener anchor (m)
};

// Continuous sliding contact scrape telemetry for one of the 4 persistent scrape channels.
struct FScrapeContactState
{
    EImpactMaterial Material = EImpactMaterial::HardBarrier;
    float Intensity = 0.f;  // Normalized contact pressure/severity [0..1]
    float SpeedMps = 0.f;   // Tangential relative sliding velocity (m/s)
    float Pan = 0.f;        // Listener-relative lateral pan [-1 = left, +1 = right]
    float DistanceM = 2.f;  // Distance from listener anchor (m)
    bool bActive = false;
};

// Read-only per-wheel physics telemetry snapshot populated by TourModeAudio.cpp for Stages 2 & 3.
struct FWheelTelemetry
{
    // Tire contact, slip & MF6.2 3-zone/flash thermal telemetry (FL=0, FR=1, RL=2, RR=3).
    float LoadN[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float SlipAngleRad[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float SlipRatio[NumWheels] = {0.f, 0.f, 0.f, 0.f}; // Signed longitudinal slip ratio
    float EffectiveAlphaPeakDeg[NumWheels] = {7.16f, 7.16f, 7.16f, 7.16f};
    float TireTempInnerC[NumWheels] = {85.f, 85.f, 85.f, 85.f};
    float TireTempMidC[NumWheels] = {85.f, 85.f, 85.f, 85.f};
    float TireTempOuterC[NumWheels] = {85.f, 85.f, 85.f, 85.f};
    float TireFlashTempC[NumWheels] = {85.f, 85.f, 85.f, 85.f};
    float TireCarcassTempC[NumWheels] = {85.f, 85.f, 85.f, 85.f};
    float TireWear[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float KerbFraction[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float GrassFraction[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float GravelFraction[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float OffTrackFraction[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float HeightRangeM[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float WheelWetness[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float WheelWaterDepthMm[NumWheels] = {0.f, 0.f, 0.f, 0.f};     // [0..15] mm per-wheel local standing water depth
    float WheelAquaplaneRatio[NumWheels] = {0.f, 0.f, 0.f, 0.f};   // [0..1] per-wheel hydroplaning lift ratio
    float NominalLoadN[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    int8 SurfaceKind[NumWheels] = {0, 0, 0, 0}; // TourSlip::ESurfaceKind / TourTire::ESurface (0=Dry,1=Wet,2=Kerb,3=Grass,4=Gravel,5=PavedRunoff,6=PaintedLine)
    uint8 bWheelLocked[NumWheels] = {0, 0, 0, 0};
    uint8 bWheelSpinning[NumWheels] = {0, 0, 0, 0};
    uint8 CompoundKind = 0; // 0=GT3 Racing Slick, 1=SU7 Road Sport, 2=Wet Intermediate

    // Wave 1B unified per-wheel slip kinematics & normalized intensities (RFC Item 198 Section 4.1).
    float WheelOmegaRad[NumWheels]       = {0.f, 0.f, 0.f, 0.f};       // Physical wheel angular speed (rad/s)
    float WheelRadiusM[NumWheels]        = {0.34f, 0.34f, 0.34f, 0.34f}; // Effective rolling radius (m)
    float RoadSpeedMps[NumWheels]        = {0.f, 0.f, 0.f, 0.f};       // Hub longitudinal road speed (m/s)
    float VSlipLonMps[NumWheels]         = {0.f, 0.f, 0.f, 0.f};       // Signed longitudinal slip velocity (m/s)
    float VSlipLatMps[NumWheels]         = {0.f, 0.f, 0.f, 0.f};       // Signed lateral slip velocity (m/s)
    float VSlipTotalMps[NumWheels]       = {0.f, 0.f, 0.f, 0.f};       // Total contact-patch slip speed (m/s)
    float SlipPowerW[NumWheels]          = {0.f, 0.f, 0.f, 0.f};       // Frictional slip dissipation power (W)
    float BurnoutIntensity[NumWheels]    = {0.f, 0.f, 0.f, 0.f};       // Normalized [0..1] longitudinal wheelspin
    float DriftIntensity[NumWheels]      = {0.f, 0.f, 0.f, 0.f};       // Normalized [0..1] over-peak lateral drift
    float LockupIntensity[NumWheels]     = {0.f, 0.f, 0.f, 0.f};       // Normalized [0..1] braking lockup
    float GravelDustIntensity[NumWheels] = {0.f, 0.f, 0.f, 0.f};       // Normalized [0..1] gravel/grass spray

    // Per-wheel brake hydraulics, thermal & ABS solenoid valve telemetry.
    float BrakePressureBar[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float BrakeFrictionTorqueNm[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float BrakeRegenTorqueNm[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float BrakeDiscTempC[NumWheels] = {40.f, 40.f, 40.f, 40.f};
    float BrakePadTempC[NumWheels] = {40.f, 40.f, 40.f, 40.f};
    float BrakeAbsDuty[NumWheels] = {0.f, 0.f, 0.f, 0.f};
    float MaxBrakeTorqueNm[2] = {0.f, 0.f}; // [0]=front corner, [1]=rear corner full-pedal reference (0 -> profile default)
    uint8 BrakeAbsValveState[NumWheels] = {0, 0, 0, 0}; // 0=Apply, 1=Hold, 2=Dump

    // Aggregate surface, assist & underbody telemetry.
    float Wetness = 0.f;
    float KerbRibPitchM = 0.667f;
    float FloorBottomingForceN = 0.f;
    float AssistDriveCut = 0.f;
    float BrakePedal = 0.f;
    bool bBrakeAbsActive = false;
    bool bAssistTcActive = false;
    bool bValid = false;

    // Audio 1.0 read-only 960 Hz MF6.2 combined-slip, pneumatic trail, cold-graining & off-line marbles bridge.
    // Trailing POD fields with safe defaults keep all legacy unit tests 100% compatible without modification.
    float CombinedSlipNorm[NumWheels]   = {-1.f, -1.f, -1.f, -1.f}; // < 0 auto-falls back to sqrt(AlphaNorm^2 + KappaNorm^2)
    float PneumaticTrailNorm[NumWheels] = {1.f, 1.f, 1.f, 1.f};     // Normalized MF6.2 pneumatic trail [-0.25..1.0]; collapses -> 0 before peak
    float TireGrain[NumWheels]          = {0.f, 0.f, 0.f, 0.f};     // [0..1] cold tire graining state
    float TireDebris[NumWheels]         = {0.f, 0.f, 0.f, 0.f};     // [0..1] off-line rubber marbles pickup

    // Audio 1.2 read-only 960 Hz Cellasto packer/damper & brake disc material bridge (trailing POD, 100% compatible).
    float SuspTravelM[NumWheels]        = {0.f, 0.f, 0.f, 0.f};     // Suspension compression travel (m)
    float SuspVelMps[NumWheels]         = {0.f, 0.f, 0.f, 0.f};     // Damper compression velocity VcompMps (m/s)
    float BumpStopForceN[NumWheels]     = {0.f, 0.f, 0.f, 0.f};     // Cellasto bump-stop + heave packer force (N)
    uint8 BrakeDiscMaterial             = 0u;                       // TourBrakeHardware::EDiscMaterial (0=CastIron, 1=CarbonCeramic, 2=CarbonCarbon)
};

// Listener-relative telemetry for a single nearby rival car in the closest-N spatial pool.
struct FRivalFrame
{
    int32 CarIndex = -1;
    EVehicleProfile Profile = EVehicleProfile::GT3_V10;
    float DistanceM = 1000.f;   // 3D distance from ego anchor (m)
    float Pan = 0.f;            // Right projection in [-1, +1]
    float FrontDot = 0.f;       // ListenerForward dot DirToRival in [-1, +1] (+1 ahead, -1 behind)
    float ExhaustDot = 0.f;     // RivalForward dot DirToRival in [-1, +1] (+1 behind exhaust, -1 facing nose)
    float RadialVelMps = 0.f;   // Closing velocity (m/s): >0 approaching, <0 receding
    float SpeedKph = 0.f;
    float Rpm = 950.f;
    float RedlineRpm = 8200.f;
    float Throttle = 0.f;
    int32 Gear = 0;
    bool bPhysicsGearbox = false;
    float PhysicsShiftCut = 0.f;
    float PhysicsBlip = 0.f;
    bool bPhysicsLimiter = false;
    // Optional normalized turbo boost override [0..1]; < 0 uses internal physical spool model for TT profiles.
    float TurboBoost = -1.f;
    float MotorRpm = 0.f;
    float MotorLoad = 0.f;
    float RegenLoad = 0.f;
    float TireScrub = 0.f;
    float Kerb = 0.f;
    // Additive underpass early-reflection reverb boost [0..UnderpassReverbBoostMax] routed into AmbienceReverbBus (TV mode).
    float UnderpassBoost = 0.f;
    // Wave 0 dynamic rain rival wake spray & puddle burst inputs (default-zero POD).
    float WetSpray = 0.f;      // [0..1] rival tire/diffuser wake spray intensity
    float PuddleDepthMm = 0.f; // [0..15] mm rival max wheel puddle depth
    // Wave 0 GT3 powertrain telemetry & exhaust backfire event contract (downward-compatible POD).
    float EngineTorqueNorm = -1.f;  // < 0 legacy throttle proxy; >= 0 normalized CombTorqueNm / PeakTorqueNm
    uint8 ShiftPhase = 0u;          // TourSound::EShiftPhase (0=None,1=UpshiftCut,2=UpshiftEngage,3=DownshiftBlip,4=DownshiftSync)
    uint32 ShiftEventCounter = 0u;  // Monotonic physical dog-ring shift completion counter
    uint32 BackfireEventId = 0u;    // Monotonic TourExhaustBackfire Option A flame detonation ID (0 = none / EV)
    // Audio 3.0 Wave 3.0B Pillars 4-5: Elevation binaural cue, zero-ray geometric occlusion,
    // and close rival brake squeal / lockup / off-track gravel-grass spray (0-default POD safe).
    float ElevationDot = 0.f;       // ListenerUp dot DirToRival in [-1, +1] (+1 overhead e.g. Suzuka overpass)
    float Occlusion = 0.f;          // [0..1] deterministic analytic crest/overpass/wall/car-body occlusion
    float BrakeSqueal = 0.f;        // [0..1] Hero rival cast-iron brake squeal intensity (< 45 m)
    float Lockup = 0.f;             // [0..1] Hero rival braking lockup howl intensity (< 45 m)
    float OffTrackSpray = 0.f;      // [0..1] Hero rival gravel/grass off-track spray intensity (< 45 m)
    // Audio 4.0 Wave 4.0A: Per-Hero-rival local trackside barrier/wall slapback clearance (default 100 m = 0-cost bypass).
    float WallDistM = 100.f;        // m, nearest wall clearance at rival car (< 10 m activates local wall slap)
    float WallPan = 0.f;            // [-1..+1] listener-relative stereo pan of the rival's reflecting wall
};
static_assert(std::is_trivially_copyable_v<FWheelTelemetry>, "TourSound::FWheelTelemetry must remain lock-free POD");
static_assert(std::is_trivially_copyable_v<FRivalFrame>, "TourSound::FRivalFrame must remain lock-free POD");

// Audio 3.0 Wave 3.0B Pillar 5: Aggregated distant pack field summary for cars #8..#N (< 250 m).
// Strictly 0-default POD (zero CPU & exact 0 output when CarCount == 0).
struct FDistantPackBedFrame
{
    uint8 CarCount = 0u;        // Number of distant cars beyond MaxRivals (#8..#N) within 250 m
    float Energy = 0.f;         // Distance-weighted acoustic energy sum [0..2.5]
    float Pan = 0.f;            // Energy-weighted stereo pan [-1..+1]
    float MeanRpm = 5200.f;     // Energy-weighted mean RPM
    float MeanLoad = 0.5f;      // Energy-weighted mean load [0..1]
    float MeanDistM = 85.f;     // Energy-weighted mean distance (m)
    float MeanWetSpray = 0.f;   // Energy-weighted wet wake spray [0..1]
    // Audio 4.0 Wave 4.0A: Split left/right flanking energy preserves wide stereo when distant pack flanks both sides (0 = legacy Pan fallback).
    float EnergyL = 0.f;        // Distance-weighted left-flank acoustic energy [0..2.5]
    float EnergyR = 0.f;        // Distance-weighted right-flank acoustic energy [0..2.5]
};
static_assert(std::is_trivially_copyable_v<FDistantPackBedFrame>, "TourSound::FDistantPackBedFrame must remain lock-free POD");

// Lock-free POD audio control frame passed through TTripleBuffer<FFrame> (zero heap allocation).
struct FFrame
{
    FRoad Road;
    EVehicleProfile Profile = EVehicleProfile::GT3_V10;
    float SpeedKph = 0.f, Rpm = 950.f, Throttle = 0.f, ForwardG = 0.f;
    float RedlineRpm = 8200.f;
    int32 Gear = 0;
    float Hood = 0.f, Far = 0.f;
    float Master = 1.f, Engine = 1.f, Wind = 1.f, Tires = 1.f;
    float Rivals = 1.0f, Impacts = 0.90f, StartLights = 0.85f;
    float Brakes = 1.0f, Ambience = 1.0f;
    // Additive early-reflection reverb boost inside a 3D crossover / overhead-bridge concrete underpass [0..UnderpassReverbBoostMax].
    float UnderpassReverbBoost = 0.f;
    float UnderpassAttackSec = UnderpassReverbEnvelopeSec;
    float UnderpassReleaseSec = UnderpassReverbEnvelopeSec;
    // Wave 3 / Monza: Nearest trackside barrier/wall clearance (m, >= WallMaxDistM -> exact 0.0 open track) & side pan [-1..+1].
    float WallDistanceM = 100.f;
    float WallPan = 0.f;
    float WallMaxDistM = WallSlapbackMaxDistM;
    float WallReflScale = 1.f;
    // Optional per-bus diagnostic mute/solo bitmasks (bit N = EAudioBus(N)) & linear trim multipliers.
    uint16 BusMuteMask = 0;
    uint16 BusSoloMask = 0;
    float BusTrim[NumAudioBuses] = {1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f};
    // Optional post-finish warm 1st-order LPF on summed vehicle buses 0..6 (0 = 20 kHz bypassed, 1 = 2.0 kHz warm glass).
    float VehicleLpfAlpha = 0.f;
    uint32 ResetId = 0;
    // Monotonic TV broadcast camera hard-cut ID consumed on the audio thread for frame-rate-independent 12 ms symmetric cuts.
    uint32 TvCameraCutId = 0;
    // Physics-driven GT3 gearbox/limiter state (false on legacy/presentation timing).
    bool bPhysicsGearbox = false;
    float PhysicsShiftCut = 0.f;
    float PhysicsBlip = 0.f;
    bool bPhysicsLimiter = false;
    // Optional normalized turbo boost override [0..1]; < 0 uses internal physical spool model for TT profiles.
    float TurboBoost = -1.f;
    // Live EV tri-motor telemetry (used by EV_SU7Ultra profile).
    float MotorRpm = 0.f;    // Mean tri-motor rotor RPM (0..27200)
    float MotorLoad = 0.f;   // Normalized traction power [0..1]
    float RegenLoad = 0.f;   // Normalized regenerative braking power [0..1]
    // Multi-car 3D spatial rival pool (closest N non-focused cars) & collision/prop impact queues.
    uint8 NumRivals = 0;
    FRivalFrame RivalSlots[MaxRivals];
    uint8 NumImpacts = 0;
    FImpactEvent ImpactEvents[MaxImpactEvents];
    uint8 NumPropImpacts = 0;
    FPropImpactEvent PropImpactEvents[MaxPropImpactEvents];
    FStartToneEvent StartToneEvent;
    // Continuous scrape contact channels (LeftWall, RightWall, DoorRub, UnderbodyFloorSkid).
    FScrapeContactState ScrapeContacts[MaxScrapeChannels];
    // Read-only per-wheel tire/thermal/brake/ABS/surface/floor telemetry bridge.
    FWheelTelemetry Wheel;
    // Wave 0 dynamic rain & 3D overhead occlusion soundscape inputs (default-zero POD; 0 = exact dry bypass).
    float RainIntensity = 0.f;                  // [0..1] global rainfall intensity
    float EgoRainOcclusion = 0.f;               // [0..1] 3D overhead bridge roof occlusion at ego car
    float ListenerRainOcclusion = 0.f;          // [0..1] 3D overhead bridge occlusion at active listener
    float TrackWetnessGlobal = 0.f;             // [0..1] global track surface wetness baseline
    float RainWindSpeedMps = 0.f;               // [0..30] m/s ambient rain wind speed
    uint8 bTvBroadcast = 0u;                    // 0/1 explicit TV Director broadcast mode flag
    uint8 bPerWheelWetnessAuthoritative = 0u;   // 0/1 when 1, per-wheel WheelWetness[I] is authoritative (no GlobalWet Max)
    // Item 458 M8: Subtle distant thunder roll event synced to in-cloud sheet lightning (0 = silent, 0 dry cost).
    uint32 ThunderEventId = 0u;                 // Monotonic distant thunder event ID (0 = none)
    float ThunderIntensity = 0.f;               // [0..1] subtle distant thunder roll strength
    float ThunderPan = 0.f;                     // [-1..+1] distant storm azimuth stereo pan
    // Wave 0 960 Hz GT3 powertrain telemetry & exhaust backfire event contract (downward-compatible POD;
    // negative sentinels preserve legacy fallback; SU7 Ultra EV keeps defaults untouched).
    float EngineTorqueNorm = -1.f;              // < 0 legacy fallback; >= 0 normalized net combustion torque (CombTorqueNm / PeakTorqueNm)
    float SignedDrivelineTorqueNorm = 0.f;      // [-1..+1] signed gearbox input torque (ClutchTorqueNm / PeakTorqueNm: +drive/0 open/-overrun)
    float EngineThrottleActual = -1.f;          // < 0 legacy fallback to Throttle; >= 0 electronic throttle body opening [0..1]
    float ClutchEngagement = 1.f;               // [0..1] race clutch engagement (0 = neutral/launch-hold/downshift-blip, 1 = locked)
    float ShaftRpm = 0.f;                       // Gearbox input shaft synchronous RPM reflected to crankshaft
    float RpmRatePerSec = 0.f;                  // Instantaneous physical d(RPM)/dt for audio subframe extrapolation
    uint8 ShiftPhase = 0u;                      // TourSound::EShiftPhase (0=None,1=UpshiftCut,2=UpshiftEngage,3=DownshiftBlip,4=DownshiftSync)
    float ShiftPhaseProgress = 0.f;             // [0..1] normalized progress within active ShiftPhase
    uint32 ShiftEventCounter = 0u;              // Monotonic physical dog-ring shift completion counter
    uint8 bTcIgnitionCutPulse = 0u;             // 0/1 Bosch MS6.4 TC1/TC2 discrete ignition-cut pulse flag
    float TcDriveCut = 0.f;                     // [0..1] aggregate traction-control drive torque cut fraction
    uint32 BackfireEventId = 0u;                // Monotonic TourExhaustBackfire Option A flame detonation ID (0 = none / EV)
    uint8 BackfireTriggerKind = 0u;             // TourExhaustBackfire::ETriggerKind cast to uint8 (0=None..4=LimiterCutPop)
    float BackfireIntensity = 0.f;              // Option A detonation intensity scale for 1:1 audio external crack overlay
    // Audio 1.1 multi-zone spatial track reflection zone (default Open preserves legacy behavior 1:1).
    ESpatialZoneKind SpatialZone = ESpatialZoneKind::Open;
    // Audio 1.2 read-only 960 Hz dynamic aero & mechanical LSD bridge (trailing POD, 100% compatible).
    float AeroDraft = 0.f;             // [0..1] multi-car slipstream draft strength
    float AeroYawRad = 0.f;            // Aerodynamic sideslip yaw angle (rad)
    float AeroRideHeightFrontM = 0.10f;// Live front splitter ride height (m)
    float LsdLockTorqueNorm = 0.f;     // Normalized Drexler 1.5-way LSD lock torque [0..1]
    // Audio 1.3 read-only Physics 1.4 elastic driveline, chassis stiffness, exhaust thermal & Rain v2.1 bridge
    // (trailing POD with safe backward-compatible defaults; 0 impact on legacy tests or SU7 EV dry baseline).
    float DrivelineTwistRad = 0.f;     // rad, Physics 1.4 Zener half-shaft/mount elastic twist angle
    float DrivelineTwistVelRadS = 0.f; // rad/s, Physics 1.4 Zener elastic twist angular velocity
    float ExhaustHeat = -1.f;          // < 0 legacy fallback; [0..1] live TourExhaustBackfire thermal state
    float ChassisStiffnessNorm = 0.f;  // <= 0 profile fallback; normalized ChassisTorsionalStiffnessNmPerDeg / 35000
    float DraftSprayExposure = 0.f;    // [0..1] Rain v2.1 TourWeatherSubsystem slipstream windshield spray exposure
    float WindGustAlpha = 0.f;         // [0..1] Rain v2.1 TourWeatherSubsystem synchronized storm gust envelope
    // Audio 2.0 Wave 2.0-A: Physics 1.6 damage, real all-weather wind/density & independent dual-side wall clearance
    // (trailing POD with safe bypass defaults -> 0 regression on legacy tests & SU7 EV dry baseline).
    float DamageFrontAero = 0.f;       // [0..1] Physics 1.6 front splitter/aero damage
    float DamageRearAero = 0.f;        // [0..1] Physics 1.6 rear wing/diffuser aero damage
    float DamageCornerSusp[NumWheels] = {0.f, 0.f, 0.f, 0.f}; // [0..1] FL, FR, RL, RR corner suspension damage
    float RelativeAirSpeedMps = -1.f;  // < 0 falls back to SpeedKph/3.6; >= 0 true |v_car - v_wind| (m/s)
    float AmbientCrosswindMps = 0.f;   // m/s, car-frame +Y lateral crosswind velocity
    float AirDensityRatio = 1.0f;      // dimensionless, live rho / 1.225 (ISA sea level = 1.0)
    float LeftWallDistanceM = -1.f;    // < 0 legacy WallDistanceM/WallPan fallback; >= 0 independent left wall clearance (m)
    float RightWallDistanceM = -1.f;   // < 0 legacy WallDistanceM/WallPan fallback; >= 0 independent right wall clearance (m)
    // Audio 2.1 Pillar B: Read-only continuous camera-relative geometry for 3-point vehicle radiation
    // (0-default preserves 100% legacy binary Hood/Far behavior on existing tests).
    float CameraYawRelRad = 0.f;       // rad, 0=behind car looking forward, +/-PI=Look-Back, +/-PI/2=side orbit
    float CameraDistM = 0.f;           // m, <= 0 falls back to legacy Hood/Far perspective flags
    // Audio 3.0 Wave 3.0A Pillar 2: Circuit-aware venue acoustics, continuous multi-zone blend weights,
    // Suzuka 3D overhead bridge rumble & living trackside crowd/air modulation (trailing POD, 0-default safe).
    ECircuitAcousticId CircuitAcousticId = ECircuitAcousticId::Generic;
    uint8 bHasMultiZoneWeights = 0u;   // 0 = legacy SpatialZone enum fallback; 1 = continuous blend weights below
    float ZoneWallWeight = 0.f;        // [0..1] close barrier / concrete pit wall reflection weight
    float ZoneGrandstandWeight = 0.f;  // [0..1] covered grandstand terrace reflection weight
    float ZoneForestWeight = 0.f;      // [0..1] dense woodland canopy scatter weight
    float ZoneUnderpassWeight = 0.f;   // [0..1] overhead concrete bridge / underpass weight
    float ZoneValleyWeight = 0.f;      // [0..1] open hillside / valley acoustic bowl weight
    float OverheadTrafficRumble = 0.f; // [0..1] Suzuka crossover overhead bridge deck rumble (rival dZ > 4m, XY < 25m)
    float GrandstandCrowdExcite = 0.f; // [0..1] subtle pack-passage crowd energy near covered grandstands
    // Audio 3.0 Wave 3.0B Pillar 5: Scalable 12+ car distant pack field bed summary (#8..#N within 250 m).
    FDistantPackBedFrame DistantPackBed;
    // Audio 4.0 Wave 4.0A: 6-camera physical perspective mode, Headphones vs. Speakers output mode, and Dynamic Range preset.
    // Zero-defaults (Legacy / Headphones / FullSim) guarantee 100% bit-identical parity on all pre-4.0A tests.
    EAudioCameraMode CameraMode = EAudioCameraMode::Legacy;
    uint8 AudioOutputMode = 0u;    // TourSound::EAudioOutputMode (0=Headphones, 1=Speakers)
    uint8 AudioDynamicRange = 0u;  // TourSound::EAudioDynamicRange (0=FullSim, 1=LivingRoom, 2=Night)
};
static_assert(std::is_trivially_copyable_v<FFrame>, "TourSound::FFrame must remain lock-free POD");

// A constant-peak bandpass filter. Coefficients depend only on the device sample rate.
struct FBand
{
    float A = 0.f, B = 0.f, C = 0.f, X1 = 0.f, X2 = 0.f, Y1 = 0.f, Y2 = 0.f;
    void Tune(float Rate, float Hz, float Q);
    void Reset() { X1 = X2 = Y1 = Y2 = 0.f; }
    FORCEINLINE float Tick(float Input)
    {
        const float Y = A * (Input - X2) + B * Y1 + C * Y2;
        X2 = X1;
        X1 = Input;
        Y2 = Y1;
        Y1 = Y;
        return Y;
    }
};

// Real-time stereo level & loudness telemetry for a single audio bus or Master.
struct FBusMeterSnapshot
{
    float RmsL = 0.f;
    float RmsR = 0.f;
    float PeakL = 0.f;
    float PeakR = 0.f;
    float MomentaryLufs = -120.f;
    float LimiterGain = 1.f;
    bool bMuted = false;
    bool bSolo = false;
};

// Lock-free diagnostic snapshot published by the audio thread for tour.Audio.DebugMeters & tests.
struct FAudioMetersSnapshot
{
    FBusMeterSnapshot Bus[NumAudioBuses];
    FBusMeterSnapshot Master;
    uint64 OneShotTriggers = 0;
    uint64 OneShotSteals = 0;
    uint64 OneShotDrops = 0;
    uint64 RenderedBlocks = 0;
    uint64 RenderedFrames = 0;
    int32 ActiveOneShots = 0;
    int32 ActiveScrapes = 0;
    int32 ActiveRivals = 0;
    int32 ActiveHeroRivals = 0;
    float LastBlockCpuUs = 0.f;
    float AvgBlockCpuUs = 0.f;
    float PeakBlockCpuUs = 0.f;
    float LastMudCarveDb = 0.f;
    float MasterLimiterGain = 1.f;
};

FORCEINLINE const TCHAR* AudioBusName(EAudioBus Bus)
{
    switch (Bus)
    {
    case EAudioBus::EgoPowertrain:     return TEXT("EgoPowertrain");
    case EAudioBus::RivalPowertrain:   return TEXT("RivalPowertrain");
    case EAudioBus::TiresAndSurface:   return TEXT("TiresAndSurface");
    case EAudioBus::BrakesAndAssists:  return TEXT("BrakesAndAssists");
    case EAudioBus::ImpactsAndScrapes: return TEXT("ImpactsAndScrapes");
    case EAudioBus::AeroWind:          return TEXT("AeroWind");
    case EAudioBus::AmbienceReverbBus: return TEXT("AmbienceReverbBus");
    case EAudioBus::UIAndRaceSignals:  return TEXT("UIAndRaceSignals");
    default:                           return TEXT("Unknown");
    }
}
}
