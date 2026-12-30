#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
// =============================================================================
// Audio 1.2 Pillar 2, 3 & 4: Chassis Suspension/Packer, Brake Material Profiles,
// Splitter/Skidblock Slap, Driveline/Clutch/Monocoque & 4-Layer Dynamic Aero
// Pure constexpr POD header (0 heap alloc, SI units + [Real/Acoustic] tags).
// =============================================================================

namespace SuspensionAcoustics
{
// [Real/Acoustic] Physics 1.3 Cellasto polyurethane bump-stop & heave-packer thresholds (N).
inline constexpr float PackerOnsetForceN       = 450.0f;   // N, zero-cost idle bypass below onset
inline constexpr float PackerFullForceN        = 9200.0f;  // N, Eau Rouge 3.1G / sausage kerb peak
inline constexpr float PackerRiseDeltaN        = 280.0f;   // N/sub-block, impact impulse trigger threshold

// Carbon-monocoque structural modal frequencies excited by Cellasto packer compression (Hz).
inline constexpr float FrontPackerBodyHz       = 76.0f;    // Hz, front carbon footwell/bulkhead mode (58-95 Hz)
inline constexpr float FrontPackerBodyQ        = 0.78f;    // heavily damped Cellasto elastomer (broadband thud)
inline constexpr float FrontPackerHarmHz       = 148.0f;   // Hz, front tub 2nd harmonic
inline constexpr float FrontPackerHarmQ        = 0.95f;
inline constexpr float RearPackerBodyHz        = 58.0f;    // Hz, rear carbon bulkhead/engine-bay mode (42-74 Hz)
inline constexpr float RearPackerBodyQ         = 0.75f;
inline constexpr float RearPackerHarmHz        = 114.0f;   // Hz, rear tub 2nd harmonic
inline constexpr float RearPackerHarmQ         = 1.35f;

inline constexpr float PackerImpulseDecaySec   = 0.056f;   // s, damped carbon-monocoque structural ringdown
inline constexpr float PackerSustainSmoothHz   = 26.0f;    // 1/s, continuous heavy-compression groan smoothing
inline constexpr float PackerMasterGain        = 0.82f;    // dimensionless, calibrated below 0.885 peak ceiling
inline constexpr float PackerSustainGain       = 0.28f;    // dimensionless, sustained 3.1G compression body weight
inline constexpr float PackerHoodConductBoost  = 0.58f;    // +4.0 dB structural conduction in Hood/Cockpit view

// [Real/Acoustic] High-speed race damper bypass-valve fluid velocity thresholds (m/s).
inline constexpr float DamperVelOnsetMps       = 0.40f;    // m/s, zero-cost idle bypass below 0.40 m/s
inline constexpr float DamperVelFullMps        = 1.55f;    // m/s, full kerb/compression blow-off velocity
inline constexpr float DamperValveHzL          = 1340.0f;  // Hz, left corner high-speed valve fluid hiss
inline constexpr float DamperValveHzR          = 1490.0f;  // Hz, right corner detuned valve fluid hiss
inline constexpr float DamperValveQ            = 1.60f;
inline constexpr float DamperValveGain         = 0.20f;
inline constexpr float DamperValveDecaySec     = 0.032f;   // s
}

// =============================================================================
// Audio 3.0 Wave 3.0A Pillar 3: Unified 4-Corner Carbon-Tub Monocoque Road
// Tactility (45-220 Hz) — continuous SuspVelMps, HeightRangeM micro-roughness,
// painted white-line strips (SurfaceKind == 6) & crest unload rebound.
// =============================================================================
namespace MonocoqueRoadAcoustics
{
inline constexpr float MinSpeedKph             = 3.0f;     // km/h, exact 0.0 bypass at standstill
inline constexpr float FullSpeedKph            = 45.0f;    // km/h
inline constexpr float SuspVelOnsetMps         = 0.06f;    // m/s, continuous road undulation onset
inline constexpr float SuspVelFullMps          = 0.48f;    // m/s, brisk circuit bump saturation
inline constexpr float MicroRoughnessOnsetM    = 0.002f;   // m (2 mm), glass-smooth floor
inline constexpr float MicroRoughnessFullM     = 0.025f;   // m (25 mm), coarse/broken asphalt crown
inline constexpr float LowModeHz[4]            = { 64.0f,  68.0f,  54.0f,  58.0f };  // FL, FR, RL, RR carbon tub fundamental
inline constexpr float MidModeHz[4]            = {155.0f, 164.0f, 132.0f, 140.0f };  // FL, FR, RL, RR 2nd structural mode
inline constexpr float LowModeQ                = 1.55f;
inline constexpr float MidModeQ                = 1.85f;
inline constexpr float LowModeWeight           = 0.86f;
inline constexpr float MidModeWeight           = 0.52f;
inline constexpr float RoadRoughnessMasterGain = 0.74f;    // calibrated for >= +3 dB rough vs smooth contrast
inline constexpr float HoodConductionBoost     = 1.48f;    // +3.4 dB tub structural coupling in Hood/Cockpit
inline constexpr float ChaseConductionScale    = 0.72f;    // Chase exterior radiation balance
inline constexpr float SmoothAtkRateHz         = 44.0f;    // 1/s
inline constexpr float SmoothRelRateHz         = 18.0f;    // 1/s
inline constexpr float DriveSaturation         = 1.25f;

// Painted white-line / track-edge strip buzz (SurfaceKind == 6)
inline constexpr float PaintedLineHz[4]        = {340.0f, 365.0f, 300.0f, 322.0f };
inline constexpr float PaintedLineQ            = 2.15f;
inline constexpr float PaintedLineGain         = 0.36f;

// Crest unload suspension top-out / rebound thump (Eau Rouge / Schwedenkreuz crests)
inline constexpr float CrestReboundVelThreshMps = -0.18f;  // m/s (negative = rapid wheel extension/unload)
inline constexpr float CrestLoadDropThresh     = 0.22f;    // normalized Fz/Fz_nom sudden unload
inline constexpr float CrestReboundDecaySec    = 0.048f;   // s
inline constexpr float CrestReboundGain        = 0.44f;
}

// =============================================================================
// Brake Disc & Pad Material Acoustic Profile (Cast-Iron GT3 vs Carbon-Ceramic SU7)
// =============================================================================
struct FBrakeMaterialAcousticProfile
{
    // Low-speed caliper/pad stick-slip groan (75-220 Hz, hairpin exit & pit lane 2-65 km/h).
    float LowGroanMinKph        = 1.5f;   // km/h
    float LowGroanPeakLoKph     = 5.0f;   // km/h
    float LowGroanPeakHiKph     = 42.0f;  // km/h
    float LowGroanFadeOutKph    = 72.0f;  // km/h (strictly 0.0 at 140 km/h -> Stage2 ABS <250 Hz clean!)
    float LowGroanHz0L          = 112.0f; // Hz
    float LowGroanHz1L          = 182.0f; // Hz
    float LowGroanHz0R          = 118.0f; // Hz
    float LowGroanHz1R          = 190.0f; // Hz
    float LowGroanQ             = 2.6f;
    float LowGroanGain          = 0.56f;
    float LowGroanStickHz       = 22.0f;  // Hz, stochastic stick-slip modulation band

    // [Real/Acoustic] Thermal Brake Squeal Window (C):
    //   - Cast-Iron FIA GT3 (Pagid RSL / Brembo RB340): silent at unheated ambient <=48 C,
    //     peaks crisp in cold-to-mid 55-290 C window, converges in golden 320-560 C race window,
    //     rises dry & higher-pitched in >640 C thermal fade!
    //   - Carbon-Ceramic SU7 Ultra: warm, smooth, near-silent until >320 C track heat.
    float SquealRampLoC         = 48.0f;  // C (45 C ambient stays 0.0 -> preserves Stage2 45C vs 320C parity!)
    float SquealRampHiC         = 64.0f;  // C (70 C cold out-lap T1 reaches full crisp metallic squeal!)
    float SquealHotStartC       = 330.0f; // C, start of golden thermal bite convergence
    float SquealHotFullC        = 500.0f; // C, peak golden thermal window
    float SquealHotFloorMul     = 0.54f;  // dimensionless, converged squeal factor in golden window
    float SquealOverheatStartC  = 620.0f; // C, thermal fade onset
    float SquealOverheatFullC   = 760.0f; // C, dry overheated fade
    float SquealOverheatMul     = 0.90f;  // dimensionless, dry harsh fade factor
    float SquealOverheatPitch   = 0.11f;  // +11% pitch rise when overheated
    float SquealGainScale       = 1.00f;
    float SquealBaseHzL0        = 3450.0f;
    float SquealBaseHzL1        = 5180.0f;
    float SquealBaseHzR0        = 3560.0f;
    float SquealBaseHzR1        = 5040.0f;
    float SquealQ0              = 14.5f;
    float SquealQ1              = 16.5f;

    // Slotted-disc aerodynamic whir stochastic jitter (removes pure-sine periodicity).
    float WhirJitterLpHz        = 28.0f;  // Hz
    float WhirJitterDepth       = 0.34f;
    float WhirSineDepth         = 0.11f;  // reduced from 0.16 pure sine, modulated by stochastic jitter
};

inline constexpr FBrakeMaterialAcousticProfile GetBrakeMaterialProfile(
    uint8 DiscMaterial, TourSound::EVehicleProfile VehicleProfile)
{
    // FIA GT3 Slotted Cast-Iron Rotor + Sintered Metal Racing Pads (Pagid RSL / Brembo RB340)
    constexpr FBrakeMaterialAcousticProfile CastIronGt3 = {
        /*LowGroanMinKph*/       1.5f,
        /*LowGroanPeakLoKph*/    5.0f,
        /*LowGroanPeakHiKph*/    44.0f,
        /*LowGroanFadeOutKph*/   74.0f,
        /*LowGroanHz0L*/         112.0f,
        /*LowGroanHz1L*/         182.0f,
        /*LowGroanHz0R*/         118.0f,
        /*LowGroanHz1R*/         191.0f,
        /*LowGroanQ*/            2.45f,
        /*LowGroanGain*/         1.65f,
        /*LowGroanStickHz*/      24.0f,
        /*SquealRampLoC*/        48.0f,
        /*SquealRampHiC*/        64.0f,
        /*SquealHotStartC*/      330.0f,
        /*SquealHotFullC*/       500.0f,
        /*SquealHotFloorMul*/    0.54f,
        /*SquealOverheatStartC*/ 620.0f,
        /*SquealOverheatFullC*/  760.0f,
        /*SquealOverheatMul*/    0.90f,
        /*SquealOverheatPitch*/  0.11f,
        /*SquealGainScale*/      1.00f,
        /*SquealBaseHzL0*/       3450.0f,
        /*SquealBaseHzL1*/       5180.0f,
        /*SquealBaseHzR0*/       3560.0f,
        /*SquealBaseHzR1*/       5040.0f,
        /*SquealQ0*/             14.5f,
        /*SquealQ1*/             16.5f,
        /*WhirJitterLpHz*/       28.0f,
        /*WhirJitterDepth*/      0.28f,
        /*WhirSineDepth*/        0.16f
    };

    // Xiaomi SU7 Ultra Silicon-Carbide Carbon-Ceramic Disc (warm, refined, low-squeal street-track compound)
    constexpr FBrakeMaterialAcousticProfile CarbonCeramicSu7 = {
        /*LowGroanMinKph*/       1.5f,
        /*LowGroanPeakLoKph*/    5.0f,
        /*LowGroanPeakHiKph*/    36.0f,
        /*LowGroanFadeOutKph*/   62.0f,
        /*LowGroanHz0L*/         94.0f,
        /*LowGroanHz1L*/         154.0f,
        /*LowGroanHz0R*/         99.0f,
        /*LowGroanHz1R*/         162.0f,
        /*LowGroanQ*/            2.05f,
        /*LowGroanGain*/         0.56f,
        /*LowGroanStickHz*/      16.0f,
        /*SquealRampLoC*/        320.0f,
        /*SquealRampHiC*/        460.0f,
        /*SquealHotStartC*/      560.0f,
        /*SquealHotFullC*/       720.0f,
        /*SquealHotFloorMul*/    0.85f,
        /*SquealOverheatStartC*/ 760.0f,
        /*SquealOverheatFullC*/  920.0f,
        /*SquealOverheatMul*/    1.05f,
        /*SquealOverheatPitch*/  0.07f,
        /*SquealGainScale*/      0.10f,
        /*SquealBaseHzL0*/       2950.0f,
        /*SquealBaseHzL1*/       4380.0f,
        /*SquealBaseHzR0*/       3040.0f,
        /*SquealBaseHzR1*/       4260.0f,
        /*SquealQ0*/             11.0f,
        /*SquealQ1*/             12.5f,
        /*WhirJitterLpHz*/       22.0f,
        /*WhirJitterDepth*/      0.26f,
        /*WhirSineDepth*/        0.07f
    };

    // Carbon-Carbon Prototype / Endurance Spec
    constexpr FBrakeMaterialAcousticProfile CarbonCarbonRace = {
        /*LowGroanMinKph*/       2.0f,
        /*LowGroanPeakLoKph*/    6.0f,
        /*LowGroanPeakHiKph*/    45.0f,
        /*LowGroanFadeOutKph*/   75.0f,
        /*LowGroanHz0L*/         126.0f,
        /*LowGroanHz1L*/         204.0f,
        /*LowGroanHz0R*/         132.0f,
        /*LowGroanHz1R*/         214.0f,
        /*LowGroanQ*/            2.80f,
        /*LowGroanGain*/         0.48f,
        /*LowGroanStickHz*/      26.0f,
        /*SquealRampLoC*/        75.0f,
        /*SquealRampHiC*/        140.0f,
        /*SquealHotStartC*/      460.0f,
        /*SquealHotFullC*/       680.0f,
        /*SquealHotFloorMul*/    0.68f,
        /*SquealOverheatStartC*/ 820.0f,
        /*SquealOverheatFullC*/  980.0f,
        /*SquealOverheatMul*/    0.95f,
        /*SquealOverheatPitch*/  0.09f,
        /*SquealGainScale*/      0.82f,
        /*SquealBaseHzL0*/       3720.0f,
        /*SquealBaseHzL1*/       5520.0f,
        /*SquealBaseHzR0*/       3840.0f,
        /*SquealBaseHzR1*/       5380.0f,
        /*SquealQ0*/             15.0f,
        /*SquealQ1*/             17.0f,
        /*WhirJitterLpHz*/       30.0f,
        /*WhirJitterDepth*/      0.32f,
        /*WhirSineDepth*/        0.09f
    };

    if (DiscMaterial == 1u) return CarbonCeramicSu7;
    if (DiscMaterial == 2u) return CarbonCarbonRace;
    // Safe backward-compatible default: EV_SU7Ultra defaults to CarbonCeramic when legacy tests leave DiscMaterial==0.
    if (!TourSound::IsGt3IceProfile(VehicleProfile)) return CarbonCeramicSu7;
    return CastIronGt3;
}

namespace FloorSkidAcoustics
{
// Titanium splitter / FIA skid-block crisp initial asphalt contact slap (1-12 ms transient).
inline constexpr float InitialSlapDurationSec  = 0.012f;   // s, 12 ms crisp titanium-carbon initial impact
inline constexpr float InitialSlapAttackSec    = 0.0011f;  // s, 1.1 ms sharp leading edge
inline constexpr float SlapMetalHz             = 2480.0f;  // Hz, titanium skid block impact crack
inline constexpr float SlapMetalQ              = 2.15f;
inline constexpr float SlapMetalDecayRate      = 210.0f;   // 1/s
inline constexpr float SlapPlankHz             = 185.0f;   // Hz, carbon floor plank resonance thud
inline constexpr float SlapPlankQ              = 1.75f;
inline constexpr float SlapPlankDecayRate      = 160.0f;   // 1/s
inline constexpr float SlapGt3Gain             = 1.85f;    // +5..7 dB initial slap peak above steady scrape
inline constexpr float SlapCompositeGain       = 0.85f;    // softer composite undertray slap on SU7 Ultra
}

namespace DrivelineAcoustics
{
// Torque-proportional driveline lash clunk on signed gearbox torque zero-crossing.
inline constexpr float LashDebounceSec         = 0.120f;   // s
inline constexpr float LashMinGain             = 0.14f;    // gentle 6th-gear light throttle lift
inline constexpr float LashMaxGain             = 0.78f;    // hard 2nd-gear WOT abrupt lift (>= +8 dB over light lift!)
inline constexpr float LashTorqueStepRef       = 0.80f;    // normalized delta torque for full lash punch
inline constexpr float LashGearScale[6]        = {1.18f, 1.10f, 0.96f, 0.82f, 0.70f, 0.58f};

// Multi-plate sintered carbon race clutch half-engagement micro-chatter (ClutchEngagement in [0.05, 0.82]).
inline constexpr float ClutchChatterLo         = 0.05f;
inline constexpr float ClutchChatterHi         = 0.82f;
inline constexpr float ClutchBp0Hz             = 365.0f;   // Hz, carbon disc dry slip mode 1
inline constexpr float ClutchBp0Q              = 3.1f;
inline constexpr float ClutchBp1Hz             = 615.0f;   // Hz, carbon disc dry slip mode 2
inline constexpr float ClutchBp1Q              = 3.4f;
inline constexpr float ClutchGrainLpHz         = 38.0f;    // Hz, stochastic dry friction micro-chatter rate
inline constexpr float ClutchMasterGain        = 1.95f;
inline constexpr float ClutchHoodBoost         = 2.35f;

// Hood/Cockpit 45-115 Hz carbon monocoque structural chest resonance (driven by load, shifts, & LSD lock).
inline constexpr float MonocoqueHzL            = 72.0f;    // Hz
inline constexpr float MonocoqueHzR            = 78.0f;    // Hz
inline constexpr float MonocoqueQ              = 1.25f;
inline constexpr float MonocoqueBaseGain       = 0.85f;
inline constexpr float MonocoqueShiftExcite    = 0.42f;
inline constexpr float MonocoqueLsdExcite      = 0.45f;
inline constexpr float MonocoqueExciteDecaySec = 0.055f;   // s
}

namespace DynamicAeroAcoustics
{
// Layer A: Laminar boundary-layer wind pressure (q proportional to v^2) & slipstream drop / pull-out rebound.
inline constexpr float DraftSmoothRateHz       = 18.0f;    // 1/s
inline constexpr float DraftLaminarReduction   = 0.48f;    // deep draft=0.88 drops laminar clean wind >= 4 dB!
inline constexpr float PullOutRateThreshold    = 0.30f;    // 1/s, -d(Draft)/dt threshold for knife-edge pull-out rush
inline constexpr float PullOutDecaySec         = 0.22f;    // s, crisp clean-air return transient
inline constexpr float PullOutReboundGain      = 0.52f;

// Layer B: Slipstream dirty-air buffeting (12-48 Hz asymmetric pressure pulsation + 140-420 Hz wake vortex).
inline constexpr float DraftBypassEpsilon      = 0.01f;    // zero-cost bypass when AeroDraft < 0.01
inline constexpr float BuffetLpHz              = 34.0f;    // Hz, 2-pole LPF isolating 12-48 Hz pressure pulses
inline constexpr float BuffetGain              = 1.15f;    // deep low-frequency cockpit/roof pressure buffeting
inline constexpr float DirtyVortexHzL          = 225.0f;   // Hz, left wake vortex rumble (140-420 Hz)
inline constexpr float DirtyVortexHzR          = 272.0f;   // Hz, right decorrelated vortex rumble
inline constexpr float DirtyVortexQ            = 1.25f;
inline constexpr float DirtyVortexGain         = 5.40f;

// Layer C: Crosswind yaw shear (A-pillar / mirror 600-2400 Hz asymmetric windward side-bias).
inline constexpr float YawBypassRad            = 0.018f;   // rad (~1 deg), zero-cost bypass below
inline constexpr float YawFullRad              = 0.115f;   // rad (~6.6 deg)
inline constexpr float YawShearBaseHz          = 920.0f;   // Hz
inline constexpr float YawShearSpanHz          = 1320.0f;  // Hz (sweeps 920-2240 Hz with speed & yaw)
inline constexpr float YawShearQ               = 1.45f;
inline constexpr float YawShearGain            = 0.54f;
inline constexpr float YawWindwardPanBias      = 0.76f;    // asymmetric windward A-pillar stereo image

// Layer D: Perspective physical split (Hood enclosed pressure boom vs Chase open wing hiss)
// + Standstill grid -50 dBFS natural track air floor (auto-yields smoothly above 10-40 km/h).
inline constexpr float CabinBoomHzL            = 192.0f;   // Hz (110-380 Hz enclosed cockpit pressure)
inline constexpr float CabinBoomHzR            = 214.0f;   // Hz
inline constexpr float CabinBoomQ              = 1.25f;
inline constexpr float CabinBoomGain           = 0.34f;
inline constexpr float CabinWindLpHz           = 3400.0f;  // Hz, windshield HF isolation in Hood
inline constexpr float CabinWindLpBlend        = 0.68f;
inline constexpr float ChaseOpenHpHz           = 1350.0f;  // Hz, open rear-wing/diffuser boundary-layer hiss
inline constexpr float ChaseOpenSheenGain      = 0.24f;
inline constexpr float GridAirGain             = 0.048f;   // ~ -50.5 dBFS subtle standstill track air floor
inline constexpr float GridAirLpHz             = 620.0f;   // Hz, soft natural outdoor air contour
inline constexpr float GridAirFadeStartKph     = 10.0f;    // km/h
inline constexpr float GridAirFadeEndKph       = 42.0f;    // km/h (strictly 0.0 above 42 km/h!)
}

// =============================================================================
// Audio 2.0 Wave 2.0-A: Physics 1.6 Damage Acoustics, Real Wind/Density &
// Ground-Effect Front-Splitter Floor Seal (0-cost bypass when undamaged/high).
// =============================================================================
namespace DamageAeroAcoustics
{
inline constexpr float AeroDamageOnset         = 0.12f;    // [0..1] FrontAero / RearAero bypass floor
inline constexpr float AeroDamageMinSpeedKph   = 70.0f;    // km/h, onset for damaged-carbon aero whistle & flutter
inline constexpr float AeroDamageFullSpeedKph  = 210.0f;   // km/h
inline constexpr float AeroWhistleHzLo         = 1150.0f;  // Hz, torn splitter/endplate vortex whistle low
inline constexpr float AeroWhistleHzHi         = 3150.0f;  // Hz, torn splitter/endplate vortex whistle high
inline constexpr float AeroWhistleQ            = 2.65f;
inline constexpr float AeroWhistleGain         = 0.44f;
inline constexpr float CarbonFlutterHzL        = 138.0f;   // Hz, damaged front/rear carbon panel micro-flutter (85-240 Hz)
inline constexpr float CarbonFlutterHzR        = 176.0f;   // Hz
inline constexpr float CarbonFlutterQ          = 1.65f;
inline constexpr float CarbonFlutterModHz      = 19.0f;    // Hz, irregular airflow panel buffeting rate
inline constexpr float CarbonFlutterGain       = 0.58f;
inline constexpr float DamageSmoothRateHz      = 18.0f;    // 1/s

// Single-corner damaged suspension wheel-bearing hum & kerb/bump-stop loose rattle
inline constexpr float SuspDamageOnset         = 0.10f;    // [0..1] zero-cost bypass below 0.10
inline constexpr float SuspHumHzBase           = 185.0f;   // Hz, wheel-speed-locked bearing/rub hum base
inline constexpr float SuspHumHzSpan           = 330.0f;   // Hz (sweeps 185-515 Hz with WheelOmegaRad)
inline constexpr float SuspHumOmegaRef         = 160.0f;   // rad/s (~200 km/h on 0.34 m wheel)
inline constexpr float SuspHumQ                = 2.35f;
inline constexpr float SuspHumGain             = 0.34f;
inline constexpr float SuspRattleVelOnsetMps   = 0.35f;    // m/s, |SuspVelMps[I]| rattle trigger threshold
inline constexpr float SuspRattleBumpOnsetN    = 300.0f;   // N, BumpStopForceN[I] rattle trigger threshold
inline constexpr float SuspRattleLowHz         = 142.0f;   // Hz, loose wishbone/monocoque knock
inline constexpr float SuspRattleHighHz        = 1420.0f;  // Hz, metallic/carbon collar click
inline constexpr float SuspRattleQ             = 2.10f;
inline constexpr float SuspRattleDecaySec      = 0.036f;   // s, short damped knock
inline constexpr float SuspRattleGain          = 0.36f;    // strictly capped below tire noise
}

namespace GroundEffectAcoustics
{
// [Real/Acoustic] FIA GT3 static front ride height ~58 mm; mild ground-effect stall 14-22 mm.
inline constexpr float MinSpeedKph             = 120.0f;   // km/h, zero-cost bypass below 120 km/h
inline constexpr float FullSpeedKph            = 245.0f;   // km/h
inline constexpr float RideHeightOnsetM        = 0.045f;   // 45 mm, onset of underfloor venturi pressure seal
inline constexpr float RideHeightPeakM         = 0.014f;   // 14 mm, peak floor-seal pressure surge right before bottoming
inline constexpr float SealLowHzL              = 92.0f;    // Hz, 65-190 Hz floor seal pressure surge
inline constexpr float SealLowHzR              = 106.0f;   // Hz
inline constexpr float SealLowQ                = 1.18f;
inline constexpr float SealMidHzL              = 158.0f;   // Hz
inline constexpr float SealMidHzR              = 176.0f;   // Hz
inline constexpr float SealMidQ                = 1.38f;
inline constexpr float SealGain                = 0.62f;
inline constexpr float SealHoodBoost           = 1.38f;
inline constexpr float SealSmoothRateHz        = 24.0f;    // 1/s
}

namespace WindFieldAcoustics
{
// [Real/Acoustic] ISA sea-level dry air density (kg/m^3).
inline constexpr float StdAirDensityKgM3       = 1.225f;
inline constexpr float DensityRatioMin         = 0.70f;
inline constexpr float DensityRatioMax         = 1.25f;
inline constexpr float GustCouplingDepth       = 0.28f;    // real WindGustAlpha amplitude modulation depth on laminar flow
inline constexpr float CrosswindMinSpeedMps    = 8.0f;     // denominator floor when computing crosswind yaw angle
inline constexpr float StandstillWindOnsetMps  = 4.5f;     // m/s, strong ambient wind audible on standstill grid
inline constexpr float StandstillWindFullMps   = 18.0f;    // m/s
inline constexpr float StandstillWingHz        = 340.0f;   // Hz, wind across rear wing elements
inline constexpr float StandstillSeamHz        = 1180.0f;  // Hz, wind whistling past cockpit window seams
inline constexpr float StandstillWindQ         = 1.45f;
inline constexpr float StandstillWindGain      = 0.26f;
}
}
