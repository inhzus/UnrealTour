#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
// =============================================================================
// Audio 1.0 Physical Tire, Brake & Aero Acoustics SI Constants + Profiles
// Pure constexpr POD header (zero UObject dependencies, zero heap allocations).
// Eliminates scattered inline magic floats in TourAudioTiresBrakes.cpp.
// =============================================================================
namespace TireAcoustics
{
// Kinematics & Reference Speeds (SI)
inline constexpr float SampleRateMinHz              = 8000.f;
inline constexpr float NominalSampleRateHz          = 48000.f;
inline constexpr float RefMaxSpeedKph               = 350.f;
inline constexpr float MaxClampedSpeedKph           = 380.f;
inline constexpr float KphToMps                     = 1.f / 3.6f;
inline constexpr float MovingGateKphScale           = 0.11f;
inline constexpr float DefaultWheelRadiusM          = 0.34f;
inline constexpr float MinWheelRadiusM              = 0.20f;
inline constexpr float MaxWheelRadiusM              = 0.55f;
inline constexpr float DefaultAlphaPeakDeg          = 7.16f;
inline constexpr float MinAlphaPeakDeg              = 2.5f;
inline constexpr float MaxAlphaPeakDeg              = 18.f;
inline constexpr float NominalPneumaticTrailM       = 0.045f;
inline constexpr float LockupMinRoadSpeedMps        = 1.5f;
inline constexpr float LockupFullRoadSpeedMps       = 4.0f;
inline constexpr float SlipMotionVelScale           = 0.35f;
inline constexpr float GrassMinSpeedMps             = 0.83f;
inline constexpr float GrassFullSpeedMps            = 6.1f;
inline constexpr float GravelMinSpeedMps            = 1.1f;
inline constexpr float GravelFullSpeedMps           = 7.2f;
inline constexpr float ActiveGainEpsilon            = 0.0008f;
inline constexpr float ActiveSampleEpsilon          = 0.0005f;

// Envelope Time Constants (Hz / Seconds)
inline constexpr float KerbAttackRateHz             = 140.f;
inline constexpr float KerbReleaseRateHz            = 34.f;
inline constexpr float TireAttackRateHz             = 45.f;
inline constexpr float TireReleaseRateHz            = 9.5f;
inline constexpr float BrakeAttackRateHz            = 58.f;
inline constexpr float BrakeReleaseRateHz           = 11.f;
inline constexpr float MediumSmoothRateHz           = 24.f;
inline constexpr float MicroChirpDecaySec           = 0.018f;
inline constexpr float MicroChirpAttackHz           = 320.f;

// Dual-Axle Stereo Imaging Matrix (Front narrow/focused vs Rear wide/enveloping)
inline constexpr float FrontPanMain                 = 0.88f;
inline constexpr float FrontPanCross                = 0.28f;
inline constexpr float RearPanMain                  = 0.96f;
inline constexpr float RearPanCross                 = 0.14f;
inline constexpr float SidePanMain                  = 0.94f;
inline constexpr float SidePanCross                 = 0.22f;
inline constexpr float KerbPanMain                  = 0.96f;
inline constexpr float KerbPanCross                 = 0.18f;
inline constexpr float WetPanMain                   = 0.97f;
inline constexpr float WetPanCross                  = 0.12f;

// Perspective Conduction Matrix (Chase vs Hood/Cockpit Carbon-Tub Conduction)
inline constexpr float HoodLowConductCutoffHz       = 380.f;  // Chassis-conducted carcass/kerb low-end shelf
inline constexpr float HoodLowConductBoostLin       = 0.50f;  // +3.5 dB low-end structural conduction
inline constexpr float HoodAirborneSoftenHz         = 3800.f; // Cockpit tub airborne HF softening
inline constexpr float HoodWetArchLpHz              = 4200.f; // Wheel-arch wet spray isolation

// Combined-Slip Friction Circle & Pneumatic Trail Thresholds
inline constexpr float Layer1OnsetRho               = 0.38f;
inline constexpr float Layer1FullRho                = 1.02f;
inline constexpr float Layer2OnsetRho               = 0.66f;
inline constexpr float Layer2FullRho                = 1.06f;
inline constexpr float Layer3OnsetRho               = 0.96f;
inline constexpr float Layer3FullRho                = 1.38f;
inline constexpr float TrailCollapseHi              = 0.68f;
inline constexpr float TrailCollapseLo              = 0.06f;
inline constexpr float TrailSlipGateLo              = 0.42f;
inline constexpr float TrailSlipGateHi              = 0.80f;
inline constexpr float PureLongitudinalPreLimitCap  = 0.52f; // Keeps straight-line Bosch M5 ABS cleanly below lockup howl
inline constexpr float LoadPowerExponent            = 0.65f;
inline constexpr float SlipPowerRefW                = 28000.f;
inline constexpr float SlipPowerExponent            = 0.45f;

// Layer 1 (Carcass Scrub 110-360 Hz), Layer 2 (Chatter 380-1350 Hz), Layer 3 (Thermal Shear 850-2600 Hz)
inline constexpr float CarcassFrontQ                = 0.82f;
inline constexpr float CarcassRearQ                 = 0.78f;
inline constexpr float ChatterFrontQ0               = 2.25f;
inline constexpr float ChatterFrontQ1               = 2.45f;
inline constexpr float ChatterRearQ0                = 2.05f;
inline constexpr float ChatterRearQ1                = 2.25f;
inline constexpr float ChatterGrainHzMin            = 18.f;
inline constexpr float ChatterGrainHzMax            = 55.f;
inline constexpr float ScrubLpMinHz                 = 580.f;
inline constexpr float ScrubLpMaxHz                 = 4400.f;
inline constexpr float RearAxleShearLpHz            = 1550.f;
inline constexpr float FrontAxleShearHpHz           = 420.f;
inline constexpr float RollBedGain                  = 0.24f;
inline constexpr float RollStepBase                 = 0.75f;
inline constexpr float RollStepSpeedSlope           = 0.60f;
inline constexpr float RollStepMin                  = 0.70f;
inline constexpr float RollStepMax                  = 1.45f;
inline constexpr float RollRightDetune              = 1.007f;

// Burnout & Braking Lockup Constants (Wave 1B Parity)
inline constexpr float BurnoutLpMinHz               = 450.f;
inline constexpr float BurnoutLpMaxHz               = 1850.f;
inline constexpr float BurnoutBodyBaseHzL           = 235.f;
inline constexpr float BurnoutBodyBaseHzR           = 248.f;
inline constexpr float BurnoutBodySpeedSpanHz       = 150.f;
inline constexpr float BurnoutBodyQ                 = 2.2f;
inline constexpr float BurnoutChirpBaseHzL          = 680.f;
inline constexpr float BurnoutChirpBaseHzR          = 705.f;
inline constexpr float BurnoutChirpSpeedSpanHz      = 290.f;
inline constexpr float BurnoutChirpHeatSpanHz       = 190.f;
inline constexpr float BurnoutChirpQ                = 4.2f;
inline constexpr float BurnoutMasterGain            = 1.25f;
inline constexpr float BurnoutPowerRefW             = 45000.f;
inline constexpr float LockBaseHzFront              = 910.f;
inline constexpr float LockBaseHzRear               = 760.f;
inline constexpr float LockBp1Q                     = 4.8f;
inline constexpr float LockBp2Q                     = 5.6f;
inline constexpr float LockBp2Ratio                 = 1.47f;
inline constexpr float LockShudderBaseHz            = 175.f;
inline constexpr float LockShudderSpanHz            = 125.f;
inline constexpr float LockShudderQ                 = 1.8f;
inline constexpr float LockMasterGain               = 0.88f;
inline constexpr float LockShudderGain              = 0.95f;

// Decoupled Kerb Synthesis (Lock-speed rib impulse train + Speed-independent fixed chassis thud!)
inline constexpr float KerbNominalRibsPerSec        = 30.f;
inline constexpr float KerbDefaultRibPitchM         = 0.667f;
inline constexpr float KerbMinRibPitchM             = 0.25f;
inline constexpr float KerbMaxRibPitchM             = 1.50f;
inline constexpr float KerbStepMin                  = 0.35f;
inline constexpr float KerbStepMax                  = 3.40f;
inline constexpr float KerbHeightReliefScale        = 4.5f;
inline constexpr float KerbHeightMaxM               = 0.06f;
inline constexpr float KerbRibGain                  = 0.72f;
inline constexpr float KerbFrontChassisHz           = 82.f;  // Speed-independent front suspension/tub thud
inline constexpr float KerbRearChassisHz            = 68.f;  // Speed-independent rear suspension/tub thud
inline constexpr float KerbChassisQ                 = 3.4f;
inline constexpr float KerbChassisThudGain          = 2.65f;
inline constexpr float KerbRightDetune              = 1.012f;

// Grass, Gravel & Marbles Pickup (Off-line Rubber Debris)
inline constexpr float GrassBedGain                 = 0.42f;
inline constexpr float GravelBedGain                = 0.72f;
inline constexpr float GravelPingBaseRateHz         = 28.f;
inline constexpr float GravelPingSpeedRateHz        = 95.f;
inline constexpr float GravelPingFreqMinHz          = 1850.f;
inline constexpr float GravelPingFreqSpanHz         = 3750.f;
inline constexpr float GravelPingDecayMinSec        = 0.0014f;
inline constexpr float GravelPingDecaySpanSec       = 0.0026f;
inline constexpr float GravelClickDecaySec          = 0.0007f;
inline constexpr float MarblesMinDebris             = 0.02f;
inline constexpr float MarblesTickBaseRateHz        = 16.f;
inline constexpr float MarblesTickSpeedRateHz       = 78.f;
inline constexpr float MarblesFreqMinHz             = 1250.f;
inline constexpr float MarblesFreqSpanHz            = 2150.f;
inline constexpr float MarblesArchThumpHz           = 380.f;
inline constexpr float MarblesTickDecayMinSec       = 0.0028f;
inline constexpr float MarblesTickDecaySpanSec      = 0.0034f;
inline constexpr float MarblesMasterGain            = 0.42f;

// Wet WHB Drainage Groove Resonance, Dual-Band Pink Hiss, Puddle & Aquaplane Dropoff
inline constexpr float AquaplaneDryDropFactor       = 0.84f; // 1 - 0.84*Aqua drops dry tire grip >= 6 dB on aquaplane!
inline constexpr float WetGrooveHzMin               = 260.f;
inline constexpr float WetGrooveHzMax               = 620.f;
inline constexpr float WetGrooveQ                   = 2.6f;
inline constexpr float WetGrooveGain                = 0.52f;
inline constexpr float AquaplaneWashHzL             = 345.f;
inline constexpr float AquaplaneWashHzR             = 378.f;
inline constexpr float AquaplaneWashQ               = 2.25f;
inline constexpr float AquaplaneWashGain            = 0.36f;
inline constexpr float WetBodyHpHz                  = 550.f;
inline constexpr float WetBodyLpHz                  = 1800.f;
inline constexpr float WetSprayHpHz                 = 2000.f;
inline constexpr float WetSprayLpHz                 = 6500.f;
inline constexpr float WetHissMasterGain            = 0.94f;
inline constexpr float PuddleWhooshAttackSec        = 0.006f;
inline constexpr float PuddleWhooshReleaseSec       = 0.075f;
inline constexpr float PuddleSplashAttackSec        = 0.0020f;
inline constexpr float PuddleSplashDecaySec         = 0.048f;
inline constexpr float PuddleDebounceSec            = 0.090f;
inline constexpr float PuddleTriggerDepthMm         = 1.5f;
inline constexpr float PuddleMinSpeedMps            = 5.0f;
inline constexpr float PuddleWhooshHzL              = 340.f;
inline constexpr float PuddleWhooshHzR              = 365.f;
inline constexpr float PuddleSplashHzL              = 2350.f;
inline constexpr float PuddleSplashHzR              = 2550.f;
}

namespace BrakeAcoustics
{
inline constexpr float MinSpeedKph                  = 0.8f;
inline constexpr float FullSpeedKph                 = 6.0f;
inline constexpr float AbsMinSpeedKph               = 4.0f;
inline constexpr float WhirMinSpeedKph              = 18.f;
inline constexpr float WhirFullSpeedKph             = 65.f;
inline constexpr float RefLinePressureBar           = 120.f;
inline constexpr float FrontAxleWeight              = 0.62f;
inline constexpr float RearAxleWeight               = 0.38f;
inline constexpr float BiteScale                    = 0.38f;
inline constexpr float GroanScaleGt3                = 0.20f;
inline constexpr float GroanScaleEv                 = 0.14f;
inline constexpr float GroanLpHz                    = 340.f;
inline constexpr float SlottedDiscSlotsPerRev       = 28.0f;
inline constexpr float DefaultDiscRadiusM           = 0.35f;
inline constexpr float WhirQGt3                     = 6.8f;
inline constexpr float WhirQEv                      = 3.2f;
inline constexpr float WhirScaleGt3                 = 0.50f;
inline constexpr float WhirScaleEv                  = 0.09f;
inline constexpr float SquealBaseHzL0               = 3450.f;
inline constexpr float SquealBaseHzL1               = 5180.f;
inline constexpr float SquealBaseHzR0               = 3560.f;
inline constexpr float SquealBaseHzR1               = 5040.f;
inline constexpr float SquealQ0                     = 15.f;
inline constexpr float SquealQ1                     = 17.f;
inline constexpr float SquealMasterGain             = 0.56f;
inline constexpr float AbsTickBpHzL                 = 1880.f;
inline constexpr float AbsTickBpHzR                 = 2140.f;
inline constexpr float AbsTickBpQ                   = 2.4f;
inline constexpr float AbsLinkBpHzL                 = 590.f;
inline constexpr float AbsLinkBpHzR                 = 645.f;
inline constexpr float AbsLinkBpQ                   = 3.0f;
inline constexpr float AbsDwellSec                  = 0.045f;
inline constexpr float AbsTickDecayGt3Sec           = 0.0090f;
inline constexpr float AbsTickDecayEvSec            = 0.0042f;
inline constexpr float AbsModDecayGt3Sec            = 0.024f;
inline constexpr float AbsModDecayEvSec             = 0.016f;
inline constexpr float AbsHpGt3Hz                   = 420.f;
inline constexpr float AbsHpEvHz                    = 680.f;
inline constexpr float AbsTickGainGt3               = 0.24f;
inline constexpr float AbsTickGainEv                = 0.036f;
inline constexpr float AbsLinkGainGt3               = 0.08f;
inline constexpr float AbsModDepthGt3               = 0.30f;
inline constexpr float AbsModDepthEv                = 0.05f;
}

namespace AeroAcoustics
{
inline constexpr float MinSpeedNorm                 = 0.005f;
inline constexpr float WindBaseGain                 = 0.58f;
inline constexpr float WindHoodBoost                = 0.22f;
inline constexpr float WindGustLpHz                 = 0.65f;
inline constexpr float WindGustDepth                = 0.075f;
inline constexpr float AirSheenMinKph               = 140.f;
inline constexpr float AirSheenFullKph              = 290.f;
inline constexpr float AirSheenGainGt3              = 0.022f;
inline constexpr float AirSheenGainEv               = 0.014f;
inline constexpr float AirSheenHpHz                 = 2600.f;
}

// Data-driven compound acoustic profile (Pirelli P Zero DHE Slick / SU7 Road Sport / Pirelli WHB Wet).
struct FTireCompoundAcousticProfile
{
    float PitchMul             = 1.0f;
    float SquealMul            = 1.0f;
    float ScrubMul             = 1.0f;
    float KappaPeakRef         = 0.115f; // Reference longitudinal peak slip ratio for friction-circle Rho

    // 3-layer physical calibration (Layer 1 Carcass, Layer 2 Pre-Limit Chatter, Layer 3 Over-Peak Shear)
    float CarcassGain          = 0.62f;
    float ChatterGain          = 0.56f;
    float ShearGain            = 0.64f;
    float CarcassFrontHzLo     = 185.f;
    float CarcassFrontHzHi     = 285.f;
    float CarcassRearHzLo      = 115.f;
    float CarcassRearHzHi      = 215.f;
    float ChatterFrontHz0      = 760.f;
    float ChatterFrontHz1      = 1240.f;
    float ChatterRearHz0       = 465.f;
    float ChatterRearHz1       = 820.f;

    // Thermal, graining & wear acoustic window (Celsius / [0..1])
    float ColdTempC            = 42.f;
    float OptTempC             = 90.f;
    float HotTempC             = 128.f;
    float WearDullFactor       = 0.42f;
    float GrainChatterBoost    = 0.48f;

    // Wet groove resonance & perspective conduction
    float GrooveResonanceGain  = 0.f;
    float HoodLowConductScale  = 1.0f;
    float HoodAirSoftenBlend   = 0.72f;
};

inline constexpr FTireCompoundAcousticProfile GetTireCompoundAcousticProfile(uint8 CompoundKind)
{
    // 0 = Pirelli P Zero DHE GT3 Racing Slick
    constexpr FTireCompoundAcousticProfile PirelliDheSlick = {
        /*PitchMul*/            1.08f,
        /*SquealMul*/           1.14f,
        /*ScrubMul*/            0.98f,
        /*KappaPeakRef*/        0.115f,
        /*CarcassGain*/         0.68f,
        /*ChatterGain*/         0.62f,
        /*ShearGain*/           0.71f,
        /*CarcassFrontHzLo*/    190.f,
        /*CarcassFrontHzHi*/    290.f,
        /*CarcassRearHzLo*/     118.f,
        /*CarcassRearHzHi*/     218.f,
        /*ChatterFrontHz0*/     780.f,
        /*ChatterFrontHz1*/     1260.f,
        /*ChatterRearHz0*/      465.f,
        /*ChatterRearHz1*/      815.f,
        /*ColdTempC*/           42.f,
        /*OptTempC*/            90.f,
        /*HotTempC*/            128.f,
        /*WearDullFactor*/      0.45f,
        /*GrainChatterBoost*/   0.52f,
        /*GrooveResonanceGain*/ 0.0f,
        /*HoodLowConductScale*/ 1.0f,
        /*HoodAirSoftenBlend*/  0.72f
    };

    // 1 = Road Sport Semi-Slick (Xiaomi SU7 Ultra: broader progressive slip band, stronger cabin isolation)
    constexpr FTireCompoundAcousticProfile RoadSportPS4S = {
        /*PitchMul*/            0.93f,
        /*SquealMul*/           0.90f,
        /*ScrubMul*/            1.10f,
        /*KappaPeakRef*/        0.130f,
        /*CarcassGain*/         0.56f,
        /*ChatterGain*/         0.48f,
        /*ShearGain*/           0.56f,
        /*CarcassFrontHzLo*/    165.f,
        /*CarcassFrontHzHi*/    250.f,
        /*CarcassRearHzLo*/     108.f,
        /*CarcassRearHzHi*/     192.f,
        /*ChatterFrontHz0*/     660.f,
        /*ChatterFrontHz1*/     1060.f,
        /*ChatterRearHz0*/      420.f,
        /*ChatterRearHz1*/      730.f,
        /*ColdTempC*/           28.f,
        /*OptTempC*/            75.f,
        /*HotTempC*/            118.f,
        /*WearDullFactor*/      0.34f,
        /*GrainChatterBoost*/   0.32f,
        /*GrooveResonanceGain*/ 0.0f,
        /*HoodLowConductScale*/ 0.65f,
        /*HoodAirSoftenBlend*/  0.88f
    };

    // 2 = Pirelli Cinturato WHB Full Wet (260-620 Hz drainage groove resonance, lower-Q wet shear)
    constexpr FTireCompoundAcousticProfile PirelliWhbWet = {
        /*PitchMul*/            1.02f,
        /*SquealMul*/           0.84f,
        /*ScrubMul*/            1.04f,
        /*KappaPeakRef*/        0.125f,
        /*CarcassGain*/         0.62f,
        /*ChatterGain*/         0.44f,
        /*ShearGain*/           0.50f,
        /*CarcassFrontHzLo*/    178.f,
        /*CarcassFrontHzHi*/    265.f,
        /*CarcassRearHzLo*/     115.f,
        /*CarcassRearHzHi*/     205.f,
        /*ChatterFrontHz0*/     690.f,
        /*ChatterFrontHz1*/     1120.f,
        /*ChatterRearHz0*/      440.f,
        /*ChatterRearHz1*/      760.f,
        /*ColdTempC*/           22.f,
        /*OptTempC*/            62.f,
        /*HotTempC*/            96.f,
        /*WearDullFactor*/      0.38f,
        /*GrainChatterBoost*/   0.26f,
        /*GrooveResonanceGain*/ 1.0f,
        /*HoodLowConductScale*/ 0.92f,
        /*HoodAirSoftenBlend*/  0.76f
    };

    if (CompoundKind == 1u) return RoadSportPS4S;
    if (CompoundKind == 2u) return PirelliWhbWet;
    return PirelliDheSlick;
}

FORCEINLINE float ComputeOnePoleLpCoef(float SampleRate, float CutoffHz)
{
    return 1.f - FMath::Exp(-2.f * UE_PI * CutoffHz / FMath::Max(SampleRate, TireAcoustics::SampleRateMinHz));
}

FORCEINLINE float ComputeRateEnvCoef(float SubDt, float RateHz)
{
    return 1.f - FMath::Exp(-SubDt * RateHz);
}

FORCEINLINE float ComputeTauEnvCoef(float SubDt, float TauSec)
{
    return 1.f - FMath::Exp(-SubDt / FMath::Max(TauSec, 1e-5f));
}

FORCEINLINE void SmoothAsymmetric(float& Current, float Target, float AttackCoef, float ReleaseCoef)
{
    Current += ((Target > Current) ? AttackCoef : ReleaseCoef) * (Target - Current);
}
}
