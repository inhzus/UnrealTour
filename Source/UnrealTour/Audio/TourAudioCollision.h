#pragma once

#include "CoreMinimal.h"
#include "Components/PrimitiveComponent.h"
#include "TourAudioTypes.h"
#include "../Track/CircuitCollisions.h"
#include "../Vehicle/Physics/TourCollisionModel.h"

namespace TourAudio
{
// ============================================================================
// Wave 2C — Mass-Scaled 35-75 Hz Monocoque Sub-Thump & Lowered Rub Thresholds
// ============================================================================

// [Real/Tuned] Reference FIA GT3 BoP chassis mass (Huracan GT3 EVO2 = 1300 kg; Porsche 992 GT3 R = 1305 kg).
inline constexpr float ReferenceChassisMassKg      = 1300.0f; // kg, reference mass for MassWeight = 1.0
// [Tuned] Clamp bounds on MassWeight = MassKg / ReferenceChassisMassKg (2435 kg SU7 Ultra clamps to 1.50).
inline constexpr float MinChassisMassWeight        = 0.85f;   // dimensionless
inline constexpr float MaxChassisMassWeight        = 1.50f;   // dimensionless

// [Tuned] Lowered one-shot impact closing-speed onset (down from 1.0-1.2 m/s -> 0.55 m/s)
// so side-by-side door rubs & light wall brushes produce a crisp weighted thud while
// sub-threshold solver contact jitter (< 0.30 m/s, indeed < 0.55 m/s) stays dead silent (0.0).
// Stored in double precision to match FTourCollisionEvent::ClosingVnMps without float rounding drift.
inline constexpr double CarCarOneShotVnOnsetMps     = 0.55;    // m/s, car-to-car normal closing onset
inline constexpr double BarrierOneShotVnOnsetMps    = 0.55;    // m/s, barrier normal closing onset
inline constexpr double CarCarOneShotVnFullMps      = 14.0;    // m/s, intensity = 1.0 saturation speed
inline constexpr double BarrierOneShotVnFullMps     = 14.5;    // m/s, intensity = 1.0 saturation speed
inline constexpr double CarCarOneShotMinIntensity   = 0.16;    // dimensionless, audible mild-rub floor at 0.55 m/s
inline constexpr double BarrierOneShotMinIntensity  = 0.16;    // dimensionless, audible light-tap floor at 0.55 m/s

// [Tuned] Fresh tangential brush one-shot onset when Vn < 0.55 m/s (initial contact transient only).
inline constexpr double CarCarFreshBrushVtOnsetMps  = 2.0;     // m/s, fresh door-brush tangential onset
inline constexpr double BarrierFreshBrushVtOnsetMps = 2.5;     // m/s, fresh barrier-brush tangential onset

// [Tuned] Lowered continuous scrape tangential sliding-speed onset (down from 1.8 m/s -> 1.0 m/s)
// for smooth, click-free DoorRub and LeftWall/RightWall continuous scrape channels.
inline constexpr double ContinuousScrapeVtOnsetMps  = 1.0;     // m/s, continuous scrape onset threshold
inline constexpr float  ScrapeGateSilenceFloorMps   = 0.70f;   // m/s, DSP speed-gate silence floor (< 0.70 -> 0.0)
inline constexpr float  ScrapeGateRampFullMps       = 9.0f;    // m/s, DSP speed-gate unity plateau
inline constexpr float  ScrapeGateOnsetLevel        = 0.55f;   // dimensionless, smooth gate value at 1.0 m/s onset
inline constexpr double ContinuousScrapeMinIntensity = 0.32;   // dimensionless, audible 1.0 m/s scrape onset floor

// [Tuned] Per-car one-shot cooldown & scrape freshness latch windows (s).
inline constexpr double CarCarImpactCooldownSec    = 0.14;    // s, minimum interval between car-car one-shots
inline constexpr double BarrierImpactCooldownSec   = 0.16;    // s, minimum interval between barrier one-shots
inline constexpr double ScrapeFreshWindowSec       = 0.24;    // s, window marking an ongoing continuous rub/scrape

// [Tuned] Mass-scaled monocoque sub-thump frequency & decay anchors (Car-to-Car primary):
//   - 1,300-1,305 kg GT3 (MassWeight = 1.00): 115 -> 40 Hz, SubDecay = 12.5 s^-1 (crisp carbon-tub punch)
//   - 2,435 kg SU7 Ultra (MassWeight = 1.50):  88 -> 34 Hz, SubDecay = 10.5 s^-1 (heavy 2.4t sedan momentum)
inline constexpr float Gt3SubFreqStartHz           = 115.0f;  // Hz, initial sub-thump sweep at 1300 kg
inline constexpr float Gt3SubFreqEndHz             = 40.0f;   // Hz, settled carbon-monocoque floor at 1300 kg
inline constexpr float Gt3SubDecayRate             = 12.5f;   // s^-1, sub envelope decay at 1300 kg (tau = 80 ms)
inline constexpr float HeavySubFreqStartHz         = 88.0f;   // Hz, initial sub-thump sweep at >= 1950 kg (SU7 2435 kg)
inline constexpr float HeavySubFreqEndHz           = 34.0f;   // Hz, settled heavy sedan floor at >= 1950 kg
inline constexpr float HeavySubDecayRate           = 10.5f;   // s^-1, sub envelope decay at >= 1950 kg (tau = 95 ms)
inline constexpr float HeavySubGainBoostMax        = 1.24f;   // dimensionless, low-end weight gain at MassWeight = 1.50

struct FMonocoqueSubThumpParams
{
    float MassWeight   = 1.0f;   // Clamp(MassKg / 1300, 0.85, 1.50)
    float MassT        = 0.0f;   // 0.0 at 1300 kg GT3, 1.0 at 2435 kg SU7 Ultra
    float SubFreq0Hz   = Gt3SubFreqStartHz;
    float SubFreq1Hz   = Gt3SubFreqEndHz;
    float SubDecay     = Gt3SubDecayRate;
    float SubGainScale = 1.0f;   // Low-end weight boost (1.00 GT3 -> 1.24 SU7)
    float FreqRatio    = 1.0f;   // Relative frequency ratio vs 1300 kg reference
    float DecayRatio   = 1.0f;   // Relative decay ratio vs 1300 kg reference
};

inline float ComputeChassisMassWeight(float MassKg)
{
    if (!FMath::IsFinite(MassKg) || MassKg <= 0.f)
        return 1.0f;
    return FMath::Clamp(MassKg / ReferenceChassisMassKg, MinChassisMassWeight, MaxChassisMassWeight);
}

inline FMonocoqueSubThumpParams ComputeMonocoqueSubThump(float MassKg)
{
    FMonocoqueSubThumpParams Out;
    Out.MassWeight = ComputeChassisMassWeight(MassKg);
    Out.MassT = FMath::Clamp((Out.MassWeight - 1.0f) / (MaxChassisMassWeight - 1.0f), -0.30f, 1.0f);
    Out.SubFreq0Hz = FMath::Clamp(FMath::Lerp(Gt3SubFreqStartHz, HeavySubFreqStartHz, Out.MassT), 75.0f, 130.0f);
    Out.SubFreq1Hz = FMath::Clamp(FMath::Lerp(Gt3SubFreqEndHz, HeavySubFreqEndHz, Out.MassT), 28.0f, 48.0f);
    Out.SubDecay   = FMath::Clamp(FMath::Lerp(Gt3SubDecayRate, HeavySubDecayRate, Out.MassT), 9.5f, 14.5f);
    Out.SubGainScale = FMath::Lerp(1.0f, HeavySubGainBoostMax, FMath::Max(Out.MassT, 0.f));
    Out.FreqRatio  = Out.SubFreq0Hz / Gt3SubFreqStartHz;
    Out.DecayRatio = Out.SubDecay / Gt3SubDecayRate;
    return Out;
}

// Map Chaos Physics-Thread ECollisionSurface tag from FTourCollisionEvent -> acoustic EImpactMaterial.
inline TourSound::EImpactMaterial ToImpactMaterial(TourCollisionModel::ECollisionSurface Surface)
{
    switch (Surface)
    {
    case TourCollisionModel::ECollisionSurface::CarChassis:   return TourSound::EImpactMaterial::CarToCar;
    case TourCollisionModel::ECollisionSurface::ArmcoBarrier: return TourSound::EImpactMaterial::HardBarrier;
    case TourCollisionModel::ECollisionSurface::ConcreteWall: return TourSound::EImpactMaterial::ConcreteWall;
    case TourCollisionModel::ECollisionSurface::TyreBarrier:  return TourSound::EImpactMaterial::TyreBarrier;
    default:                                                  return TourSound::EImpactMaterial::HardBarrier;
    }
}

// Pure deterministic collision-to-audio decision from PT FTourCollisionEvent (zero UObject/World deps).
struct FCollisionAudioDecision
{
    TourSound::EImpactMaterial Material = TourSound::EImpactMaterial::HardBarrier;
    TourSound::EScrapeChannel ScrapeChannel = TourSound::EScrapeChannel::LeftWall;
    bool bTriggerOneShot = false;
    float OneShotIntensity = 0.f; // [0..1]
    float OneShotScrape = 0.f;    // [0..1]
    bool bTriggerScrape = false;
    float ScrapeIntensity = 0.f;  // [0..1]
    float ScrapeSpeedMps = 0.f;   // m/s
    float VehicleMassKg = ReferenceChassisMassKg;
};

inline FCollisionAudioDecision EvaluateCollisionAudio(
    const FTourCollisionEvent& Event,
    float VehicleMassKg,
    bool bScrapeChannelWasFresh)
{
    FCollisionAudioDecision Out;
    Out.VehicleMassKg = (FMath::IsFinite(VehicleMassKg) && VehicleMassKg > 100.f)
        ? VehicleMassKg : ReferenceChassisMassKg;
    if (!Event.bValid)
        return Out;

    const auto Surface = static_cast<TourCollisionModel::ECollisionSurface>(Event.Material);
    Out.Material = ToImpactMaterial(Surface);
    const bool bCarToCar = (Out.Material == TourSound::EImpactMaterial::CarToCar);

    if (bCarToCar)
    {
        Out.ScrapeChannel = TourSound::EScrapeChannel::DoorRub;
    }
    else
    {
        const bool bRightSide = FMath::IsFinite(Event.LocalPointM.Y) ? (Event.LocalPointM.Y >= 0.0) : true;
        Out.ScrapeChannel = bRightSide
            ? TourSound::EScrapeChannel::RightWall
            : TourSound::EScrapeChannel::LeftWall;
    }

    const double RawClosingVn = FMath::IsFinite(Event.ClosingVnMps) ? FMath::Max(0.0, Event.ClosingVnMps) : 0.0;
    const double RawDeltaV = (FMath::IsFinite(Event.LocalDeltaVMps.X) &&
                              FMath::IsFinite(Event.LocalDeltaVMps.Y) &&
                              FMath::IsFinite(Event.LocalDeltaVMps.Z))
        ? Event.LocalDeltaVMps.Size() : 0.0;
    const double EffectiveVn = FMath::Max(RawClosingVn, RawDeltaV);
    const double Vt = FMath::IsFinite(Event.TangentialVtMps) ? FMath::Max(0.0, Event.TangentialVtMps) : 0.0;

    // 1. Continuous DoorRub / LeftWall / RightWall scrape (>= 1.0 m/s lowered tangential onset).
    if (Vt >= ContinuousScrapeVtOnsetMps)
    {
        Out.bTriggerScrape = true;
        Out.ScrapeSpeedMps = float(FMath::Clamp(Vt, 0.0, 110.0));
        if (bCarToCar)
        {
            Out.ScrapeIntensity = float(FMath::Clamp(
                ContinuousScrapeMinIntensity + (1.0 - ContinuousScrapeMinIntensity) *
                    ((Vt - ContinuousScrapeVtOnsetMps) / 14.0),
                ContinuousScrapeMinIntensity, 1.0));
        }
        else
        {
            Out.ScrapeIntensity = float(FMath::Clamp(
                ContinuousScrapeMinIntensity + (1.0 - ContinuousScrapeMinIntensity) *
                    ((Vt - ContinuousScrapeVtOnsetMps) / 22.0) + EffectiveVn * 0.06,
                ContinuousScrapeMinIntensity, 1.0));
        }
    }

    // 2. One-shot impact (>= 0.55 m/s lowered closing onset, or fresh tangential brush onset).
    const double VnOnset = bCarToCar ? CarCarOneShotVnOnsetMps : BarrierOneShotVnOnsetMps;
    const double VnFull  = bCarToCar ? CarCarOneShotVnFullMps  : BarrierOneShotVnFullMps;
    const double MinInt  = bCarToCar ? CarCarOneShotMinIntensity : BarrierOneShotMinIntensity;
    const double BrushVtOnset = bCarToCar ? CarCarFreshBrushVtOnsetMps : BarrierFreshBrushVtOnsetMps;

    if (EffectiveVn >= VnOnset)
    {
        Out.bTriggerOneShot = true;
        const double Norm = FMath::Clamp((EffectiveVn - VnOnset) / FMath::Max(VnFull - VnOnset, 1.0), 0.0, 1.0);
        Out.OneShotIntensity = float(FMath::Clamp(MinInt + (1.0 - MinInt) * Norm, MinInt, 1.0));
        Out.OneShotScrape = float(FMath::Clamp(Vt / (bCarToCar ? 15.0 : 18.0), 0.0, 1.0));
    }
    else if (!bScrapeChannelWasFresh && Vt >= BrushVtOnset)
    {
        Out.bTriggerOneShot = true;
        Out.OneShotIntensity = float(FMath::Clamp(
            0.12 + 0.32 * ((Vt - BrushVtOnset) / (bCarToCar ? 16.0 : 20.0)), 0.12, 0.44));
        Out.OneShotScrape = float(FMath::Clamp(Vt / (bCarToCar ? 15.0 : 18.0), 0.0, 1.0));
    }

    return Out;
}

// Classify colliding solid trackside barriers into distinct acoustic materials:
//   - TyreBarrier  : rubber tyre stacks & venue tyre walls
//   - ConcreteWall : concrete Jersey walls, pit walls, TrackStructures masonry/bridge piers
//   - HardBarrier  : corrugated steel Armco guardrails & steel rails
inline TourSound::EImpactMaterial ClassifyBarrierMaterial(const UPrimitiveComponent* Component)
{
    if (!Component)
        return TourSound::EImpactMaterial::HardBarrier;
    if (TourTrackCollision::IsTyreBarrier(Component))
        return TourSound::EImpactMaterial::TyreBarrier;
    if (TourTrackCollision::IsConcreteBarrier(Component))
        return TourSound::EImpactMaterial::ConcreteWall;

    const FString Name = Component->GetName();
    if (Name.Contains(TEXT("Armco"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Guardrail"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Steel"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Metal"), ESearchCase::IgnoreCase))
    {
        return TourSound::EImpactMaterial::HardBarrier;
    }

    if (Name.Contains(TEXT("TrackStructures"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Concrete"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("PitWall"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Wall"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Jersey"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Stone"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Bridge"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Pier"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Garage"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Building"), ESearchCase::IgnoreCase))
    {
        return TourSound::EImpactMaterial::ConcreteWall;
    }

    return TourSound::EImpactMaterial::HardBarrier;
}

// Classify knockable FIA trackside props (brake distance boards, cones, extinguishers, barriers).
inline TourSound::EPropMaterial ClassifyPropMaterial(const UPrimitiveComponent* Component)
{
    if (!Component)
        return TourSound::EPropMaterial::Cone;

    const FString Name = Component->GetName();
    if (Name.Contains(TEXT("Brake"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Board"), ESearchCase::IgnoreCase))
    {
        return TourSound::EPropMaterial::MarkerBoard;
    }
    if (Name.Contains(TEXT("Cone"), ESearchCase::IgnoreCase))
    {
        return TourSound::EPropMaterial::Cone;
    }
    if (Name.Contains(TEXT("Plastic"), ESearchCase::IgnoreCase) ||
        Name.Contains(TEXT("Barrier"), ESearchCase::IgnoreCase))
    {
        return TourSound::EPropMaterial::PlasticBarrier;
    }
    return TourSound::EPropMaterial::Debris;
}

// Build continuous Underbody / Titanium Skid-Block Floor-Bottoming scrape contact state
// from ContactSim->Ledger.Floor.Z (synced with TourHaptics FloorOnsetN .. FloorFullN).
// Profile-aware: GT3 uses FIA titanium skid block (>= 750 N); SU7 Ultra uses a damped composite
// road-track undertray (>= 1800 N, dry composite rub) so hard-braking nose dives never false-trigger
// metallic scraping pulses.
inline constexpr float Gt3FloorSkidOnsetIntactN    = 650.0f;  // N, undamaged GT3 titanium skid onset
inline constexpr float Gt3FloorSkidOnsetDamagedN   = 380.0f;  // N, fully damaged front splitter lowered skid onset
inline constexpr float EvFloorSkidOnsetN           = 1800.0f; // N, SU7 composite road-track undertray onset

inline TourSound::FScrapeContactState ComputeFloorSkidState(
    float FloorBottomingForceN,
    float SpeedKph,
    TourSound::EVehicleProfile Profile = TourSound::EVehicleProfile::GT3_V10,
    float DamageFrontAero = 0.f)
{
    TourSound::FScrapeContactState Out;
    const bool bGT3 = TourSound::IsGt3IceProfile(Profile);
    Out.Material = bGT3 ? TourSound::EImpactMaterial::HardBarrier : TourSound::EImpactMaterial::ConcreteWall;
    Out.Pan = 0.f;
    Out.DistanceM = 1.2f;
    Out.bActive = false;

    if (!FMath::IsFinite(FloorBottomingForceN) || !FMath::IsFinite(SpeedKph))
        return Out;
    const float SpeedMps = FMath::Max(SpeedKph, 0.f) / 3.6f;
    const float SafeFrontDmg = FMath::IsFinite(DamageFrontAero) ? FMath::Clamp(DamageFrontAero, 0.f, 1.f) : 0.f;
    const float OnsetN = bGT3
        ? FMath::Lerp(Gt3FloorSkidOnsetIntactN, Gt3FloorSkidOnsetDamagedN, SafeFrontDmg)
        : EvFloorSkidOnsetN;
    const float MinSpeedMps = bGT3 ? 2.5f : 4.5f;
    if (FloorBottomingForceN <= OnsetN || SpeedMps <= MinSpeedMps)
        return Out;

    const float NormForce = FMath::Clamp((FloorBottomingForceN - OnsetN) / (12000.f - OnsetN), 0.f, 1.f);
    Out.Intensity = FMath::Pow(NormForce, 0.68f) * (bGT3 ? 1.0f : 0.55f);
    Out.SpeedMps = SpeedMps;
    Out.bActive = (Out.Intensity > 0.008f);
    return Out;
}
}
