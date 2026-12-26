#pragma once

#include "CoreMinimal.h"
#include "Components/PrimitiveComponent.h"
#include "TourAudioTypes.h"
#include "../Track/CircuitCollisions.h"

namespace TourAudio
{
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
inline TourSound::FScrapeContactState ComputeFloorSkidState(
    float FloorBottomingForceN,
    float SpeedKph,
    TourSound::EVehicleProfile Profile = TourSound::EVehicleProfile::GT3_V10)
{
    TourSound::FScrapeContactState Out;
    const bool bGT3 = (Profile == TourSound::EVehicleProfile::GT3_V10);
    Out.Material = bGT3 ? TourSound::EImpactMaterial::HardBarrier : TourSound::EImpactMaterial::ConcreteWall;
    Out.Pan = 0.f;
    Out.DistanceM = 1.2f;
    Out.bActive = false;

    if (!FMath::IsFinite(FloorBottomingForceN) || !FMath::IsFinite(SpeedKph))
        return Out;
    const float SpeedMps = FMath::Max(SpeedKph, 0.f) / 3.6f;
    const float OnsetN = bGT3 ? 650.f : 1800.f;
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
