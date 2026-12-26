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
// from ContactSim->Ledger.Floor.Z (synced with TourHaptics FloorOnsetN=500N .. FloorFullN=12000N).
inline TourSound::FScrapeContactState ComputeFloorSkidState(float FloorBottomingForceN, float SpeedKph)
{
    TourSound::FScrapeContactState Out;
    Out.Material = TourSound::EImpactMaterial::HardBarrier;
    Out.Pan = 0.f;
    Out.DistanceM = 1.2f;
    Out.bActive = false;

    if (!FMath::IsFinite(FloorBottomingForceN) || !FMath::IsFinite(SpeedKph))
        return Out;
    const float SpeedMps = FMath::Max(SpeedKph, 0.f) / 3.6f;
    if (FloorBottomingForceN <= 350.f || SpeedMps <= 2.f)
        return Out;

    const float NormForce = FMath::Clamp((FloorBottomingForceN - 350.f) / 11650.f, 0.f, 1.f);
    Out.Intensity = FMath::Pow(NormForce, 0.68f);
    Out.SpeedMps = SpeedMps;
    Out.bActive = (Out.Intensity > 0.005f);
    return Out;
}
}
