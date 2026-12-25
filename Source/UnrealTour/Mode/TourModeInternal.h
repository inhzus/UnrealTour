#pragma once

#include "CoreMinimal.h"
#include "../Menu/TourMenuModel.h"
#include "../TourRacingDriver.h"
#include "../TourSettings.h"
#include "../Track/TourTrack.h"

// Internal helpers shared exclusively across ATourDriver domain implementation units.
// Kept in a uniquely named namespace for UE unity-build safety.
namespace TourModeInternal
{
    inline const FVector GridOrigin(0.0, -ATourTrack::Radius, 51.0);
    inline constexpr double LegacyCarMassKg = 1300.0;

    inline TourDrive::EAIDifficulty ToDriverDifficulty(TourSettings::EAIDifficulty Difficulty)
    {
        switch (Difficulty)
        {
        case TourSettings::EAIDifficulty::Low: return TourDrive::EAIDifficulty::Low;
        case TourSettings::EAIDifficulty::High: return TourDrive::EAIDifficulty::High;
        case TourSettings::EAIDifficulty::Medium:
        default: return TourDrive::EAIDifficulty::Medium;
        }
    }

    inline const TourMenu::FVehicleEntry& FindMenuVehicleEntry(const FString& VehicleId, const TourMenu::FMenuState& FallbackMenu)
    {
        for (const auto& Entry : TourMenu::Vehicles())
            if (Entry.Id.Equals(VehicleId, ESearchCase::IgnoreCase) || Entry.RegistryId.Equals(VehicleId, ESearchCase::IgnoreCase))
                return Entry;
        return TourMenu::GetVehicle(FallbackMenu);
    }

    inline const TourMenu::FPaintVariant* FindMenuPaintVariant(const TourMenu::FVehicleEntry& Veh, const FString& PaintId)
    {
        for (const auto& Paint : Veh.Paints)
            if (Paint.Id.Equals(PaintId, ESearchCase::IgnoreCase))
                return &Paint;
        return Veh.Paints.IsEmpty() ? nullptr : &Veh.Paints[0];
    }
}
