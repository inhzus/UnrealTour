#pragma once

#include "CoreMinimal.h"

class ATourDriver;

// Main-menu integration points for other in-game panels (settings page).
namespace TourMenu
{
    // Return true when the hook opened and handled a settings panel.
    using FSettingsHook = TFunction<bool(ATourDriver&)>;
    void SetSettingsHook(FSettingsHook Hook);
    // Calls the registered hook, else executes [Settings] Command from the
    // menu config, else opens the built-in Settings screen.
    bool OpenSettings(ATourDriver& Owner);
}
