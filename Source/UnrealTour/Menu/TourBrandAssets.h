#pragma once

#include "CoreMinimal.h"

class UTexture2D;
struct FSlateBrush;

namespace TourBrand
{
    inline constexpr const TCHAR* LockupDarkPath     = TEXT("/Game/UI/Brand/T_UT_Lockup_Dark.T_UT_Lockup_Dark");
    inline constexpr const TCHAR* LockupLightPath    = TEXT("/Game/UI/Brand/T_UT_Lockup_Light.T_UT_Lockup_Light");
    inline constexpr const TCHAR* EmblemPath         = TEXT("/Game/UI/Brand/T_UT_Emblem.T_UT_Emblem");
    inline constexpr const TCHAR* LoadBadgePath      = TEXT("/Game/UI/Brand/T_UT_LoadBadge.T_UT_LoadBadge");
    inline constexpr const TCHAR* GamepadDiagramPath = TEXT("/Game/UI/Settings/T_UT_GamepadDiagram.T_UT_GamepadDiagram");

    // 1600x900 Slate safe-frame layout for Scheme A2 TopBrandStrip horizontal lockup (exact 5:1 ratio).
    // HeaderBar is (X=147, Y=22, W=1408, H=54), vertical center Y=49.
    inline constexpr float HeaderLockupX = 147.f;
    inline constexpr float HeaderLockupY = 29.f;
    inline constexpr float HeaderLockupW = 200.f;
    inline constexpr float HeaderLockupH = 40.f;

    // Loads and caches UnrealTour v6-A brand & Settings schematic textures safely for Slate rendering
    // (GC-pinned via TStrongObjectPtr, released cleanly on FCoreDelegates::OnPreExit).
    UNREALTOUR_API UTexture2D* GetLockupDarkTexture();
    UNREALTOUR_API UTexture2D* GetLockupLightTexture();
    UNREALTOUR_API UTexture2D* GetEmblemTexture();
    UNREALTOUR_API UTexture2D* GetLoadBadgeTexture();
    UNREALTOUR_API UTexture2D* GetGamepadDiagramTexture();

    // Returns a ready-to-draw FSlateBrush for the dark-background horizontal lockup when
    // rendering is active and the texture resource is ready; returns nullptr in NullRHI or
    // when the texture is missing so callers can render a clean fallback.
    UNREALTOUR_API const FSlateBrush* GetLockupDarkBrush();
    UNREALTOUR_API const FSlateBrush* GetGamepadDiagramBrush();
}
