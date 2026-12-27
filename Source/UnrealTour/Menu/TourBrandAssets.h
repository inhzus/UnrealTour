#pragma once

#include "CoreMinimal.h"

class UTexture2D;
struct FSlateBrush;

namespace TourBrand
{
    inline constexpr const TCHAR* LockupDarkPath  = TEXT("/Game/UI/Brand/T_UT_Lockup_Dark.T_UT_Lockup_Dark");
    inline constexpr const TCHAR* LockupLightPath = TEXT("/Game/UI/Brand/T_UT_Lockup_Light.T_UT_Lockup_Light");
    inline constexpr const TCHAR* EmblemPath      = TEXT("/Game/UI/Brand/T_UT_Emblem.T_UT_Emblem");
    inline constexpr const TCHAR* LoadBadgePath   = TEXT("/Game/UI/Brand/T_UT_LoadBadge.T_UT_LoadBadge");

    // 1600x900 Slate safe-frame layout for HeaderBar horizontal lockup (exact 5:1 ratio).
    // HeaderBar GlassBox is (X=60, Y=25, W=1480, H=66), vertical center Y=58.
    inline constexpr float HeaderLockupX = 80.f;
    inline constexpr float HeaderLockupY = 35.f;
    inline constexpr float HeaderLockupW = 230.f;
    inline constexpr float HeaderLockupH = 46.f;

    // Loads and caches UnrealTour v6-A brand textures safely for Slate rendering
    // (GC-pinned via TStrongObjectPtr, released cleanly on FCoreDelegates::OnPreExit).
    UNREALTOUR_API UTexture2D* GetLockupDarkTexture();
    UNREALTOUR_API UTexture2D* GetLockupLightTexture();
    UNREALTOUR_API UTexture2D* GetEmblemTexture();
    UNREALTOUR_API UTexture2D* GetLoadBadgeTexture();

    // Returns a ready-to-draw FSlateBrush for the dark-background horizontal lockup when
    // rendering is active and the texture resource is ready; returns nullptr in NullRHI or
    // when the texture is missing so callers can render a clean fallback.
    UNREALTOUR_API const FSlateBrush* GetLockupDarkBrush();
}
