#include "TourBrandAssets.h"

#include "Engine/Texture2D.h"
#include "Misc/App.h"
#include "Misc/CoreDelegates.h"
#include "Styling/SlateBrush.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"

namespace TourBrand
{
namespace
{
    struct FBrandAssetCache
    {
        TStrongObjectPtr<UTexture2D> LockupDark;
        TStrongObjectPtr<UTexture2D> LockupLight;
        TStrongObjectPtr<UTexture2D> Emblem;
        TStrongObjectPtr<UTexture2D> LoadBadge;
        FSlateBrush LockupDarkBrush;
        bool bPreExitBound = false;
        bool bShuttingDown = false;

        void Reset()
        {
            bShuttingDown = true;
            LockupDarkBrush.SetResourceObject(nullptr);
            LockupDark.Reset();
            LockupLight.Reset();
            Emblem.Reset();
            LoadBadge.Reset();
        }
    };

    FBrandAssetCache& Cache()
    {
        static FBrandAssetCache Instance;
        return Instance;
    }

    void EnsurePreExitBound(FBrandAssetCache& C)
    {
        if (!C.bPreExitBound)
        {
            C.bPreExitBound = true;
            FCoreDelegates::OnPreExit.AddLambda([]()
            {
                Cache().Reset();
            });
        }
    }

    UTexture2D* LoadAndPin(TStrongObjectPtr<UTexture2D>& Slot, const TCHAR* ObjectPath)
    {
        FBrandAssetCache& C = Cache();
        if (C.bShuttingDown || !UObjectInitialized() || IsEngineExitRequested())
        {
            return nullptr;
        }
        if (UTexture2D* Existing = Slot.Get())
        {
            return Existing;
        }
        EnsurePreExitBound(C);
        if (UTexture2D* Loaded = LoadObject<UTexture2D>(nullptr, ObjectPath))
        {
            Slot.Reset(Loaded);
            return Loaded;
        }
        return nullptr;
    }
}

UTexture2D* GetLockupDarkTexture()
{
    return LoadAndPin(Cache().LockupDark, LockupDarkPath);
}

UTexture2D* GetLockupLightTexture()
{
    return LoadAndPin(Cache().LockupLight, LockupLightPath);
}

UTexture2D* GetEmblemTexture()
{
    return LoadAndPin(Cache().Emblem, EmblemPath);
}

UTexture2D* GetLoadBadgeTexture()
{
    return LoadAndPin(Cache().LoadBadge, LoadBadgePath);
}

const FSlateBrush* GetLockupDarkBrush()
{
    if (!FApp::CanEverRender())
    {
        return nullptr;
    }
    UTexture2D* Tex = GetLockupDarkTexture();
    if (!Tex || !Tex->GetResource())
    {
        return nullptr;
    }
    FBrandAssetCache& C = Cache();
    if (C.LockupDarkBrush.GetResourceObject() != Tex)
    {
        const FIntPoint Dim = (Tex->GetSizeX() > 0 && Tex->GetSizeY() > 0)
            ? FIntPoint(Tex->GetSizeX(), Tex->GetSizeY())
            : Tex->GetImportedSize();
        C.LockupDarkBrush = FSlateBrush();
        C.LockupDarkBrush.SetResourceObject(Tex);
        C.LockupDarkBrush.ImageSize = FVector2D(float(Dim.X), float(Dim.Y));
        C.LockupDarkBrush.DrawAs = ESlateBrushDrawType::Image;
        C.LockupDarkBrush.Tiling = ESlateBrushTileType::NoTile;
        C.LockupDarkBrush.ImageType = ESlateBrushImageType::FullColor;
    }
    return &C.LockupDarkBrush;
}
}
