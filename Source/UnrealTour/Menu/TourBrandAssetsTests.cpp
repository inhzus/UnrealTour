#include "CoreMinimal.h"
#include "Engine/Texture2D.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "TourBrandAssets.h"
#include "TourMenuSafeFrame.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
    uint16 ReadU16LE(const TArray<uint8>& Bytes, int32 Offset)
    {
        return uint16(Bytes[Offset]) | (uint16(Bytes[Offset + 1]) << 8);
    }

    uint32 ReadU32LE(const TArray<uint8>& Bytes, int32 Offset)
    {
        return uint32(Bytes[Offset])
            | (uint32(Bytes[Offset + 1]) << 8)
            | (uint32(Bytes[Offset + 2]) << 16)
            | (uint32(Bytes[Offset + 3]) << 24);
    }

    int32 ReadI32LE(const TArray<uint8>& Bytes, int32 Offset)
    {
        return static_cast<int32>(ReadU32LE(Bytes, Offset));
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrandAssetsTest, "UnrealTour.UI.BrandAssets",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrandAssetsTest::RunTest(const FString&)
{
    // 1. Verify Build/Windows/Application.ico multi-resolution 32-bit RGBA layers
    const FString IcoPath = FPaths::Combine(FPaths::ProjectDir(), TEXT("Build/Windows/Application.ico"));
    TestTrue(TEXT("Build/Windows/Application.ico exists"), IFileManager::Get().FileExists(*IcoPath));
    TArray<uint8> IcoBytes;
    if (TestTrue(TEXT("Application.ico loads into memory"), FFileHelper::LoadFileToArray(IcoBytes, *IcoPath)))
    {
        TestTrue(TEXT("Application.ico has valid header length"), IcoBytes.Num() >= 6 + 9 * 16);
        if (IcoBytes.Num() >= 6)
        {
            const uint16 Reserved = ReadU16LE(IcoBytes, 0);
            const uint16 ImageType = ReadU16LE(IcoBytes, 2);
            const uint16 LayerCount = ReadU16LE(IcoBytes, 4);
            TestEqual(TEXT("ICO reserved == 0"), int32(Reserved), 0);
            TestEqual(TEXT("ICO type == 1"), int32(ImageType), 1);
            TestEqual(TEXT("ICO has all 9 required resolution layers"), int32(LayerCount), 9);

            const TArray<int32> ExpectedSizes = {16, 20, 24, 32, 40, 48, 64, 128, 256};
            TArray<int32> FoundSizes;
            for (int32 Idx = 0; Idx < int32(LayerCount) && 6 + (Idx + 1) * 16 <= IcoBytes.Num(); ++Idx)
            {
                const int32 Off = 6 + Idx * 16;
                const int32 W = IcoBytes[Off] == 0 ? 256 : int32(IcoBytes[Off]);
                const int32 H = IcoBytes[Off + 1] == 0 ? 256 : int32(IcoBytes[Off + 1]);
                const uint16 Planes = ReadU16LE(IcoBytes, Off + 4);
                const uint16 BitCount = ReadU16LE(IcoBytes, Off + 6);
                const uint32 PayloadSize = ReadU32LE(IcoBytes, Off + 8);
                const uint32 PayloadOffset = ReadU32LE(IcoBytes, Off + 12);
                TestEqual(FString::Printf(TEXT("ICO layer %d is square"), Idx), W, H);
                TestEqual(FString::Printf(TEXT("ICO layer %d planes == 1"), Idx), int32(Planes), 1);
                TestEqual(FString::Printf(TEXT("ICO layer %d is 32-bit RGBA"), Idx), int32(BitCount), 32);
                TestTrue(FString::Printf(TEXT("ICO layer %d payload bounds valid"), Idx),
                    PayloadSize > 0 && uint64(PayloadOffset) + uint64(PayloadSize) <= uint64(IcoBytes.Num()));
                FoundSizes.Add(W);
            }
            FoundSizes.Sort();
            TestEqual(TEXT("ICO layer sizes match 16..256 px spec"), FoundSizes, ExpectedSizes);
        }
    }

    // 2. Verify Content/Splash/Splash.bmp (1920x1080 24-bit RGB) & EdSplash.bmp (720x370 24-bit RGB)
    auto VerifyBmp = [this](const TCHAR* RelPath, int32 ExpectedW, int32 ExpectedH)
    {
        const FString FullPath = FPaths::Combine(FPaths::ProjectDir(), RelPath);
        TestTrue(FString::Printf(TEXT("%s exists"), RelPath), IFileManager::Get().FileExists(*FullPath));
        TArray<uint8> Bytes;
        if (TestTrue(FString::Printf(TEXT("%s readable"), RelPath), FFileHelper::LoadFileToArray(Bytes, *FullPath))
            && TestTrue(FString::Printf(TEXT("%s has BMP header"), RelPath), Bytes.Num() >= 54))
        {
            TestTrue(FString::Printf(TEXT("%s magic is BM"), RelPath), Bytes[0] == 'B' && Bytes[1] == 'M');
            const int32 W = ReadI32LE(Bytes, 18);
            const int32 H = FMath::Abs(ReadI32LE(Bytes, 22));
            const uint16 BitCount = ReadU16LE(Bytes, 28);
            TestEqual(FString::Printf(TEXT("%s width"), RelPath), W, ExpectedW);
            TestEqual(FString::Printf(TEXT("%s height"), RelPath), H, ExpectedH);
            TestEqual(FString::Printf(TEXT("%s is 24-bit RGB"), RelPath), int32(BitCount), 24);
        }
    };
    VerifyBmp(TEXT("Content/Splash/Splash.bmp"), 1920, 1080);
    VerifyBmp(TEXT("Content/Splash/EdSplash.bmp"), 720, 370);

    // 3. Verify all 4 /Game/UI/Brand/T_UT_* textures load cleanly with expected dimensions & UI settings
    auto VerifyBrandTexture = [this](const TCHAR* Name, UTexture2D* Tex, int32 ExpectedW, int32 ExpectedH)
    {
        if (!TestNotNull(FString::Printf(TEXT("%s loads cleanly"), Name), Tex))
        {
            return;
        }
        // Under -nullrhi, GetSizeX/Y() can be 0 when PlatformData is deferred; fall back to
        // GetImportedSize() (which reflects the cooked source asset dimensions in all contexts).
        const FIntPoint Dim = (Tex->GetSizeX() > 0 && Tex->GetSizeY() > 0)
            ? FIntPoint(Tex->GetSizeX(), Tex->GetSizeY())
            : Tex->GetImportedSize();
        TestEqual(FString::Printf(TEXT("%s width"), Name), Dim.X, ExpectedW);
        TestEqual(FString::Printf(TEXT("%s height"), Name), Dim.Y, ExpectedH);
        TestEqual(FString::Printf(TEXT("%s uses TC_EditorIcon (UserInterface2D RGBA)"), Name),
            Tex->CompressionSettings.GetValue(), TC_EditorIcon);
        TestTrue(FString::Printf(TEXT("%s uses sRGB"), Name), Tex->SRGB != 0);
        TestEqual(FString::Printf(TEXT("%s uses TEXTUREGROUP_UI"), Name),
            Tex->LODGroup.GetValue(), TEXTUREGROUP_UI);
        TestTrue(FString::Printf(TEXT("%s has NeverStream enabled"), Name), Tex->NeverStream != 0);
#if WITH_EDITORONLY_DATA
        TestEqual(FString::Printf(TEXT("%s uses TMGS_NoMipmaps"), Name),
            Tex->MipGenSettings.GetValue(), TMGS_NoMipmaps);
#endif
    };

    VerifyBrandTexture(TEXT("T_UT_Lockup_Dark"),    TourBrand::GetLockupDarkTexture(),    2000, 400);
    VerifyBrandTexture(TEXT("T_UT_Lockup_Light"),   TourBrand::GetLockupLightTexture(),   2000, 400);
    VerifyBrandTexture(TEXT("T_UT_Emblem"),         TourBrand::GetEmblemTexture(),         512, 512);
    VerifyBrandTexture(TEXT("T_UT_LoadBadge"),      TourBrand::GetLoadBadgeTexture(),      512, 512);
    VerifyBrandTexture(TEXT("T_UT_GamepadDiagram"), TourBrand::GetGamepadDiagramTexture(), 1024, 640);

    // 4. Verify HeaderBar lockup layout geometry fits strictly inside HeaderBar safe frame
    const TourMenuSafeFrame::FRect& Header = TourMenuSafeFrame::HeaderBar;
    TestTrue(TEXT("HeaderLockup fits inside HeaderBar bounds"),
        TourBrand::HeaderLockupX >= Header.X
        && TourBrand::HeaderLockupY >= Header.Y
        && TourBrand::HeaderLockupX + TourBrand::HeaderLockupW <= Header.Right()
        && TourBrand::HeaderLockupY + TourBrand::HeaderLockupH <= Header.Bottom());
    TestTrue(TEXT("HeaderLockup stays clear of left navigation glyph (X=434)"),
        TourBrand::HeaderLockupX + TourBrand::HeaderLockupW <= 400.f);
    TestTrue(TEXT("HeaderLockup preserves exact 5:1 lockup aspect ratio"),
        FMath::IsNearlyEqual(TourBrand::HeaderLockupW / TourBrand::HeaderLockupH, 5.f, 0.001f));
    const float HeaderCenterY = Header.Y + Header.H * 0.5f;
    const float LockupCenterY = TourBrand::HeaderLockupY + TourBrand::HeaderLockupH * 0.5f;
    TestTrue(TEXT("HeaderLockup is vertically centered in HeaderBar"),
        FMath::IsNearlyEqual(LockupCenterY, HeaderCenterY, 0.5f));

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
