#pragma once

#include "CoreMinimal.h"
#include "../TourStartSequence.h"

class UMaterialInstanceDynamic;
class UMaterialInterface;
class UObject;
class UProceduralMeshComponent;

namespace TourStartGantry
{
    // Named timing, FIA geometry, and ACES-safe optical constants (SI / cm units).
    struct FConfig
    {
        // --- Start-Sequence Synchronization Timing ---
        static constexpr int32 PodCount = TourStart::FStartSequenceConfig::TotalRedLights; // [Real] 5 FIA gantry light columns (left-to-right 1..5)
        static constexpr double GreenGoHoldDurationS = 3.0; // [Tuned] s, green GO hold after lights-out so P8 back-of-grid launch passes under green gantry

        // --- Procedural Mesh Section Layout (7 sections total) ---
        static constexpr int32 HousingSectionIndex   = 0;        // Matte anthracite crossbar, hanger brackets, 5 cabinets, glare-shield visors
        static constexpr int32 RedPodSectionBase     = 1;        // Sections 1..5 = Pod columns 1..5 (left-to-right from starting grid perspective)
        static constexpr int32 GreenPodsSectionIndex = 1 + PodCount; // Section 6 = Dedicated 5-lamp emerald green GO row
        static constexpr int32 TotalSectionCount     = 2 + PodCount; // 7 sections

        // --- Real-World FIA 5-Pod Start Light Bar Proportions (cm) ---
        // Local frame: +X = forward along track, -X = facing grid cars, +Y = driver's right, -Y = driver's left, +Z = up.
        static constexpr double BarWidthCm           = 560.0; // [Real] cm, overhead steel mounting bar spanning 5 FIA pods across racing line
        static constexpr double BarDepthCm           = 30.0;  // [Real] cm, overhead mounting bar depth along track axis
        static constexpr double BarHeightCm          = 20.0;  // [Real] cm, overhead mounting bar vertical height
        static constexpr double BarCenterZCm         = 28.0;  // [Real] cm, crossbar center Z (snaps into gantry bridge soffit)
        static constexpr double HangerYOffsetCm      = 172.0; // [Real] cm, twin structural hanger brackets bolting crossbar to gantry bridge
        static constexpr double HangerTopZCm         = 56.0;  // [Real] cm, top embed height into Silverstone L41 / Spa gantry truss

        static constexpr double PodSpacingCm         = 115.0; // [Real] cm, center-to-center horizontal pitch between adjacent FIA light pods
        static constexpr double PodWidthCm           = 62.0;  // [Real] cm, individual pod housing width (53 cm dark gap between cabinets)
        static constexpr double PodDepthCm           = 32.0;  // [Real] cm, individual pod housing depth along track axis
        static constexpr double PodHeightCm          = 138.0; // [Real] cm, individual pod housing height (2 red lenses + 1 green lens)
        static constexpr double PodCenterXCm         = -14.0; // [Real] cm, pod center X (front face at -30 cm, clear of gantry beam)
        static constexpr double PodCenterZCm         = -48.0; // [Real] cm, pod center Z (spans [-117..+21] cm, >= 5.75 m FIA overhead clearance)

        static constexpr double UpperRedLensZCm      = -4.0;  // [Real] cm, upper red circular LED lens center Z
        static constexpr double LowerRedLensZCm      = -48.0; // [Real] cm, lower red circular LED lens center Z
        static constexpr double GreenLensZCm         = -94.0; // [Real] cm, bottom emerald green GO circular LED lens center Z
        static constexpr double LensFrontBaseXCm     = -30.6; // [Real] cm, lens outer rim X (0.6 cm proud of -30 cm housing face, zero Z-fighting)
        static constexpr double LensDomeBulgeCm      = 2.2;   // [Tuned] cm, subtle convex optical lens dome catching oblique P1/P2 daylight specular
        static constexpr double LensRadiusCm         = 19.0;  // [Real] cm, 38 cm diameter FIA LED lens aperture (unmistakably legible from P8 @ 73 m)
        static constexpr int32  LensSegments         = 20;    // [Tuned] radial segments for smooth circular optical lens domes

        static constexpr double SunHoodDepthCm       = 24.0;  // [Real] cm, forward glare-shield sun visor depth blocking afternoon sky washout
        static constexpr double SunHoodThicknessCm   = 3.4;   // [Real] cm, visor baffle plate thickness

        // --- Circuit-Specific Real-World Gantry Anchor Coordinates (cm) ---
        // Silverstone GP Hamilton Straight L41 gantry (X=-10..22, Z=667..747 cm, road centerline Y=-10000 cm).
        static constexpr double SilverstoneAnchorXCm      = -12.0;   // [Real] cm, aligned with Silverstone L41 gantry front chord
        static constexpr double SilverstoneAnchorYCm      = -9820.0; // [Real] cm, centered on Silverstone Hamilton Straight gantry truss
        static constexpr double SilverstoneAnchorHeightCm = 692.0;   // [Real] cm, above local road ground (pods hang cleanly to Z=575 cm > 5.5 m FIA min)

        // Spa-Francorchamps SM_SpaStartGantry (X=-82..+82 cm box bridge, soffit at Z=780 cm above Station 0 tarmac).
        static constexpr double SpaAnchorForwardOffsetCm    = -56.0; // [Real] cm, front underside of Spa gantry bridge so P1 upward sightline is never occluded
        static constexpr double SpaAnchorHeightCm           = 755.0; // [Real] cm, above Station 0 crowned tarmac (crossbar embeds cleanly into Z=780 cm soffit)

        // Suzuka Circuit FIA Main Straight gantry (Wave 1B plug-in; bottom of pods at 638 cm >= 550 cm FIA min).
        static constexpr double SuzukaAnchorForwardOffsetCm = -56.0; // [Real] cm, front underside of Suzuka gantry bridge facing P1..P8 grid
        static constexpr double SuzukaAnchorHeightCm        = 755.0; // [Real] cm, above Station 0 crowned tarmac on -2.4% Main Straight

        // Autodromo Nazionale Monza FIA Rettifilo Main Straight gantry (soffit at 780 cm, bottom of pods at 638 cm >= 550 cm).
        static constexpr double MonzaAnchorForwardOffsetCm  = -56.0; // [Real] cm, front underside of Monza gantry bridge facing P1..P20 grid
        static constexpr double MonzaAnchorHeightCm         = 755.0; // [Real] cm, above Station 0 crowned tarmac on Rettifilo straight

        // --- ACES-Safe Emissive & Smoked-Glass PBR Parameters (for /Game/Surface/M_Car.M_Car) ---
        // Near-zero G + slight B on crimson red counteracts UE 5.9 ACES Filmic red->orange hue twist;
        // blue-leaning emerald green avoids ACES yellow-lime washout in bright afternoon sunlight.
        static constexpr float RedLitGlow           = 14.0f; // [Tuned] M_Car Glow multiplier for active FIA crimson red LED pods
        static constexpr float GreenLitGlow         = 13.0f; // [Tuned] M_Car Glow multiplier for active FIA emerald green GO pods
        static constexpr float OffGlow              = 0.0f;  // [Real]  Zero emissive output when unlit

        static constexpr float HousingRoughness     = 0.44f; // [Tuned] Matte anthracite powder-coated structural steel
        static constexpr float HousingMetallic      = 0.58f; // [Tuned] Painted structural steel gantry housing
        static constexpr float HousingSpecular      = 0.50f; // [Tuned] Neutral dielectric/metal specular response

        static constexpr float LensRoughness        = 0.08f; // [Tuned] Smooth optical polycarbonate smoked lens cover
        static constexpr float LensMetallic         = 0.05f; // [Tuned] Dielectric polycarbonate optical surface
        static constexpr float LensSpecular         = 0.85f; // [Tuned] Crisp clear-glass specular reflection
        static constexpr float LensClearCoat        = 1.00f; // [Tuned] Full clear optical dome outer coat
        static constexpr float LensCoatRoughness    = 0.03f; // [Tuned] Mirror-gloss polycarbonate dome outer finish

        static inline const FLinearColor HousingColor  = FLinearColor(0.016f, 0.018f, 0.022f, 1.0f); // Matte anthracite FIA carbon-steel housing
        static inline const FLinearColor RedLitColor   = FLinearColor(1.000f, 0.004f, 0.018f, 1.0f); // ACES-safe vivid FIA crimson red
        static inline const FLinearColor RedOffColor   = FLinearColor(0.024f, 0.006f, 0.007f, 1.0f); // Dark smoked ruby glass (unlit)
        static inline const FLinearColor GreenLitColor = FLinearColor(0.008f, 0.960f, 0.180f, 1.0f); // ACES-safe vivid motorsport emerald green
        static inline const FLinearColor GreenOffColor = FLinearColor(0.006f, 0.020f, 0.011f, 1.0f); // Dark smoked emerald glass (unlit)

        static_assert(PodCount == 5, "FIA standing-start gantry must have exactly 5 light pod columns.");
        static_assert(GreenGoHoldDurationS > 0.0, "Green GO hold duration must be strictly positive.");
        static_assert(PodSpacingCm > PodWidthCm, "Adjacent FIA pod housings must have visible dark separation.");
        static_assert(PodWidthCm > 2.0 * LensRadiusCm, "Optical lenses must fit cleanly inside each pod housing.");
        static_assert(RedLitGlow > 0.0f && GreenLitGlow > 0.0f && OffGlow == 0.0f, "Emissive intensities must be valid.");
    };

    // Runtime visual state for the 3D overhead FIA start gantry light bar.
    struct FStartGantryLightState
    {
        int32 LitRedPods = 0;   // [0..5] leftmost N red pod columns illuminated
        bool bGreenLit = false; // true during GO! emerald green signal hold

        bool operator==(const FStartGantryLightState& Other) const
        {
            return LitRedPods == Other.LitRedPods && bGreenLit == Other.bGreenLit;
        }
        bool operator!=(const FStartGantryLightState& Other) const
        {
            return !(*this == Other);
        }
    };

    // Pure deterministic mapping from TourStart::FTourStartSequenceState to 3D gantry lights.
    // Zero UObject / World dependency so headless unit tests verify every race/qualifying/menu/restart transition.
    inline FStartGantryLightState EvaluateGantryState(
        const TourStart::FTourStartSequenceState& Seq,
        bool bInMenuShowcase = false,
        bool bAllowInstantGreenPulse = true)
    {
        FStartGantryLightState Out;
        if (bInMenuShowcase)
        {
            return Out;
        }

        if (Seq.IsHoldActive())
        {
            Out.LitRedPods = FMath::Clamp(Seq.LitRedLights, 0, FConfig::PodCount);
            Out.bGreenLit = false;
            return Out;
        }

        // Lights out / active racing: red pods snap strictly OFF; green GO illuminates
        // for [0, GreenGoHoldDurationS) seconds after launch, then all pods turn cleanly OFF.
        Out.LitRedPods = 0;
        const bool bPostStandingStart =
            Seq.bEnabled && (Seq.ElapsedS >= TourStart::FStartSequenceConfig::TotalHoldDurationS);
        const bool bInstantGreenLaunch = !Seq.bEnabled && bAllowInstantGreenPulse;
        if ((bPostStandingStart || bInstantGreenLaunch)
            && FMath::IsFinite(Seq.RaceElapsedS)
            && Seq.RaceElapsedS >= 0.0
            && Seq.RaceElapsedS < FConfig::GreenGoHoldDurationS)
        {
            Out.bGreenLit = true;
        }
        return Out;
    }

    // Build all 7 procedural mesh sections (1 housing + 5 red pod columns + 1 green GO row)
    // and initialize cached zero-allocation MIDs on TargetMesh.
    void BuildStartGantryMeshAndMaterials(
        UObject* Outer,
        UProceduralMeshComponent* TargetMesh,
        TObjectPtr<UMaterialInstanceDynamic>& OutHousingMID,
        TArray<TObjectPtr<UMaterialInstanceDynamic>>& OutRedMIDs,
        TObjectPtr<UMaterialInstanceDynamic>& OutGreenMID);

    // Apply lit/unlit color & Glow parameters onto cached MIDs (zero allocations).
    void ApplyGantryStateToMaterials(
        const FStartGantryLightState& State,
        const TArray<TObjectPtr<UMaterialInstanceDynamic>>& RedMIDs,
        UMaterialInstanceDynamic* GreenMID);
}
