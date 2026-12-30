#pragma once

#include "CoreMinimal.h"
#include "TourCircuitSurvey.h"
#include "../Vehicle/TourVehicleTypes.h"

class ATourTrack;

namespace TourTrackRegistry
{
    enum class ETourCircuitId : uint8
    {
        SilverstoneGP = 0,
        SpaFrancorchamps = 1,
        SuzukaGP = 2,
        MonzaGP = 3,
        Count
    };

    using FTourTrackId = ETourCircuitId;

    // Main-menu live 3D showcase camera preset (Orbit / TopDown / Cinematic).
    struct FShowcaseCameraPreset
    {
        FVector TargetCm = FVector::ZeroVector;
        double AzimuthBaseDeg = 0.0;
        double AzimuthSwingDeg = 18.0;
        double AzimuthFreqRadS = 0.16;
        double DistanceCm = 30000.0;
        double AltitudeCm = 8000.0;
        double AltitudeSwingCm = 600.0;
        double AltitudeFreqRadS = 0.22;
        double RightFrameBiasCm = 5000.0;
        double TargetUpBiasCm = 0.0;
        double TargetZBiasCm = 300.0;
        float FovDeg = 46.f;
        bool bAutoFrameOverview = false;
        double OverviewElevationDeg = 54.0;
        double OverviewLeftStationM = 0.0;
        double OverviewRightStationM = 0.0;
        double FocusStationsM[4] = {0.0, 0.0, 0.0, 0.0};
        int32 FocusStationCount = 0;
        FVector FocusLandmarkCm = FVector::ZeroVector;
        bool bHasFocusLandmark = false;
        const TCHAR* Caption = TEXT("");
        const TCHAR* CaptionZh = TEXT("");
        const TCHAR* ShortDescription = TEXT("");
    };

    // Data-driven corner highlight card metadata for Menu CIRCUIT details (EN + zh-CN).
    struct FTrackHighlightDesc
    {
        const TCHAR* Code = TEXT("");
        const TCHAR* Name = TEXT("");
        const TCHAR* Note = TEXT("");
        const TCHAR* NoteZh = TEXT("");
    };

    // Data-driven 2D circuit diagram landmark callout (station in metres -> surveyed point).
    struct FDiagramLandmarkSpec
    {
        const TCHAR* Label = TEXT("");
        double StationM = 0.0;
        FVector2D Offset = FVector2D::ZeroVector;
        bool bHighlight = false;
    };

    // Per-circuit world atmosphere preset (consumed by FTourLookDev).
    struct FAtmospherePreset
    {
        // Legacy midday fields (retained for backward compatibility)
        float SunPitchDeg = -31.f;
        float SunYawDeg = 134.f;
        float SunIntensityLux = 10.5f;
        FLinearColor SunTint = FLinearColor(1.0f, 0.96f, 0.90f);
        float FogDensity = 0.0018f;
        float FogHeightFalloff = 0.22f;
        float CloudCoverage = 0.42f;
        float SkyIntensity = 1.0f;

        // Per-time-of-day physical sun arcs (authentic latitude & east->south->west azimuths)
        float MorningSunPitchDeg = -16.0f;
        float MorningSunYawDeg = 64.0f;
        float MorningSunIntensityLux = 9.2f;

        float NoonSunPitchDeg = -48.0f;
        float NoonSunYawDeg = -46.0f;
        float NoonSunIntensityLux = 11.4f;

        float DuskSunPitchDeg = -9.5f;
        float DuskSunYawDeg = -126.0f;
        float DuskSunIntensityLux = 8.2f;

        // Per-circuit Noon + Clear aerial, fog, skylight & shadow reach baseline
        float BaseFogStartDistanceCm = 22000.0f;
        float BaseFogMaxOpacity = 0.22f;
        float BaseAerialViewDistanceScale = 0.95f;
        float BaseAerialStartDepthKm = 0.14f;
        float BaseMieScatteringScale = 0.0018f;
        float BaseSkyLightIntensity = 1.50f;
        float DriveShadowDistanceCm = 22000.0f;
        FLinearColor BaseSkyLuminance = FLinearColor(0.95f, 0.985f, 1.03f);

        // Data-driven Noon sun/skylight tints (optional override; neutral defaults preserve existing circuits)
        bool bOverrideNoonTints = false;
        FLinearColor NoonSunTint = FLinearColor(1.0f, 0.985f, 0.955f);
        FLinearColor NoonSkyLightTint = FLinearColor(1.035f, 1.005f, 0.955f);

        // Visuals 3.1A: Data-driven per-circuit Morning/Dusk tints, Dusk shadow/exposure balance, and
        // height-fog Z anchor (neutral defaults keep Silverstone 100% bit-identical to baseline).
        bool bOverrideMorningTints = false;
        FLinearColor MorningSunTint = FLinearColor(1.0f, 0.92f, 0.81f);
        FLinearColor MorningSkyLuminance = FLinearColor(0.95f, 1.00f, 1.07f);
        FLinearColor MorningHighlightTint = FLinearColor(1.02f, 0.995f, 0.96f, 1.0f);

        bool bOverrideDuskTints = false;
        FLinearColor DuskSunTint = FLinearColor(1.0f, 0.74f, 0.48f);
        FLinearColor DuskSkyLuminance = FLinearColor(0.84f, 0.88f, 1.04f);
        FLinearColor DuskHighlightTint = FLinearColor(1.035f, 0.985f, 0.935f, 1.0f);
        float DuskExposureBiasAdjust = 0.0f;           // Bounded EV tweak at Dusk (clamped <= MaxDuskDryOnTrackExposureBiasDelta)
        float DuskLocalExposureShadowScale = 1.0f;     // Multiplies DuskLocalExposureShadowContrast (<1 lifts dense forest shadows)
        float FogBaseHeightCm = 0.0f;                  // World Z anchor (cm) for ExponentialHeightFog (aligns undulating valleys like Spa)

        // Optional lower-hemisphere bounce tint & OnTrack auto-exposure damping overrides
        // (defaults match TourLookDev neutral baseline so Silverstone is bit-identical)
        bool bOverrideLowerHemisphereTint = false;
        FLinearColor LowerHemisphereTint = FLinearColor(0.16f, 0.15f, 0.135f);
        // Visuals 3.0 Wave 1: Circuit-specific physical ground albedo & broadband atmospheric turbidity (tau)
        FLinearColor PhysicalGroundAlbedo = FLinearColor(0.160f, 0.150f, 0.135f);
        float AtmosphericTurbidity = 0.215f;
        float OnTrackExposureBiasOffset = 0.0f;
        float OnTrackAutoExposureSpeedUp = 2.5f;
        float OnTrackAutoExposureSpeedDown = 1.2f;
        float OnTrackAutoExposureMinBrightness = -0.50f;
        float OnTrackAutoExposureMaxBrightness = 0.55f;
    };

    // Heavy-corner AI telemetry benchmark zone (replaces Silverstone-only zone bounds).
    struct FTelemetryCornerZone
    {
        const TCHAR* Label = TEXT("");
        double BrakeWindowStartM = 0.0;
        double BrakeWindowEndM = 0.0;
        double ApexWindowStartM = 0.0;
        double ApexWindowEndM = 0.0;
        double ExitWindowStartM = 0.0;
        double ExitWindowEndM = 0.0;
    };

    // Automated photo-audit camera viewpoint (generalizes -TourSilverstone / -TourCircuitPhotos).
    struct FPhotoAuditView
    {
        const TCHAR* ShotName = TEXT("");
        double StationM = 0.0;
        double YawOffsetDeg = 0.0;
        double PitchDeg = 18.0;
        double RangeCm = 4000.0;
        float FovDeg = 70.f;
        bool bOverview = false;
    };

    struct FTourTrackDescriptor
    {
        ETourCircuitId CircuitId = ETourCircuitId::SilverstoneGP;
        FName TrackId = NAME_None;
        const TCHAR* DisplayName = TEXT("");
        const TCHAR* DisplayNameZh = TEXT("");
        const TCHAR* ShortName = TEXT("");
        const TCHAR* ShortNameZh = TEXT("");
        const TCHAR* CountryTag = TEXT("");
        const TCHAR* CountryZh = TEXT("");
        const TCHAR* Region = TEXT("");
        const TCHAR* LayoutId = TEXT("");
        const TCHAR* LayoutName = TEXT("");
        const TCHAR* LayoutNameZh = TEXT("");
        const TCHAR* LayoutTag = TEXT("");
        const TCHAR* LayoutTagZh = TEXT("");
        const TCHAR* LayoutDescription = TEXT("");
        const TCHAR* Direction = TEXT("Clockwise");
        const TCHAR* DirectionZh = TEXT("");
        const TCHAR* Description = TEXT("");
        const TCHAR* CharacterSummary = TEXT("");
        const TCHAR* CharacterSummaryZh = TEXT("");
        const TCHAR* LayoutSource = TEXT("");
        TArray<FString> Aliases;

        double LengthM = 0.0;
        double ElevationGainM = 0.0;
        double AltitudeM = 0.0;
        int32 CornerCount = 0;
        int32 SectorCount = 3;
        double SectorFractions[2] = {178.0 / 600.0, 419.0 / 600.0};
        bool bExposedInMenu = true;
        bool bUseRealElevationInDiorama = false;

        const TCHAR* ContentBinDir = TEXT("");
        const TCHAR* ContentTrackRoot = TEXT("");
        const TCHAR* AsphaltMaterial = TEXT("/Game/Track/M_Circuit.M_Circuit");
        const TCHAR* VergeMaterial = TEXT("/Game/Track/M_Verge.M_Verge");
        const TCHAR* WeatheringMaterial = TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering");
        TArray<FString> PrewarmMaterials;
        const TCHAR* NaniteManifestRelPath = TEXT("");
        const TCHAR* NaniteAssetRoot = TEXT("");
        double GantryAnchorForwardOffsetCm = -56.0; // [Real] cm, longitudinal offset from Station 0
        double GantryAnchorHeightCm = 755.0;        // [Real] cm, height above Station 0 road surface

        TourCircuit::FKerbStyle KerbStyle;
        FAtmospherePreset Atmosphere;
        FShowcaseCameraPreset ShowcaseCameras[3]; // [0]=Orbit, [1]=TopDown, [2]=Cinematic
        TArray<FString> CornerNames;
        TArray<FString> BendLabels;
        TArray<FTrackHighlightDesc> Highlights;
        TArray<FDiagramLandmarkSpec> DiagramLandmarks;
        FTelemetryCornerZone TelemetryZones[3];
        TArray<FPhotoAuditView> PhotoAuditViews;
        double MinimapAspectBias = 1.48;
        double DiagramRotationDeg = 0.0;
        // Physics 1.3 Pillar 1: Circuit-specific FIA GT3 aero trim package & coupled brake cooling duct opening.
        ETourAeroTrimPackage DefaultAeroTrim = ETourAeroTrimPackage::SilverstoneBaseline;
        double DefaultBrakeDuctOpening = 0.70;

        TFunction<TSharedRef<const TourCircuit::FTourCircuitSurvey>()> BuildSurvey;
        TFunction<void(ATourTrack&, const TourCircuit::FTourCircuitSurvey&)> BuildWorldTrack;
    };

    struct UNREALTOUR_API FTourTrackRegistry
    {
        static const TArray<FTourTrackDescriptor>& All();
        static TArray<const FTourTrackDescriptor*> MenuTracks();
        static FString NormalizeId(const FString& Raw);
        static const FTourTrackDescriptor* Find(const FString& IdOrAlias);
        static const FTourTrackDescriptor* FindById(ETourCircuitId Id);
        static const FTourTrackDescriptor& ById(ETourCircuitId Id);
        // Resolves CLI priority: -TourTrack= > -Track= > SilverstoneGP default.
        static const FTourTrackDescriptor& SelectedFromCommandLine();
        static TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey(ETourCircuitId Id);
        // Authoritative world-space XY extent (cm) of the rendered terrain/ground mesh per circuit.
        static FBox2D GetRenderedTerrainBoundsCm(ETourCircuitId Id);
    };

    // Free-function facade matching TourVehicleRegistry & RFC-MultiTrack-And-Spa conventions.
    UNREALTOUR_API const TArray<FTourTrackDescriptor>& All();
    UNREALTOUR_API TArray<const FTourTrackDescriptor*> MenuTracks();
    UNREALTOUR_API FString NormalizeId(const FString& Raw);
    UNREALTOUR_API const FTourTrackDescriptor* Find(const FString& IdOrAlias);
    UNREALTOUR_API const FTourTrackDescriptor* FindById(ETourCircuitId Id);
    UNREALTOUR_API const FTourTrackDescriptor& ById(ETourCircuitId Id);
    UNREALTOUR_API const FTourTrackDescriptor& SelectedFromCommandLine();
    UNREALTOUR_API TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey(ETourCircuitId Id);
    UNREALTOUR_API FBox2D GetRenderedTerrainBoundsCm(ETourCircuitId Id);
}

using ETourCircuitId = TourTrackRegistry::ETourCircuitId;
using FTourTrackId = TourTrackRegistry::FTourTrackId;
using FTourTrackDescriptor = TourTrackRegistry::FTourTrackDescriptor;
using FTourTrackRegistry = TourTrackRegistry::FTourTrackRegistry;
