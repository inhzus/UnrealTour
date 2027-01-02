#include "TourTrackRegistry.h"
#include "CircuitScenery.h"
#include "SuzukaSurveyMeta.h"
#include "MonzaSurveyMeta.h"
#include "TourStartGantryLights.h"
#include "TourTrack.h"
#include "TourTrackSceneryCommon.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourCircuit
{
    TSharedRef<const FTourCircuitSurvey> BuildSilverstoneSurvey();
    TSharedRef<const FTourCircuitSurvey> BuildSpaSurvey();
    TSharedRef<const FTourCircuitSurvey> BuildSuzukaSurvey();
    TSharedRef<const FTourCircuitSurvey> BuildMonzaSurvey();
}

namespace TourTrackRegistry
{
namespace
{
    FTourTrackDescriptor MakeSilverstoneDescriptor()
    {
        FTourTrackDescriptor D;
        D.CircuitId = ETourCircuitId::SilverstoneGP;
        D.TrackId = FName(TEXT("silverstone-2024-gp"));
        D.DisplayName = TEXT("Silverstone Circuit");
        D.DisplayNameZh = TEXT("\u94F6\u77F3\u8D5B\u9053 GP");
        D.ShortName = TEXT("Silverstone GP");
        D.ShortNameZh = TEXT("\u94F6\u77F3 GP");
        D.CountryTag = TEXT("UK");
        D.CountryZh = TEXT("\u82F1\u56FD");
        D.Region = TEXT("Northamptonshire, United Kingdom");
        D.LayoutId = TEXT("gp-2024");
        D.LayoutName = TEXT("2024 Grand Prix");
        D.LayoutNameZh = TEXT("2024 \u5927\u5956\u8D5B\u5E03\u5C40");
        D.LayoutTag = TEXT("GRAND PRIX");
        D.LayoutTagZh = TEXT("GP \u8D5B\u9053");
        D.LayoutDescription = TEXT("Surveyed GP loop through the short-course junctions (current game layout)");
        D.Direction = TEXT("Clockwise");
        D.DirectionZh = TEXT("\u987A\u65F6\u9488");
        D.Description = TEXT("Surveyed 2024 Grand Prix loop. Clockwise, 11.1 m FIA elevation relief, 18 numbered bends from Abbey to Club with variable 12.4-17.2 m road width and kerbed corner complexes.");
        D.CharacterSummary = TEXT("High-downforce British GP classic \u00B7 fast aero sweeps \u00B7 rapid Esses");
        D.CharacterSummaryZh = TEXT("\u9AD8\u4E0B\u538B\u529B\u82F1\u56FD\u5927\u5956\u8D5B\u7ECF\u5178\u8D5B\u9053 \u00B7 \u9AD8\u901F\u6C14\u52A8\u5F2F \u00B7 \u8FDE\u7EED S \u5F2F");
        D.LayoutSource = TEXT("Tools/Track/BuildSilverstone.py  /  Source/UnrealTour/Track/Silverstone.inl");
        D.Aliases = {
            TEXT("silverstone"), TEXT("silverstone-gp"), TEXT("silverstone-2024-gp"),
            TEXT("silverstone2024"), TEXT("ss"), TEXT("gb")
        };

        D.LengthM = 5891.0;
        D.ElevationGainM = 11.1;
        D.AltitudeM = 153.0;
        D.CornerCount = 18;
        D.SectorCount = 3;
        D.SectorFractions[0] = 178.0 / 600.0;
        D.SectorFractions[1] = 419.0 / 600.0;
        D.bExposedInMenu = true;
        D.bUseRealElevationInDiorama = false;

        D.ContentBinDir = TEXT("Silverstone");
        D.ContentTrackRoot = TEXT("/Game/Track/Silverstone");
        D.AsphaltMaterial = TEXT("/Game/Track/M_Circuit.M_Circuit");
        D.VergeMaterial = TEXT("/Game/Track/M_Verge.M_Verge");
        D.WeatheringMaterial = TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering");
        D.PrewarmMaterials = {
            TEXT("/Game/Track/M_Circuit.M_Circuit"),
            TEXT("/Game/Track/M_Verge.M_Verge"),
            TEXT("/Game/Track/M_InfieldPaving.M_InfieldPaving"),
            TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering"),
            TEXT("/Game/Track/Silverstone/M_Venue.M_Venue"),
            TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"),
            TEXT("/Game/Track/Silverstone/M_SilverstoneRunoff.M_SilverstoneRunoff"),
            TEXT("/Game/Track/Silverstone/M_SilverstoneGravel.M_SilverstoneGravel"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageBark.M_HybridFoliageBark"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageCore.M_HybridFoliageCore"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageLeaf.M_HybridFoliageLeaf"),
        };
        D.NaniteManifestRelPath = TEXT("Silverstone/VenueNanite.manifest");
        D.NaniteAssetRoot = TEXT("/Game/Track/Silverstone/Nanite");
        D.GantryAnchorForwardOffsetCm = -12.0;
        D.GantryAnchorHeightCm = 692.0;
        D.MinimapAspectBias = 1.32;
        D.DefaultAeroTrim = ETourAeroTrimPackage::SilverstoneBaseline;
        D.DefaultBrakeDuctOpening = 0.70;

        // British crisp afternoon atmosphere (matches FTourLookDev::ConfigureWorldAtmosphere & Showroom rig)
        D.Atmosphere.SunPitchDeg = -31.f;
        D.Atmosphere.SunYawDeg = -46.f;
        D.Atmosphere.SunIntensityLux = 11.4f;
        D.Atmosphere.SunTint = TourCircuit::TrackPalette::SilverstoneSunTint;
        D.Atmosphere.FogDensity = 0.0026f;
        D.Atmosphere.FogHeightFalloff = 0.26f;
        D.Atmosphere.CloudCoverage = 0.42f;
        D.Atmosphere.SkyIntensity = 1.50f;
        D.Atmosphere.MorningSunPitchDeg = -16.0f;
        D.Atmosphere.MorningSunYawDeg = 64.0f;
        D.Atmosphere.MorningSunIntensityLux = 9.2f;
        D.Atmosphere.NoonSunPitchDeg = -48.0f;
        D.Atmosphere.NoonSunYawDeg = -46.0f;
        D.Atmosphere.NoonSunIntensityLux = 11.4f;
        D.Atmosphere.DuskSunPitchDeg = -9.5f;
        D.Atmosphere.DuskSunYawDeg = -126.0f;
        D.Atmosphere.DuskSunIntensityLux = 8.2f;
        D.Atmosphere.BaseFogStartDistanceCm = 22000.0f;
        D.Atmosphere.BaseFogMaxOpacity = 0.22f;
        D.Atmosphere.BaseAerialViewDistanceScale = 0.95f;
        D.Atmosphere.BaseAerialStartDepthKm = 0.14f;
        D.Atmosphere.BaseMieScatteringScale = 0.0018f;
        D.Atmosphere.BaseSkyLightIntensity = 1.50f;
        D.Atmosphere.DriveShadowDistanceCm = 22000.0f;
        D.Atmosphere.BaseSkyLuminance = TourCircuit::TrackPalette::SilverstoneSkyLum;
        D.Atmosphere.PhysicalGroundAlbedo = FLinearColor(0.160f, 0.150f, 0.135f); // Northamptonshire tarmac + parkland
        D.Atmosphere.AtmosphericTurbidity = 0.215f;

        // [0] Orbit: Hero Wing, Hamilton Straight & Abbey showcase (clear of Main Grandstand & UI)
        D.ShowcaseCameras[0].TargetCm = FVector(14500.0, -9400.0, 200.0);
        D.ShowcaseCameras[0].AzimuthBaseDeg = -142.0;
        D.ShowcaseCameras[0].AzimuthSwingDeg = 5.0;
        D.ShowcaseCameras[0].AzimuthFreqRadS = 0.16;
        D.ShowcaseCameras[0].DistanceCm = 44500.0;
        D.ShowcaseCameras[0].AltitudeCm = 20000.0;
        D.ShowcaseCameras[0].AltitudeSwingCm = 450.0;
        D.ShowcaseCameras[0].AltitudeFreqRadS = 0.20;
        D.ShowcaseCameras[0].RightFrameBiasCm = -7200.0;
        D.ShowcaseCameras[0].TargetUpBiasCm = 200.0;
        D.ShowcaseCameras[0].TargetZBiasCm = -1000.0;
        D.ShowcaseCameras[0].FovDeg = 54.f;
        D.ShowcaseCameras[0].FocusStationsM[0] = 0.0;   // Start/Finish
        D.ShowcaseCameras[0].FocusStationsM[1] = 146.0; // The Wing / Hamilton Straight mid
        D.ShowcaseCameras[0].FocusStationsM[2] = 290.0; // Abbey
        D.ShowcaseCameras[0].FocusStationCount = 3;
        D.ShowcaseCameras[0].Caption = TEXT("HERO AERIAL  /  HAMILTON STRAIGHT & THE WING");
        D.ShowcaseCameras[0].CaptionZh = TEXT("\u6C49\u5BC6\u5C14\u987F\u76F4\u9053 \u00B7 The Wing");
        D.ShowcaseCameras[0].ShortDescription = TEXT("Aerial hero sweep over The Wing & Abbey");

        // [1] TopDown: Pillar 1 Auto-Framed Full-Circuit Helicopter Overview (100% UI-safe containment)
        D.ShowcaseCameras[1].bAutoFrameOverview = true;
        D.ShowcaseCameras[1].OverviewElevationDeg = 54.0;
        D.ShowcaseCameras[1].OverviewLeftStationM = 5560.0;  // Club (left on 2D diagram)
        D.ShowcaseCameras[1].OverviewRightStationM = 2960.0; // Copse (right on 2D diagram)
        D.ShowcaseCameras[1].TargetCm = FVector(42947.0, 8570.0, 357.0);
        D.ShowcaseCameras[1].AzimuthBaseDeg = 71.7;
        D.ShowcaseCameras[1].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[1].AzimuthFreqRadS = 0.14;
        D.ShowcaseCameras[1].DistanceCm = 155000.0;
        D.ShowcaseCameras[1].AltitudeCm = 213300.0;
        D.ShowcaseCameras[1].AltitudeSwingCm = 0.0;
        D.ShowcaseCameras[1].AltitudeFreqRadS = 0.0;
        D.ShowcaseCameras[1].RightFrameBiasCm = -26638.0;
        D.ShowcaseCameras[1].TargetUpBiasCm = 3805.0;
        D.ShowcaseCameras[1].TargetZBiasCm = 0.0;
        D.ShowcaseCameras[1].FovDeg = 60.f;
        D.ShowcaseCameras[1].Caption = TEXT("HELICOPTER OVERVIEW  /  SILVERSTONE GP VENUE");
        D.ShowcaseCameras[1].CaptionZh = TEXT("\u94F6\u77F3 GP \u5168\u56FE");
        D.ShowcaseCameras[1].ShortDescription = TEXT("Auto-framed helicopter overview of Silverstone GP");

        // [2] Cinematic: True Maggotts-Becketts-Chapel high-speed S-curves (s = 3725 m)
        D.ShowcaseCameras[2].TargetCm = FVector(78000.0, 38500.0, 770.0);
        D.ShowcaseCameras[2].AzimuthBaseDeg = -26.0;
        D.ShowcaseCameras[2].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[2].AzimuthFreqRadS = 0.18;
        D.ShowcaseCameras[2].DistanceCm = 48000.0;
        D.ShowcaseCameras[2].AltitudeCm = 20500.0;
        D.ShowcaseCameras[2].AltitudeSwingCm = 450.0;
        D.ShowcaseCameras[2].AltitudeFreqRadS = 0.22;
        D.ShowcaseCameras[2].RightFrameBiasCm = -400.0;
        D.ShowcaseCameras[2].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[2].TargetZBiasCm = -2800.0;
        D.ShowcaseCameras[2].FovDeg = 54.f;
        D.ShowcaseCameras[2].FocusStationsM[0] = 3560.0; // Maggotts
        D.ShowcaseCameras[2].FocusStationsM[1] = 3725.0; // Becketts
        D.ShowcaseCameras[2].FocusStationsM[2] = 3920.0; // Chapel
        D.ShowcaseCameras[2].FocusStationCount = 3;
        D.ShowcaseCameras[2].Caption = TEXT("TRACKSIDE SWEEP  /  MAGGOTTS & BECKETTS");
        D.ShowcaseCameras[2].CaptionZh = TEXT("Maggotts & Becketts \u8FDE\u7EED S \u5F2F");
        D.ShowcaseCameras[2].ShortDescription = TEXT("Trackside sweep over Maggotts, Becketts & Chapel");

        D.CornerNames = {
            TEXT("Abbey"), TEXT("Farm"), TEXT("Village"), TEXT("The Loop"), TEXT("Aintree"),
            TEXT("Brooklands"), TEXT("Luffield"), TEXT("Woodcote"), TEXT("Copse"), TEXT("Maggotts"),
            TEXT("Becketts"), TEXT("Chapel"), TEXT("Stowe"), TEXT("Vale"), TEXT("Club")
        };
        D.BendLabels = {
            TEXT("Abbey"), TEXT("Farm"), TEXT("Village"), TEXT("The Loop"), TEXT("Aintree"),
            TEXT("Brooklands"), TEXT("Luffield"), TEXT("Woodcote"), TEXT("Copse"), TEXT("Maggotts"),
            TEXT("Maggotts"), TEXT("Becketts"), TEXT("Becketts"), TEXT("Chapel"), TEXT("Stowe"),
            TEXT("Vale"), TEXT("Club"), TEXT("Club")
        };
        D.Highlights = {
            {TEXT("T1\u2013T2"),   TEXT("Abbey / Farm"),          TEXT("High-speed right-left entry; carry apex speed"),
             TEXT("\u9AD8\u901F\u53F3\u5DE6\u8FDE\u7EED\u5165\u5F2F\uFF0C\u4FDD\u6301\u5F2F\u5FC3\u901F\u5EA6")},
            {TEXT("T3\u2013T5"),   TEXT("Village / The Loop"),    TEXT("Technical infield sequence onto Wellington"),
             TEXT("\u5185\u573A\u6280\u672F\u7EC4\u5408\u5F2F\uFF0C\u8854\u63A5\u60E0\u7075\u987F\u76F4\u9053")},
            {TEXT("T6\u2013T7"),   TEXT("Brooklands / Luffield"), TEXT("Trail-brake left into long opening right"),
             TEXT("\u5E26\u5239\u5165\u5DE6\u5F2F\uFF0C\u8854\u63A5\u957F\u5F27\u5EA6\u53F3\u5F2F\u51FA\u5F2F")},
            {TEXT("T9"),           TEXT("Copse"),                 TEXT("250+ km/h aero commitment right-hander"),
             TEXT("250+ km/h \u9AD8\u901F\u6C14\u52A8\u53F3\u5F2F\uFF0C\u8003\u9A8C\u4E0B\u538B\u529B")},
            {TEXT("T10\u2013T14"), TEXT("Maggotts / Becketts"),   TEXT("Rapid L\u2013R\u2013L\u2013R Esses; prioritize Chapel exit"),
             TEXT("\u5FEB\u901F\u5DE6\u53F3\u8FDE\u7EED S \u5F2F\uFF0C\u91CD\u5728 Chapel \u51FA\u5F2F")},
            {TEXT("T15\u2013T18"), TEXT("Stowe / Vale / Club"),   TEXT("Late-brake sweeping right to final chicane"),
             TEXT("\u665A\u5239\u8F66\u9AD8\u901F\u53F3\u5F2F\uFF0C\u63A5\u7EC8\u70B9\u524D\u7EC4\u5408\u5F2F")},
        };
        D.DiagramLandmarks = {
            {TEXT("S/F"),        0.0,    FVector2D(  0., -18.), true},
            {TEXT("ABBEY"),      290.0,  FVector2D( 14., -15.), false},
            {TEXT("BROOKLANDS"), 1860.0, FVector2D(-62., -12.), false},
            {TEXT("COPSE"),      2960.0, FVector2D( 27.,  -3.), false},
            {TEXT("MAGGOTTS"),   3560.0, FVector2D( 35.,  12.), false},
            {TEXT("STOWE"),      4920.0, FVector2D(  4.,  15.), false},
            {TEXT("CLUB"),       5560.0, FVector2D(-28.,  -4.), false},
        };

        D.TelemetryZones[0] = {TEXT("Abbey"), 120.0, 300.0, 225.0, 345.0, 345.0, 410.0};
        D.TelemetryZones[1] = {TEXT("Brooklands"), 1550.0, 2020.0, 1880.0, 2120.0, 2120.0, 2210.0};
        D.TelemetryZones[2] = {TEXT("Stowe"), 4620.0, 5020.0, 4860.0, 5100.0, 5100.0, 5175.0};

        D.PhotoAuditViews = {
            {TEXT("01-grid"), -33.0, -7.0, 10.0, 1680.0, 70.f, false},
            {TEXT("02-becketts"), 3720.0, -11.0, 26.0, 6200.0, 72.f, false},
            {TEXT("03-stowe"), 4860.0, 15.0, 21.0, 4500.0, 72.f, false},
            {TEXT("04-club"), 5460.0, 12.0, 18.0, 3400.0, 73.f, false},
            {TEXT("05-overview"), 0.0, 0.0, 78.0, 155000.0, 79.f, true},
        };

        D.BuildSurvey = []() { return TourCircuit::BuildSilverstoneSurvey(); };
        D.BuildWorldTrack = [](ATourTrack& Track, const TourCircuit::FTourCircuitSurvey& Survey)
        {
            Track.BuildSilverstoneWorld(Survey);
        };
        return D;
    }

    FTourTrackDescriptor MakeSpaDescriptor()
    {
        FTourTrackDescriptor D;
        D.CircuitId = ETourCircuitId::SpaFrancorchamps;
        D.TrackId = FName(TEXT("spa-francorchamps-gp"));
        D.DisplayName = TEXT("Circuit de Spa-Francorchamps");
        D.DisplayNameZh = TEXT("\u65AF\u5E15\u8D5B\u9053");
        D.ShortName = TEXT("Spa-Francorchamps");
        D.ShortNameZh = TEXT("\u65AF\u5E15\u8D5B\u9053");
        D.CountryTag = TEXT("BELGIUM");
        D.CountryZh = TEXT("\u6BD4\u5229\u65F6");
        D.Region = TEXT("Stavelot, Ardennes, Belgium");
        D.LayoutId = TEXT("gp-24h");
        D.LayoutName = TEXT("FIA GT3 24h Grand Prix");
        D.LayoutNameZh = TEXT("FIA GT3 24 \u5C0F\u65F6\u5927\u5956\u8D5B\u5E03\u5C40");
        D.LayoutTag = TEXT("FIA 24H GP");
        D.LayoutTagZh = TEXT("FIA 24H GP");
        D.LayoutDescription = TEXT("7.004 km FIA Grade 1 Ardennes GP layout with 19 corners and 102.2 m vertical relief");
        D.Direction = TEXT("Clockwise");
        D.DirectionZh = TEXT("\u987A\u65F6\u9488");
        D.Description = TEXT("Iconic 7.004 km Belgian Ardennes Grand Prix circuit featuring 102.2 m of elevation change, 19 flowing corners including La Source, Eau Rouge/Raidillon, Pouhon, Blanchimont, and the Bus Stop chicane.");
        D.CharacterSummary = TEXT("Ardennes forest roller-coaster \u00B7 102.2 m relief \u00B7 high-speed climbs");
        D.CharacterSummaryZh = TEXT("\u963F\u767B\u68EE\u6797\u8FC7\u5C71\u8F66\u8D5B\u9053 \u00B7 102.2 m \u6D77\u62D4\u843D\u5DEE \u00B7 \u9AD8\u901F\u722C\u5761");
        D.LayoutSource = TEXT("Tools/Track/Spa/BuildSpaSurvey.py  /  Source/UnrealTour/Track/SpaSurvey.inl");
        D.Aliases = {
            TEXT("spa"), TEXT("spa-gp"), TEXT("spa-francorchamps"),
            TEXT("spa-francorchamps-gp"), TEXT("francorchamps"), TEXT("be")
        };

        D.LengthM = 7004.0;
        D.ElevationGainM = 102.2;
        D.AltitudeM = 430.0;
        D.CornerCount = 19;
        D.SectorCount = 3;
        D.SectorFractions[0] = 2210.0 / 7004.0;
        D.SectorFractions[1] = 5180.0 / 7004.0;
        // Stage 2 UI exposes Spa-Francorchamps in the Main Menu selector alongside Silverstone GP.
        D.bExposedInMenu = true;
        D.bUseRealElevationInDiorama = true;

        D.ContentBinDir = TEXT("Spa");
        D.ContentTrackRoot = TEXT("/Game/Track/Spa");
        D.AsphaltMaterial = TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt");
        D.VergeMaterial = TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain");
        D.WeatheringMaterial = TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering");
        D.PrewarmMaterials = {
            TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"),
            TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"),
            TEXT("/Game/Track/Spa/Materials/M_SpaRunoff.M_SpaRunoff"),
            TEXT("/Game/Track/Spa/Materials/M_SpaGravel.M_SpaGravel"),
            TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain"),
            TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco"),
            TEXT("/Game/Track/Spa/Materials/M_SpaTyreWall.M_SpaTyreWall"),
            TEXT("/Game/Track/Spa/Materials/M_SpaStructure.M_SpaStructure"),
            TEXT("/Game/Track/Spa/Materials/M_SpaWeathering.M_SpaWeathering"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageBark.M_HybridFoliageBark"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageCore.M_HybridFoliageCore"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageLeaf.M_HybridFoliageLeaf"),
        };
        D.NaniteManifestRelPath = TEXT("Spa/VenueNanite.manifest");
        D.NaniteAssetRoot = TEXT("/Game/Track/Spa/Nanite");
        D.GantryAnchorForwardOffsetCm = -56.0;
        D.GantryAnchorHeightCm = 755.0;
        D.MinimapAspectBias = 1.45;
        D.DefaultAeroTrim = ETourAeroTrimPackage::SpaMediumLow;
        D.DefaultBrakeDuctOpening = 0.65;

        // Classic Spa Red-Yellow FIA Kerbs
        D.KerbStyle.WidthCm = 103.0;
        D.KerbStyle.PeakHeightCm = 4.95;
        D.KerbStyle.RibPitchCm = 66.7;
        D.KerbStyle.InnerLipCm = 14.0;
        D.KerbStyle.PrimaryColor = TourCircuit::TrackPalette::SpaKerbRed;
        D.KerbStyle.SecondaryColor = TourCircuit::TrackPalette::SpaKerbYellow;
        D.KerbStyle.AntiCutColor = TourCircuit::TrackPalette::SilverstoneAstroturf;
        D.KerbStyle.bUseAntiCutAstro = true;

        // Ardennes crisp afternoon atmosphere (raking cross-light sculpting Eau Rouge/Raidillon & Kemmel)
        D.Atmosphere.SunPitchDeg = -30.f;
        D.Atmosphere.SunYawDeg = -58.f;
        D.Atmosphere.SunIntensityLux = 11.0f;
        D.Atmosphere.SunTint = TourCircuit::TrackPalette::SpaSunTint;
        D.Atmosphere.FogDensity = 0.0020f;
        D.Atmosphere.FogHeightFalloff = 0.14f;
        D.Atmosphere.FogBaseHeightCm = 3200.0f; // +32 m Ardennes valley mid-floor (Spa spans 0..102.2 m, mean 44.6 m)
        D.Atmosphere.CloudCoverage = 0.46f;
        D.Atmosphere.SkyIntensity = 1.0f;
        D.Atmosphere.MorningSunPitchDeg = -15.5f;
        D.Atmosphere.MorningSunYawDeg = 52.0f;
        D.Atmosphere.MorningSunIntensityLux = 9.0f;
        D.Atmosphere.NoonSunPitchDeg = -49.0f;
        D.Atmosphere.NoonSunYawDeg = -58.0f;
        D.Atmosphere.NoonSunIntensityLux = 11.2f;
        D.Atmosphere.DuskSunPitchDeg = -9.0f;
        D.Atmosphere.DuskSunYawDeg = -134.0f;
        D.Atmosphere.DuskSunIntensityLux = 7.9f;
        D.Atmosphere.BaseFogStartDistanceCm = 24000.0f;
        D.Atmosphere.BaseFogMaxOpacity = 0.25f;
        D.Atmosphere.BaseAerialViewDistanceScale = 1.05f;
        D.Atmosphere.BaseAerialStartDepthKm = 0.14f;
        D.Atmosphere.BaseMieScatteringScale = 0.0021f;
        D.Atmosphere.BaseSkyLightIntensity = 1.50f;
        D.Atmosphere.DriveShadowDistanceCm = 22000.0f;
        D.Atmosphere.BaseSkyLuminance = TourCircuit::TrackPalette::SpaSkyLum;
        D.Atmosphere.bOverrideDuskTints = true;
        D.Atmosphere.DuskSunTint = FLinearColor(1.0f, 0.76f, 0.52f);
        D.Atmosphere.DuskSkyLuminance = FLinearColor(0.86f, 0.91f, 1.06f);
        D.Atmosphere.DuskHighlightTint = FLinearColor(1.030f, 0.990f, 0.950f, 1.0f);
        D.Atmosphere.DuskExposureBiasAdjust = 0.06f;       // +0.22/+0.24 EV Ardennes pine-valley Dusk balance (<= 0.24 ceiling)
        D.Atmosphere.DuskLocalExposureShadowScale = 0.94f; // Preserves Eau Rouge / Kemmel spruce shadow legibility
        D.Atmosphere.PhysicalGroundAlbedo = FLinearColor(0.142f, 0.152f, 0.132f); // Ardennes dark shale + conifer forest
        D.Atmosphere.AtmosphericTurbidity = 0.228f;
        D.Atmosphere.OnTrackAutoExposureSpeedUp = 2.0f;    // Ardennes forest-canyon anti-pumping speeds
        D.Atmosphere.OnTrackAutoExposureSpeedDown = 1.1f;
        D.Atmosphere.OnTrackAutoExposureMinBrightness = -0.60f;
        D.Atmosphere.OnTrackAutoExposureMaxBrightness = 0.55f;

        // [0] Orbit: Eau Rouge / Raidillon steep 16.8% uphill showcase (s = 896 m)
        D.ShowcaseCameras[0].TargetCm = FVector(-43000.0, -77800.0, 1200.0);
        D.ShowcaseCameras[0].AzimuthBaseDeg = -164.0;
        D.ShowcaseCameras[0].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[0].AzimuthFreqRadS = 0.16;
        D.ShowcaseCameras[0].DistanceCm = 46000.0;
        D.ShowcaseCameras[0].AltitudeCm = 17500.0;
        D.ShowcaseCameras[0].AltitudeSwingCm = 450.0;
        D.ShowcaseCameras[0].AltitudeFreqRadS = 0.20;
        D.ShowcaseCameras[0].RightFrameBiasCm = 1000.0;
        D.ShowcaseCameras[0].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[0].TargetZBiasCm = -2000.0;
        D.ShowcaseCameras[0].FovDeg = 54.f;
        D.ShowcaseCameras[0].FocusStationsM[0] = 770.0;  // Endurance descent into Eau Rouge
        D.ShowcaseCameras[0].FocusStationsM[1] = 840.0;  // Eau Rouge compression
        D.ShowcaseCameras[0].FocusStationsM[2] = 960.0;  // Raidillon crest
        D.ShowcaseCameras[0].FocusStationsM[3] = 1120.0; // Kemmel Straight entry
        D.ShowcaseCameras[0].FocusStationCount = 4;
        D.ShowcaseCameras[0].Caption = TEXT("HERO AERIAL  /  EAU ROUGE & RAIDILLON");
        D.ShowcaseCameras[0].CaptionZh = TEXT("Eau Rouge & Raidillon \u722C\u5761");
        D.ShowcaseCameras[0].ShortDescription = TEXT("Aerial sweep over Eau Rouge & Raidillon climb");

        // [1] TopDown: Pillar 1 Auto-Framed Full Ardennes 7.004 km circuit overview
        D.ShowcaseCameras[1].bAutoFrameOverview = true;
        D.ShowcaseCameras[1].OverviewElevationDeg = 60.0;
        D.ShowcaseCameras[1].OverviewLeftStationM = 290.0;   // La Source (left on 2D diagram)
        D.ShowcaseCameras[1].OverviewRightStationM = 2250.0; // Les Combes (right on 2D diagram)
        D.ShowcaseCameras[1].TargetCm = FVector(-13386.0, -25960.0, 5110.0);
        D.ShowcaseCameras[1].AzimuthBaseDeg = 138.0;
        D.ShowcaseCameras[1].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[1].AzimuthFreqRadS = 0.14;
        D.ShowcaseCameras[1].DistanceCm = 198500.0;
        D.ShowcaseCameras[1].AltitudeCm = 273200.0;
        D.ShowcaseCameras[1].AltitudeSwingCm = 0.0;
        D.ShowcaseCameras[1].AltitudeFreqRadS = 0.0;
        D.ShowcaseCameras[1].RightFrameBiasCm = -34118.0;
        D.ShowcaseCameras[1].TargetUpBiasCm = 4874.0;
        D.ShowcaseCameras[1].TargetZBiasCm = 0.0;
        D.ShowcaseCameras[1].FovDeg = 60.f;
        D.ShowcaseCameras[1].Caption = TEXT("HELICOPTER OVERVIEW  /  SPA-FRANCORCHAMPS");
        D.ShowcaseCameras[1].CaptionZh = TEXT("\u65AF\u5E15\u8D5B\u9053\u5168\u56FE");
        D.ShowcaseCameras[1].ShortDescription = TEXT("Auto-framed helicopter overview of the 7.004 km Ardennes loop");

        // [2] Cinematic: True Pouhon fast double-apex downhill left (s = 3740 m)
        D.ShowcaseCameras[2].TargetCm = FVector(28400.0, -15000.0, 3800.0);
        D.ShowcaseCameras[2].AzimuthBaseDeg = -148.0;
        D.ShowcaseCameras[2].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[2].AzimuthFreqRadS = 0.18;
        D.ShowcaseCameras[2].DistanceCm = 43000.0;
        D.ShowcaseCameras[2].AltitudeCm = 19500.0;
        D.ShowcaseCameras[2].AltitudeSwingCm = 450.0;
        D.ShowcaseCameras[2].AltitudeFreqRadS = 0.22;
        D.ShowcaseCameras[2].RightFrameBiasCm = -7500.0;
        D.ShowcaseCameras[2].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[2].TargetZBiasCm = -1000.0;
        D.ShowcaseCameras[2].FovDeg = 54.f;
        D.ShowcaseCameras[2].FocusStationsM[0] = 3620.0; // Pouhon entry
        D.ShowcaseCameras[2].FocusStationsM[1] = 3740.0; // Pouhon double apex
        D.ShowcaseCameras[2].FocusStationsM[2] = 3880.0; // Pouhon exit
        D.ShowcaseCameras[2].FocusStationCount = 3;
        D.ShowcaseCameras[2].Caption = TEXT("TRACKSIDE SWEEP  /  POUHON DOUBLE APEX");
        D.ShowcaseCameras[2].CaptionZh = TEXT("Pouhon \u53CC\u5F2F\u5FC3");
        D.ShowcaseCameras[2].ShortDescription = TEXT("Trackside sweep over Pouhon double-apex left");

        D.CornerNames = {
            TEXT("La Source"), TEXT("Eau Rouge"), TEXT("Raidillon"), TEXT("Les Combes"),
            TEXT("Malmedy"), TEXT("Bruxelles"), TEXT("Speaker's Corner"), TEXT("Pouhon"),
            TEXT("Fagnes"), TEXT("Campus"), TEXT("Stavelot"), TEXT("Paul Frere"),
            TEXT("Blanchimont"), TEXT("Bus Stop")
        };
        D.BendLabels = {
            TEXT("La Source"), TEXT("Eau Rouge"), TEXT("Raidillon"), TEXT("Raidillon Exit"),
            TEXT("Les Combes"), TEXT("Les Combes"), TEXT("Malmedy"), TEXT("Bruxelles"),
            TEXT("Speaker's Corner"), TEXT("Pouhon"), TEXT("Pouhon"), TEXT("Fagnes"),
            TEXT("Fagnes"), TEXT("Campus"), TEXT("Stavelot"), TEXT("Blanchimont"),
            TEXT("Blanchimont"), TEXT("Bus Stop"), TEXT("Bus Stop")
        };
        D.Highlights = {
            {TEXT("T2\u2013T4"),   TEXT("Eau Rouge / Raidillon"), TEXT("245+ km/h compression into 16.8% blind climb"),
             TEXT("245+ km/h \u8C37\u5E95\u538B\u7F29\u63A5 16.8% \u76F2\u9876\u722C\u5761")},
            {TEXT("T4\u2013T5"),   TEXT("Kemmel Straight"),       TEXT("Full-throttle slipstream into heavy braking"),
             TEXT("\u5168\u6CB9\u95E8\u5C3E\u6D41\u5927\u76F4\u9053\uFF0C\u672B\u7AEF\u91CD\u5239\u8D85\u8F66\u70B9")},
            {TEXT("T5\u2013T7"),   TEXT("Les Combes"),            TEXT("102.2 m summit R\u2013L\u2013R chicane onto Malmedy"),
             TEXT("102.2 m \u6700\u9AD8\u70B9\u53F3\u5DE6\u53F3\u7EC4\u5408\u5F2F\u63A5 Malmedy")},
            {TEXT("T10\u2013T11"), TEXT("Pouhon"),                TEXT("Fast double-apex downhill left; commit early"),
             TEXT("\u9AD8\u901F\u4E0B\u5761\u53CC\u5F2F\u5FC3\u5DE6\u5F2F\uFF0C\u9700\u63D0\u524D\u5207\u5165")},
            {TEXT("T16\u2013T17"), TEXT("Blanchimont"),           TEXT("Flat-out left sweep; watch outer exit kerb"),
             TEXT("\u5168\u6CB9\u95E8\u9AD8\u901F\u5DE6\u5F2F\uFF0C\u7559\u610F\u51FA\u5F2F\u5916\u4FA7\u8DEF\u80A9")},
            {TEXT("T18\u2013T19"), TEXT("Bus Stop Chicane"),      TEXT("Heavy trail-brake final chicane onto S/F"),
             TEXT("\u91CD\u5239\u5FAA\u8FF9\u5165\u5F2F\uFF0C\u63A5\u8D77\u7EC8\u70B9\u5927\u76F4\u9053")},
        };
        D.DiagramLandmarks = {
            {TEXT("S/F"),         0.0,    FVector2D(-26.,  -2.), true},
            {TEXT("LA SOURCE"),   290.0,  FVector2D(-14., -14.), false},
            {TEXT("EAU ROUGE"),   840.0,  FVector2D( 22., -16.), false},
            {TEXT("LES COMBES"),  2250.0, FVector2D( 24., -14.), false},
            {TEXT("BRUXELLES"),   2880.0, FVector2D( 28.,  12.), false},
            {TEXT("POUHON"),      3740.0, FVector2D(  6., -15.), false},
            {TEXT("STAVELOT"),    4980.0, FVector2D(-38.,   6.), false},
            {TEXT("BLANCHIMONT"), 5980.0, FVector2D(-52.,   6.), false},
            {TEXT("BUS STOP"),    6690.0, FVector2D(-42.,  14.), false},
        };

        D.TelemetryZones[0] = {TEXT("LaSource"), 135.0, 265.0, 255.0, 335.0, 335.0, 415.0};
        D.TelemetryZones[1] = {TEXT("LesCombes"), 2010.0, 2200.0, 2190.0, 2345.0, 2345.0, 2430.0};
        D.TelemetryZones[2] = {TEXT("BusStop"), 6460.0, 6640.0, 6630.0, 6755.0, 6755.0, 6840.0};

        D.PhotoAuditViews = {
            {TEXT("00-grid-gantry-pits"), -42.0, -6.0,  7.0, 2400.0, 68.f, false},
            {TEXT("01-lasource"),     280.0,  -22.0, 17.0,   4200.0, 68.f, false},
            {TEXT("02-eaurouge"),     835.0,   -8.0, 13.0,   5200.0, 70.f, false},
            {TEXT("03-kemmel"),      1580.0,  -12.0, 14.0,   4800.0, 68.f, false},
            {TEXT("03b-speakers-entry"), 3142.0, -4.0,  7.5, 2600.0, 66.f, false},
            {TEXT("03c-speakers-exit"),  3268.0, -3.0,  7.5, 3000.0, 68.f, false},
            {TEXT("04-pouhon"),      3720.0,  -16.0, 20.0,   5800.0, 72.f, false},
            {TEXT("05-stavelot"),    4850.0,  -18.0, 18.0,   5000.0, 70.f, false},
            {TEXT("06-blanchimont"), 6020.0,  -12.0, 18.0,   5200.0, 72.f, false},
            {TEXT("07-busstop"),     6675.0,  -16.0, 18.0,   4600.0, 70.f, false},
            {TEXT("08-overview"),       0.0,    0.0, 74.0, 215000.0, 76.f, true},
        };

        D.BuildSurvey = []() { return TourCircuit::BuildSpaSurvey(); };
        D.BuildWorldTrack = [](ATourTrack& Track, const TourCircuit::FTourCircuitSurvey& Survey)
        {
            Track.BuildSpaWorld(Survey);
        };
        return D;
    }

    FTourTrackDescriptor MakeSuzukaDescriptor()
    {
        FTourTrackDescriptor D;
        D.CircuitId = ETourCircuitId::SuzukaGP;
        D.TrackId = FName(TEXT("suzuka-gp"));
        D.DisplayName = TEXT("Suzuka Circuit");
        D.DisplayNameZh = TEXT("\u94C3\u9E7F\u8D5B\u9053");
        D.ShortName = TEXT("Suzuka Circuit");
        D.ShortNameZh = TEXT("\u94C3\u9E7F\u8D5B\u9053");
        D.CountryTag = TEXT("JAPAN");
        D.CountryZh = TEXT("\u65E5\u672C");
        D.Region = TEXT("Suzuka, Mie Prefecture, Japan");
        D.LayoutId = TEXT("gp-figure8");
        D.LayoutName = TEXT("FIA International GP Figure-8");
        D.LayoutNameZh = TEXT("FIA \u56FD\u9645\u5927\u5956\u8D5B 8 \u5B57\u5F62\u5E03\u5C40");
        D.LayoutTag = TEXT("FIA GP FIGURE-8");
        D.LayoutTagZh = TEXT("FIA GP 8\u5B57\u5F62");
        D.LayoutDescription = TEXT("5.807 km FIA Grade 1 Figure-8 Grand Prix layout with 18 corners, 40.4 m vertical relief, and the 3D Crossover Bridge");
        D.Direction = TEXT("Figure-8");
        D.DirectionZh = TEXT("8\u5B57\u5F62");
        D.Description = TEXT("Iconic 5.807 km Japanese Grand Prix Figure-8 circuit featuring 40.4 m of elevation relief, 18 demanding corners including the S-Curves, Degner, Hairpin, Spoon, 130R, Casio Triangle, and the 60.07 deg 3D Crossover Bridge.");
        D.CharacterSummary = TEXT("Iconic Japanese Figure-8 \u00B7 rhythmic S-Curves \u00B7 130R & 3D Crossover");
        D.CharacterSummaryZh = TEXT("\u65E5\u672C\u7ECF\u5178 8 \u5B57\u5F62\u8D5B\u9053 \u00B7 \u8282\u594F S \u5F2F \u00B7 130R \u4E0E\u7ACB\u4EA4\u6865");
        D.LayoutSource = TEXT("Tools/Track/Suzuka/BuildSuzukaSurvey.py  /  Source/UnrealTour/Track/SuzukaSurvey.inl");
        D.Aliases = {
            TEXT("suzuka"), TEXT("suzuka-gp"), TEXT("suzuka-international"),
            TEXT("suzukacircuit"), TEXT("jp")
        };

        D.LengthM = 5807.0;
        D.ElevationGainM = 40.4;
        D.AltitudeM = 45.0;
        D.CornerCount = 18;
        D.SectorCount = 3;
        D.SectorFractions[0] = TourCircuit::SuzukaMeta::Sector1Fraction;
        D.SectorFractions[1] = TourCircuit::SuzukaMeta::Sector2Fraction;
        D.bExposedInMenu = true;
        D.bUseRealElevationInDiorama = true;

        D.ContentBinDir = TEXT("Suzuka");
        D.ContentTrackRoot = TEXT("/Game/Track/Suzuka");
        D.AsphaltMaterial = TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt");
        D.VergeMaterial = TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTerrain.M_SuzukaTerrain");
        D.WeatheringMaterial = TEXT("/Game/Track/Suzuka/Materials/M_SuzukaWeathering.M_SuzukaWeathering");
        D.PrewarmMaterials = {
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaKerb.M_SuzukaKerb"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaRunoff.M_SuzukaRunoff"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaGravel.M_SuzukaGravel"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTerrain.M_SuzukaTerrain"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaArmco.M_SuzukaArmco"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTyreWall.M_SuzukaTyreWall"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaStructure.M_SuzukaStructure"),
            TEXT("/Game/Track/Suzuka/Materials/M_SuzukaWeathering.M_SuzukaWeathering"),
            TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel.SM_SuzukaFerrisWheel"),
            TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaPitBuilding.SM_SuzukaPitBuilding"),
            TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaMainGrandstand.SM_SuzukaMainGrandstand"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageBark.M_HybridFoliageBark"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageCore.M_HybridFoliageCore"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageLeaf.M_HybridFoliageLeaf"),
        };
        D.NaniteManifestRelPath = TEXT("Suzuka/VenueNanite.manifest");
        D.NaniteAssetRoot = TEXT("/Game/Track/Suzuka/Nanite");
        D.GantryAnchorForwardOffsetCm = TourStartGantry::FConfig::SuzukaAnchorForwardOffsetCm;
        D.GantryAnchorHeightCm = TourStartGantry::FConfig::SuzukaAnchorHeightCm;
        D.MinimapAspectBias = 1.65;
        D.DefaultAeroTrim = ETourAeroTrimPackage::SuzukaHighDownforce;
        D.DefaultBrakeDuctOpening = 0.55;

        // Official Suzuka Crimson Red (#A80605) & Off-White (#D6D4CC) FIA Kerbs
        D.KerbStyle.WidthCm = 103.0;
        D.KerbStyle.PeakHeightCm = 4.95;
        D.KerbStyle.RibPitchCm = 66.7;
        D.KerbStyle.InnerLipCm = 14.0;
        D.KerbStyle.PrimaryColor = TourCircuit::TrackPalette::SuzukaKerbCrimson;
        D.KerbStyle.SecondaryColor = TourCircuit::TrackPalette::SuzukaKerbOffWhite;
        D.KerbStyle.AntiCutColor = TourCircuit::TrackPalette::SuzukaAstroturf;
        D.KerbStyle.bUseAntiCutAstro = true;

        // Crisp Japanese Autumn Afternoon atmosphere (-32 deg pitch, FogStart=260 m, StartDepth=140 m)
        D.Atmosphere.SunPitchDeg = -32.f;
        D.Atmosphere.SunYawDeg = -52.f;
        D.Atmosphere.SunIntensityLux = 11.4f;
        D.Atmosphere.SunTint = TourCircuit::TrackPalette::SuzukaSunTint;
        D.Atmosphere.FogDensity = 0.00175f; // Coastal Ise Bay humidity haze
        D.Atmosphere.FogHeightFalloff = 0.22f;
        D.Atmosphere.CloudCoverage = 0.35f;
        D.Atmosphere.SkyIntensity = 1.05f;
        D.Atmosphere.MorningSunPitchDeg = -18.0f;
        D.Atmosphere.MorningSunYawDeg = 58.0f;
        D.Atmosphere.MorningSunIntensityLux = 9.2f;
        D.Atmosphere.NoonSunPitchDeg = -54.0f;
        D.Atmosphere.NoonSunYawDeg = -52.0f;
        D.Atmosphere.NoonSunIntensityLux = 11.4f;
        D.Atmosphere.DuskSunPitchDeg = -10.5f;
        D.Atmosphere.DuskSunYawDeg = -130.0f;
        D.Atmosphere.DuskSunIntensityLux = 8.2f;
        D.Atmosphere.BaseFogStartDistanceCm = 24000.0f;
        D.Atmosphere.BaseFogMaxOpacity = 0.23f;
        D.Atmosphere.BaseAerialViewDistanceScale = 1.02f;
        D.Atmosphere.BaseAerialStartDepthKm = 0.14f;
        D.Atmosphere.BaseMieScatteringScale = 0.0019f;
        D.Atmosphere.BaseSkyLightIntensity = 1.52f;
        D.Atmosphere.DriveShadowDistanceCm = 24000.0f;
        D.Atmosphere.BaseSkyLuminance = TourCircuit::TrackPalette::SuzukaSkyLum;
        D.Atmosphere.bOverrideMorningTints = true;
        D.Atmosphere.MorningSunTint = FLinearColor(1.0f, 0.93f, 0.82f);
        D.Atmosphere.MorningSkyLuminance = FLinearColor(0.96f, 1.01f, 1.08f);
        D.Atmosphere.MorningHighlightTint = FLinearColor(1.022f, 0.996f, 0.962f, 1.0f);
        D.Atmosphere.bOverrideDuskTints = true;
        D.Atmosphere.DuskSunTint = FLinearColor(1.0f, 0.73f, 0.47f);
        D.Atmosphere.DuskSkyLuminance = FLinearColor(0.85f, 0.89f, 1.05f);
        D.Atmosphere.DuskHighlightTint = FLinearColor(1.032f, 0.985f, 0.938f, 1.0f);
        D.Atmosphere.PhysicalGroundAlbedo = FLinearColor(0.172f, 0.160f, 0.138f); // Mie autumn gravel + crisp tarmac
        D.Atmosphere.AtmosphericTurbidity = 0.222f; // Humid Pacific coastal Mie scattering
        D.Atmosphere.OnTrackAutoExposureSpeedUp = 1.7f;    // Suzuka Crossover underpass anti-flash speeds
        D.Atmosphere.OnTrackAutoExposureSpeedDown = 1.0f;
        D.Atmosphere.OnTrackAutoExposureMinBrightness = -0.68f;
        D.Atmosphere.OnTrackAutoExposureMaxBrightness = 0.55f;

        // [0] Orbit: Inward-looking Main Straight, FIA Pit Complex & Suzuka Ferris Wheel
        // (faces inward across autumn Suzuka hillsides so zero outer terrain edge is ever visible).
        D.ShowcaseCameras[0].TargetCm = FVector(76500.0, 10500.0, 1600.0);
        D.ShowcaseCameras[0].AzimuthBaseDeg = 15.0;
        D.ShowcaseCameras[0].AzimuthSwingDeg = 5.0;
        D.ShowcaseCameras[0].AzimuthFreqRadS = 0.16;
        D.ShowcaseCameras[0].DistanceCm = 46000.0;
        D.ShowcaseCameras[0].AltitudeCm = 20000.0;
        D.ShowcaseCameras[0].AltitudeSwingCm = 400.0;
        D.ShowcaseCameras[0].AltitudeFreqRadS = 0.20;
        D.ShowcaseCameras[0].RightFrameBiasCm = 3000.0;
        D.ShowcaseCameras[0].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[0].TargetZBiasCm = -1800.0;
        D.ShowcaseCameras[0].FovDeg = 54.f;
        D.ShowcaseCameras[0].FocusStationsM[0] = 0.0;   // Start/Finish
        D.ShowcaseCameras[0].FocusStationsM[1] = 140.0; // Pit Straight
        D.ShowcaseCameras[0].FocusStationsM[2] = 280.0; // T1 Approach
        D.ShowcaseCameras[0].FocusStationCount = 3;
        D.ShowcaseCameras[0].bHasFocusLandmark = true;
        D.ShowcaseCameras[0].FocusLandmarkCm = FVector(92500.0, 17500.0, 4500.0); // Suzuka Ferris Wheel hub
        D.ShowcaseCameras[0].Caption = TEXT("HERO AERIAL  /  MAIN STRAIGHT & FERRIS WHEEL");
        D.ShowcaseCameras[0].CaptionZh = TEXT("\u4E3B\u76F4\u9053 \u00B7 \u5927\u89C2\u89C8\u8F66");
        D.ShowcaseCameras[0].ShortDescription = TEXT("Open-corridor aerial over Main Straight, FIA Pits & iconic Suzuka Ferris Wheel");

        // [1] TopDown: Pillar 1 Auto-Framed 5.807 km Figure-8 overview aligned 1:1 with 2D diagram
        D.ShowcaseCameras[1].bAutoFrameOverview = true;
        D.ShowcaseCameras[1].OverviewElevationDeg = 60.0;
        D.ShowcaseCameras[1].OverviewLeftStationM = 3660.0; // Spoon (left on 2D diagram)
        D.ShowcaseCameras[1].OverviewRightStationM = 520.0; // T1/T2 (right on 2D diagram)
        D.ShowcaseCameras[1].TargetCm = FVector(3057.0, -9736.0, 2020.0);
        D.ShowcaseCameras[1].AzimuthBaseDeg = 110.3;
        D.ShowcaseCameras[1].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[1].AzimuthFreqRadS = 0.14;
        D.ShowcaseCameras[1].DistanceCm = 166500.0;
        D.ShowcaseCameras[1].AltitudeCm = 229200.0;
        D.ShowcaseCameras[1].AltitudeSwingCm = 0.0;
        D.ShowcaseCameras[1].AltitudeFreqRadS = 0.0;
        D.ShowcaseCameras[1].RightFrameBiasCm = -38848.0;
        D.ShowcaseCameras[1].TargetUpBiasCm = 4089.0;
        D.ShowcaseCameras[1].TargetZBiasCm = 0.0;
        D.ShowcaseCameras[1].FovDeg = 60.f;
        D.ShowcaseCameras[1].Caption = TEXT("HELICOPTER OVERVIEW  /  SUZUKA FIGURE-8");
        D.ShowcaseCameras[1].CaptionZh = TEXT("\u94C3\u9E7F 8 \u5B57\u5F62\u5168\u56FE");
        D.ShowcaseCameras[1].ShortDescription = TEXT("Auto-framed helicopter overview of the 5.807 km Suzuka Figure-8 loop");

        // [2] Cinematic: True 60.07 deg 3D Crossover Bridge & 130R (s = 4691 m / 2313 m)
        D.ShowcaseCameras[2].TargetCm = FVector(-18960.0, -3300.0, 2950.0);
        D.ShowcaseCameras[2].AzimuthBaseDeg = -52.0;
        D.ShowcaseCameras[2].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[2].AzimuthFreqRadS = 0.18;
        D.ShowcaseCameras[2].DistanceCm = 38000.0;
        D.ShowcaseCameras[2].AltitudeCm = 17500.0;
        D.ShowcaseCameras[2].AltitudeSwingCm = 400.0;
        D.ShowcaseCameras[2].AltitudeFreqRadS = 0.22;
        D.ShowcaseCameras[2].RightFrameBiasCm = -2400.0;
        D.ShowcaseCameras[2].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[2].TargetZBiasCm = -1600.0;
        D.ShowcaseCameras[2].FovDeg = 54.f;
        D.ShowcaseCameras[2].FocusStationsM[0] = 2220.0; // Degner 2 exit into Underpass
        D.ShowcaseCameras[2].FocusStationsM[1] = 2313.0; // Underpass
        D.ShowcaseCameras[2].FocusStationsM[2] = 4691.0; // Overpass Arch
        D.ShowcaseCameras[2].FocusStationsM[3] = 4780.0; // 130R approach
        D.ShowcaseCameras[2].FocusStationCount = 4;
        D.ShowcaseCameras[2].Caption = TEXT("TRACKSIDE SWEEP  /  3D CROSSOVER BRIDGE & 130R");
        D.ShowcaseCameras[2].CaptionZh = TEXT("\u7ACB\u4F53\u4EA4\u53C9\u6865 \u00B7 130R");
        D.ShowcaseCameras[2].ShortDescription = TEXT("Trackside sweep over the 60.07 deg 3D Crossover Bridge & 130R");

        D.CornerNames = {
            TEXT("First Curve"), TEXT("S-Curves"), TEXT("Dunlop Curve"), TEXT("Degner 1"),
            TEXT("Degner 2"), TEXT("Underpass"), TEXT("Hairpin"), TEXT("200R"),
            TEXT("Spoon Curve"), TEXT("Crossover Bridge"), TEXT("130R"), TEXT("Casio Triangle"),
            TEXT("Last Curve")
        };
        D.BendLabels = {
            TEXT("First Curve 1"), TEXT("First Curve 2"), TEXT("S-Curves 1"), TEXT("S-Curves 2"),
            TEXT("S-Curves 3"), TEXT("S-Curves 4"), TEXT("Dunlop"), TEXT("Degner 1"),
            TEXT("Degner 2"), TEXT("Underpass Kink"), TEXT("Hairpin"), TEXT("200R"),
            TEXT("Spoon 1"), TEXT("Spoon 2"), TEXT("130R"), TEXT("Casio 1"),
            TEXT("Casio 2"), TEXT("Last Curve")
        };
        D.Highlights = {
            {TEXT("T1\u2013T2"),   TEXT("First Curve"),          TEXT("Downhill high-speed double right; trail-brake into T2"),
             TEXT("\u4E0B\u5761\u9AD8\u901F\u53CC\u53F3\u5F2F\uFF0C\u5E26\u5239\u5207\u5165 2 \u53F7\u5F2F\u5F2F\u5FC3")},
            {TEXT("T3\u2013T7"),   TEXT("S-Curves & Dunlop"),    TEXT("Rhythmic uphill L\u2013R\u2013L\u2013R Esses climbing to Dunlop"),
             TEXT("\u4E0A\u5761\u8282\u594F\u5DE6\u53F3\u8FDE\u7EED S \u5F2F\uFF0C\u4E00\u6C14\u5475\u6210\u63A5\u9093\u7984\u666E\u5F2F")},
            {TEXT("T8\u2013T9"),   TEXT("Degner 1 & 2"),         TEXT("Fast blind right into tight second-gear right before underpass"),
             TEXT("\u9AD8\u901F\u76F2\u53F3\u5F2F\u63A5\u4E8C\u6321\u6025\u53F3\u5F2F\uFF0C\u7D27\u8854\u7ACB\u4EA4\u6865\u4E0B\u7A7F")},
            {TEXT("T11"),          TEXT("Hairpin"),              TEXT("Tight 180\u00B0 uphill left hairpin; prioritize traction onto 200R"),
             TEXT("\u4E0A\u5761 180\u00B0 \u5DE6\u53D1\u5361\u5F2F\uFF0C\u91CD\u5728\u51FA\u5F2F\u6293\u5730\u529B\u63A5 200R")},
            {TEXT("T13\u2013T14"), TEXT("Spoon Curve"),          TEXT("40.4 m summit double-apex left launching onto back straight"),
             TEXT("40.4 m \u6700\u9AD8\u70B9\u53CC\u5F2F\u5FC3\u5DE6\u5F2F\uFF0C\u51B3\u5B9A\u540E\u5927\u76F4\u9053\u5C3E\u901F")},
            {TEXT("T15\u2013T17"), TEXT("130R & Casio Triangle"),TEXT("Overpass bridge into flat-out 130R and heavy-braking final chicane"),
             TEXT("\u98DE\u8DC3\u7ACB\u4EA4\u6865\u5168\u6CB9 130R\uFF0C\u63A5\u5361\u897F\u6B27\u4E09\u89D2\u5F2F\u91CD\u5239\u51B2\u7EBF")},
        };
        D.DiagramLandmarks = {
            {TEXT("S/F"),      0.0,    FVector2D( 24., -14.), true},
            {TEXT("T1/T2"),    520.0,  FVector2D( 22.,  16.), false},
            {TEXT("S-CURVES"), 1100.0, FVector2D(-16.,  28.), false},
            {TEXT("DEGNER"),   2070.0, FVector2D( -4.,  24.), false},
            {TEXT("HAIRPIN"),  2688.0, FVector2D( 10., -20.), false},
            {TEXT("SPOON"),    3660.0, FVector2D(  2., -18.), false},
            {TEXT("130R"),     4780.0, FVector2D(-52.,   4.), false},
            {TEXT("CASIO"),    5188.0, FVector2D( 22., -20.), false},
        };

        D.TelemetryZones[0] = {TEXT("FirstCurve"), 260.0, 455.0, 445.0, 680.0, 680.0, 770.0};
        D.TelemetryZones[1] = {TEXT("Hairpin"),    2520.0, 2655.0, 2645.0, 2745.0, 2745.0, 2835.0};
        D.TelemetryZones[2] = {TEXT("Casio"),      4940.0, 5140.0, 5130.0, 5250.0, 5250.0, 5340.0};

        D.PhotoAuditViews = {
            {TEXT("01-grid-pit-ferris-wheel"), -38.0,  -8.0,  6.5,  2500.0, 68.f, false},
            {TEXT("02-esses-hills"),          1120.0, -14.0, 20.0,  5200.0, 70.f, false},
            {TEXT("03-crossover-overpass"),   4660.0,  -6.0, 13.0,  3200.0, 68.f, false},
            {TEXT("04-crossover-underpass"),  2278.0,   2.0,  5.5,  2200.0, 70.f, false},
            {TEXT("05-hairpin-gravel"),       2688.0, -18.0, 20.0,  4600.0, 70.f, false},
            {TEXT("06-spoon-130r"),           3680.0, -14.0, 19.0,  5000.0, 70.f, false},
            {TEXT("07-casio-ferris-wheel"),   5165.0,  20.0, 10.0,  3800.0, 68.f, false},
            {TEXT("08-pit-rear-paddock"),     5690.0, -62.0, 18.0,  9600.0, 68.f, false},
            {TEXT("09-overview"),                0.0,   0.0, 74.0, 185000.0, 76.f, true},
            {TEXT("10-back-straight-1m45"),   4160.0,  -4.0,  6.0,  1100.0, 66.f, false},
            {TEXT("11-back-straight-1m47"),   4265.0,  -5.0,  6.5,  1100.0, 66.f, false},
            {TEXT("12-200r-embankment"),      3180.0, -16.0, 15.0,  3200.0, 68.f, false},
            {TEXT("13-130r-dunlop-bank"),     4935.0,  14.0, 16.0,  3600.0, 68.f, false},
            {TEXT("14-dunlop-tyrewall"),      1890.0,  16.0, 14.0,  3200.0, 68.f, false},
            {TEXT("15-casio-exit-bank"),      5212.0,  12.0, 14.0,  3000.0, 68.f, false},
        };

        D.BuildSurvey = []() { return TourCircuit::BuildSuzukaSurvey(); };
        D.BuildWorldTrack = [](ATourTrack& Track, const TourCircuit::FTourCircuitSurvey& Survey)
        {
            Track.BuildSuzukaWorld(Survey);
        };
        return D;
    }

    FTourTrackDescriptor MakeMonzaDescriptor()
    {
        FTourTrackDescriptor D;
        D.CircuitId = ETourCircuitId::MonzaGP;
        D.TrackId = FName(TEXT("monza-gp"));
        D.DisplayName = TEXT("Autodromo Nazionale Monza");
        D.DisplayNameZh = TEXT("\u8499\u624E\u56FD\u5BB6\u8D5B\u8F66\u573A");
        D.ShortName = TEXT("Monza GP");
        D.ShortNameZh = TEXT("\u8499\u624E\u8D5B\u9053");
        D.CountryTag = TEXT("ITALY");
        D.CountryZh = TEXT("\u610F\u5927\u5229");
        D.Region = TEXT("Monza, Lombardy, Italy");
        D.LayoutId = TEXT("gp-fia");
        D.LayoutName = TEXT("FIA Grand Prix Circuit");
        D.LayoutNameZh = TEXT("FIA \u5927\u5956\u8D5B\u5E03\u5C40");
        D.LayoutTag = TEXT("FIA GP");
        D.LayoutTagZh = TEXT("FIA GP");
        D.LayoutDescription = TEXT("5.793 km FIA Grade 1 Temple of Speed layout with 11 corners, 12.8 m elevation relief, and Parco di Monza parkland");
        D.Direction = TEXT("Clockwise");
        D.DirectionZh = TEXT("\u987A\u65F6\u9488");
        D.Description = TEXT("Iconic 5.793 km Italian Grand Prix circuit through the royal Parco di Monza featuring 340+ km/h slipstream straights, Rettifilo & Roggia chicanes, Curva Grande, Lesmo 1 & 2, the historic Sopraelevata viaduct, Variante Ascari, and Curva Alboreto (Parabolica).");
        D.CharacterSummary = TEXT("Italian Temple of Speed \u00B7 340+ km/h straights \u00B7 royal parkland & chicanes");
        D.CharacterSummaryZh = TEXT("\u610F\u5927\u5229\u901F\u5EA6\u6BBF\u5802 \u00B7 340+ km/h \u957F\u76F4\u9053 \u00B7 \u7687\u5BB6\u516C\u56ED\u4E0E\u51CF\u901F\u5F2F");
        D.LayoutSource = TEXT("Tools/Track/Monza/BuildMonzaSurvey.py  /  Source/UnrealTour/Track/MonzaSurvey.inl");
        D.Aliases = {
            TEXT("monza"), TEXT("monza-gp"), TEXT("monzagp"),
            TEXT("autodromo-nazionale-monza"), TEXT("it"), TEXT("italy")
        };

        D.LengthM = 5793.0;
        D.ElevationGainM = 12.8;
        D.AltitudeM = 180.0;
        D.CornerCount = 11;
        D.SectorCount = 3;
        D.SectorFractions[0] = TourCircuit::MonzaMeta::Sector1Fraction;
        D.SectorFractions[1] = TourCircuit::MonzaMeta::Sector2Fraction;
        D.bExposedInMenu = true;
        D.bUseRealElevationInDiorama = true;

        D.ContentBinDir = TEXT("Monza");
        D.ContentTrackRoot = TEXT("/Game/Track/Monza");
        D.AsphaltMaterial = TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt");
        D.VergeMaterial = TEXT("/Game/Track/Monza/Materials/M_MonzaTerrain.M_MonzaTerrain");
        D.WeatheringMaterial = TEXT("/Game/Track/Monza/Materials/M_MonzaWeathering.M_MonzaWeathering");
        D.PrewarmMaterials = {
            TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaKerb.M_MonzaKerb"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaRunoff.M_MonzaRunoff"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaGravel.M_MonzaGravel"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaTerrain.M_MonzaTerrain"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaArmco.M_MonzaArmco"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaTyreWall.M_MonzaTyreWall"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaStructure.M_MonzaStructure"),
            TEXT("/Game/Track/Monza/Materials/M_MonzaWeathering.M_MonzaWeathering"),
            TEXT("/Game/Track/Monza/Landmarks/SM_MonzaOvalBridge.SM_MonzaOvalBridge"),
            TEXT("/Game/Track/Monza/Landmarks/SM_MonzaPitBuilding.SM_MonzaPitBuilding"),
            TEXT("/Game/Track/Monza/Landmarks/SM_MonzaMainGrandstand.SM_MonzaMainGrandstand"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageBark.M_HybridFoliageBark"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageCore.M_HybridFoliageCore"),
            TEXT("/Game/Track/HybridFoliage/Materials/M_HybridFoliageLeaf.M_HybridFoliageLeaf"),
        };
        D.NaniteManifestRelPath = TEXT("Monza/VenueNanite.manifest");
        D.NaniteAssetRoot = TEXT("/Game/Track/Monza/Nanite");
        D.GantryAnchorForwardOffsetCm = TourStartGantry::FConfig::MonzaAnchorForwardOffsetCm;
        D.GantryAnchorHeightCm = TourStartGantry::FConfig::MonzaAnchorHeightCm;
        D.MinimapAspectBias = 1.72;
        D.DiagramRotationDeg = -90.0;
        D.DefaultAeroTrim = ETourAeroTrimPackage::MonzaLowDrag;
        D.DefaultBrakeDuctOpening = 1.00;

        // Official Italian Tricolore FIA Kerbs (Verde / Bianco / Rosso)
        D.KerbStyle.WidthCm = 103.0;
        D.KerbStyle.PeakHeightCm = 4.95;
        D.KerbStyle.RibPitchCm = 66.7;
        D.KerbStyle.InnerLipCm = 14.0;
        D.KerbStyle.StripeColorCount = 3;
        D.KerbStyle.PrimaryColor   = TourCircuit::TrackPalette::MonzaKerbVerde;
        D.KerbStyle.SecondaryColor = TourCircuit::TrackPalette::MonzaKerbBianco;
        D.KerbStyle.TertiaryColor  = TourCircuit::TrackPalette::MonzaKerbRosso;
        D.KerbStyle.AntiCutColor   = TourCircuit::TrackPalette::MonzaAstroturf;
        D.KerbStyle.bUseAntiCutAstro = true;

        // 45.6 deg N Lombardy Late-Summer Atmosphere (frozen Rettifilo theta0 + {+68, -54, -118} deg sun yaw)
        D.Atmosphere.SunPitchDeg = -33.f;
        D.Atmosphere.SunYawDeg = TourCircuit::MonzaMeta::NoonSunYawDeg;
        D.Atmosphere.SunIntensityLux = 11.6f;
        D.Atmosphere.SunTint = TourCircuit::TrackPalette::MonzaSunTint;
        D.Atmosphere.FogDensity = 0.0014f;
        D.Atmosphere.FogHeightFalloff = 0.24f;
        D.Atmosphere.CloudCoverage = 0.32f;
        D.Atmosphere.SkyIntensity = 1.05f;
        D.Atmosphere.MorningSunPitchDeg = -16.5f;
        D.Atmosphere.MorningSunYawDeg = TourCircuit::MonzaMeta::MorningSunYawDeg;
        D.Atmosphere.MorningSunIntensityLux = 9.4f;
        D.Atmosphere.NoonSunPitchDeg = -50.5f;
        D.Atmosphere.NoonSunYawDeg = TourCircuit::MonzaMeta::NoonSunYawDeg;
        D.Atmosphere.NoonSunIntensityLux = 11.6f;
        D.Atmosphere.DuskSunPitchDeg = -9.5f;
        D.Atmosphere.DuskSunYawDeg = TourCircuit::MonzaMeta::DuskSunYawDeg;
        D.Atmosphere.DuskSunIntensityLux = 8.4f;
        D.Atmosphere.BaseFogStartDistanceCm = 28000.0f;
        D.Atmosphere.BaseFogMaxOpacity = 0.18f;
        D.Atmosphere.BaseAerialViewDistanceScale = 0.88f;
        D.Atmosphere.BaseAerialStartDepthKm = 0.15f;
        D.Atmosphere.BaseMieScatteringScale = 0.0014f;
        D.Atmosphere.BaseSkyLightIntensity = 1.56f;
        D.Atmosphere.DriveShadowDistanceCm = 27000.0f;
        D.Atmosphere.BaseSkyLuminance = TourCircuit::TrackPalette::MonzaSkyLum;
        D.Atmosphere.bOverrideNoonTints = true;
        D.Atmosphere.NoonSunTint = TourCircuit::TrackPalette::MonzaNoonSunTint;
        D.Atmosphere.NoonSkyLightTint = TourCircuit::TrackPalette::MonzaNoonSkyTint;
        D.Atmosphere.bOverrideMorningTints = true;
        D.Atmosphere.MorningSunTint = FLinearColor(1.0f, 0.905f, 0.775f);         // Warm Lombardy late-summer sunrise
        D.Atmosphere.MorningSkyLuminance = FLinearColor(0.98f, 1.00f, 1.04f);
        D.Atmosphere.MorningHighlightTint = FLinearColor(1.032f, 0.996f, 0.942f, 1.0f);
        D.Atmosphere.bOverrideDuskTints = true;
        D.Atmosphere.DuskSunTint = FLinearColor(1.0f, 0.715f, 0.435f);            // Warm Lombardy golden-hour sunset
        D.Atmosphere.DuskSkyLuminance = FLinearColor(0.89f, 0.87f, 0.99f);
        D.Atmosphere.DuskHighlightTint = FLinearColor(1.048f, 0.985f, 0.915f, 1.0f);
        D.Atmosphere.DuskExposureBiasAdjust = 0.04f;                              // Gentle Parco di Monza canopy lift (<= 0.24 ceiling)
        D.Atmosphere.bOverrideLowerHemisphereTint = true;
        D.Atmosphere.LowerHemisphereTint = TourCircuit::TrackPalette::MonzaLowerHemiTint;
        D.Atmosphere.PhysicalGroundAlbedo = TourCircuit::TrackPalette::MonzaLowerHemiTint; // Parco di Monza woodland bounce
        D.Atmosphere.AtmosphericTurbidity = 0.200f;
        D.Atmosphere.OnTrackExposureBiasOffset = 0.0f;
        D.Atmosphere.OnTrackAutoExposureSpeedUp = 1.8f;
        D.Atmosphere.OnTrackAutoExposureSpeedDown = 1.1f;
        D.Atmosphere.OnTrackAutoExposureMinBrightness = -0.62f;
        D.Atmosphere.OnTrackAutoExposureMaxBrightness = 0.55f;

        // [0] Orbit: Hero Aerial over Rettifilo Main Straight, Tribuna Centrale & Variante del Rettifilo
        D.ShowcaseCameras[0].TargetCm = FVector(-56500.0, 2000.0, 450.0);
        D.ShowcaseCameras[0].AzimuthBaseDeg = 22.0;
        D.ShowcaseCameras[0].AzimuthSwingDeg = 5.0;
        D.ShowcaseCameras[0].AzimuthFreqRadS = 0.16;
        D.ShowcaseCameras[0].DistanceCm = 70000.0;
        D.ShowcaseCameras[0].AltitudeCm = 30000.0;
        D.ShowcaseCameras[0].AltitudeSwingCm = 400.0;
        D.ShowcaseCameras[0].AltitudeFreqRadS = 0.20;
        D.ShowcaseCameras[0].RightFrameBiasCm = -3000.0;
        D.ShowcaseCameras[0].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[0].TargetZBiasCm = 0.0;
        D.ShowcaseCameras[0].FovDeg = 54.f;
        D.ShowcaseCameras[0].FocusStationsM[0] = 0.0;   // Start/Finish
        D.ShowcaseCameras[0].FocusStationsM[1] = 240.0; // Rettifilo straight
        D.ShowcaseCameras[0].FocusStationsM[2] = 508.0; // Variante del Rettifilo
        D.ShowcaseCameras[0].FocusStationCount = 3;
        D.ShowcaseCameras[0].Caption = TEXT("HERO AERIAL  /  RETTIFILO STRAIGHT & PIT COMPLEX");
        D.ShowcaseCameras[0].CaptionZh = TEXT("\u4E3B\u76F4\u9053 \u00B7 \u7EF4\u4FEE\u533A\u7EFC\u5408\u697C");
        D.ShowcaseCameras[0].ShortDescription = TEXT("Aerial sweep over Monza's 1.12 km main straight & FIA pit complex");

        // [1] TopDown: Auto-Framed Full-Circuit Helicopter Overview (Parabolica left, Lesmo 2 right)
        D.ShowcaseCameras[1].bAutoFrameOverview = true;
        D.ShowcaseCameras[1].OverviewElevationDeg = 60.0;
        D.ShowcaseCameras[1].OverviewLeftStationM = 4860.0;  // Parabolica (left on -90 deg 2D diagram)
        D.ShowcaseCameras[1].OverviewRightStationM = 2456.0; // Lesmo 2 (right on -90 deg 2D diagram)
        D.ShowcaseCameras[1].TargetCm = FVector(0.0, 0.0, 640.0);
        D.ShowcaseCameras[1].AzimuthBaseDeg = 0.0;
        D.ShowcaseCameras[1].AzimuthSwingDeg = 5.0;
        D.ShowcaseCameras[1].AzimuthFreqRadS = 0.14;
        D.ShowcaseCameras[1].DistanceCm = 178000.0;
        D.ShowcaseCameras[1].AltitudeCm = 245000.0;
        D.ShowcaseCameras[1].AltitudeSwingCm = 0.0;
        D.ShowcaseCameras[1].AltitudeFreqRadS = 0.0;
        D.ShowcaseCameras[1].RightFrameBiasCm = -32000.0;
        D.ShowcaseCameras[1].TargetUpBiasCm = 4000.0;
        D.ShowcaseCameras[1].TargetZBiasCm = 0.0;
        D.ShowcaseCameras[1].FovDeg = 60.f;
        D.ShowcaseCameras[1].Caption = TEXT("HELICOPTER OVERVIEW  /  PARCO DI MONZA");
        D.ShowcaseCameras[1].CaptionZh = TEXT("\u8499\u624E\u7687\u5BB6\u516C\u56ED\u5168\u56FE");
        D.ShowcaseCameras[1].ShortDescription = TEXT("Auto-framed helicopter overview of the 5.793 km Monza GP circuit");

        // [2] Cinematic: Trackside Sweep over Historic Sopraelevata Viaduct & Variante Ascari
        D.ShowcaseCameras[2].TargetCm = FVector(
            TourCircuit::MonzaMeta::SopraelevataXCm,
            TourCircuit::MonzaMeta::SopraelevataYCm,
            TourCircuit::MonzaMeta::SopraelevataRoadZCm + 500.0);
        D.ShowcaseCameras[2].AzimuthBaseDeg = -42.0;
        D.ShowcaseCameras[2].AzimuthSwingDeg = 6.0;
        D.ShowcaseCameras[2].AzimuthFreqRadS = 0.18;
        D.ShowcaseCameras[2].DistanceCm = 38000.0;
        D.ShowcaseCameras[2].AltitudeCm = 17500.0;
        D.ShowcaseCameras[2].AltitudeSwingCm = 400.0;
        D.ShowcaseCameras[2].AltitudeFreqRadS = 0.22;
        D.ShowcaseCameras[2].RightFrameBiasCm = -2400.0;
        D.ShowcaseCameras[2].TargetUpBiasCm = 0.0;
        D.ShowcaseCameras[2].TargetZBiasCm = -1400.0;
        D.ShowcaseCameras[2].FovDeg = 54.f;
        D.ShowcaseCameras[2].FocusStationsM[0] = 3260.0; // Serraglio approach
        D.ShowcaseCameras[2].FocusStationsM[1] = 3310.0; // Sopraelevata viaduct
        D.ShowcaseCameras[2].FocusStationsM[2] = 3510.0; // Ascari entry
        D.ShowcaseCameras[2].FocusStationCount = 3;
        D.ShowcaseCameras[2].Caption = TEXT("TRACKSIDE SWEEP  /  SOPRAELEVATA & ASCARI");
        D.ShowcaseCameras[2].CaptionZh = TEXT("\u5386\u53F2\u9AD8\u503E\u89D2\u6865 \u00B7 \u963F\u65AF\u5361\u91CC\u5F2F");
        D.ShowcaseCameras[2].ShortDescription = TEXT("Trackside sweep over the historic Sopraelevata bridge & Variante Ascari");

        D.CornerNames = {
            TEXT("Variante del Rettifilo"), TEXT("Curva Grande"), TEXT("Variante della Roggia"),
            TEXT("Lesmo 1"), TEXT("Lesmo 2"), TEXT("Curva del Serraglio"),
            TEXT("Variante Ascari"), TEXT("Curva Alboreto (Parabolica)")
        };
        D.BendLabels = {
            TEXT("Rettifilo 1"), TEXT("Rettifilo 2"), TEXT("Curva Grande"),
            TEXT("Roggia 1"), TEXT("Roggia 2"), TEXT("Lesmo 1"), TEXT("Lesmo 2"),
            TEXT("Ascari 1"), TEXT("Ascari 2"), TEXT("Ascari 3"), TEXT("Parabolica")
        };
        // Exactly 6 Highlights (EN <= 90 chars, ZH <= 44 chars)
        D.Highlights = {
            {TEXT("T1\u2013T2"),  TEXT("Variante del Rettifilo"), TEXT("340+ km/h braking to 1st-gear R\u2013L chicane; ride Tricolore kerbs"),
             TEXT("340+ km/h \u6781\u901F\u91CD\u5239\u5165\u4E00\u6321\u53F3\u5DE6\u51CF\u901F\u5F2F\uFF0C\u6CE8\u610F\u4E09\u8272\u8DEF\u80A9")},
            {TEXT("T3"),          TEXT("Curva Grande"),           TEXT("Flat-out right-hand parkland sweep carrying speed toward Roggia"),
             TEXT("\u5168\u6CB9\u95E8\u9AD8\u901F\u53F3\u5F2F\u7A7F\u8FC7\u7687\u5BB6\u516C\u56ED\u6797\u5E26\uFF0C\u76F4\u5954\u7F57\u8D3E\u5F2F")},
            {TEXT("T4\u2013T5"),  TEXT("Variante della Roggia"),  TEXT("Heavy downhill-entry L\u2013R chicane; smooth traction onto Lesmos"),
             TEXT("\u91CD\u5239\u5DE6\u53F3\u51CF\u901F\u5F2F\uFF0C\u5E73\u987A\u51FA\u5F2F\u51B3\u5B9A\u83B1\u65AF\u83AB\u52A0\u901F")},
            {TEXT("T6\u2013T7"),  TEXT("Lesmo 1 & 2"),            TEXT("Twin medium-speed wooded right-handers; nail Lesmo 2 exit speed"),
             TEXT("\u6797\u95F4\u8FDE\u7EED\u4E2D\u901F\u53CC\u53F3\u5F2F\uFF0C\u83B1\u65AF\u83AB 2 \u51FA\u5F2F\u81F3\u5173\u91CD\u8981")},
            {TEXT("T8\u2013T10"), TEXT("Variante Ascari"),        TEXT("Fast L\u2013R\u2013L chicane after Sopraelevata bridge; commit flat through T10"),
             TEXT("\u4E0B\u7A7F\u5386\u53F2\u9AD8\u503E\u89D2\u6865\u540E\u9AD8\u901F\u5DE6\u53F3\u5DE6\u7EC4\u5408\u5F2F\uFF0C\u5168\u6CB9\u51FA\u5F2F")},
            {TEXT("T11"),         TEXT("Curva Alboreto"),         TEXT("Long opening Parabolica right launching onto 1.12 km main straight"),
             TEXT("\u5E15\u62C9\u535A\u5229\u5361\u957F\u5F27\u53F3\u5F2F\uFF0C\u51B3\u5B9A 1.12 km \u4E3B\u76F4\u9053\u5C3E\u901F")},
        };
        D.DiagramLandmarks = {
            {TEXT("S/F"),          0.0,    FVector2D(  0.,  16.), true},
            {TEXT("RETTIFILO"),    508.0,  FVector2D(-26.,  16.), false},
            {TEXT("CURVA GRANDE"), 992.0,  FVector2D(-18., -18.), false},
            {TEXT("ROGGIA"),      1745.0,  FVector2D( 12., -18.), false},
            {TEXT("LESMO 1"),     2182.0,  FVector2D( 26., -12.), false},
            {TEXT("LESMO 2"),     2456.0,  FVector2D( 26.,  14.), false},
            {TEXT("ASCARI"),      3620.0,  FVector2D( -6., -16.), false},
            {TEXT("PARABOLICA"),  4860.0,  FVector2D(-42.,   0.), false},
        };

        // TelemetryZones[3]: Rettifilo / Roggia / Ascari
        D.TelemetryZones[0] = {TEXT("Rettifilo"), 280.0, 482.0, 482.0, 584.0, 584.0, 680.0};
        D.TelemetryZones[1] = {TEXT("Roggia"),   1520.0, 1700.0, 1700.0, 1790.0, 1790.0, 1890.0};
        D.TelemetryZones[2] = {TEXT("Ascari"),   3340.0, 3492.0, 3492.0, 3766.0, 3766.0, 3880.0};

        D.PhotoAuditViews = {
            {TEXT("01_monza_rettifilo_tricolore_kerbs"),    450.0,  -4.0, 12.0, 4800.0, 70.f, false},
            {TEXT("02_monza_lesmo_parkland_corridor"),     2160.0, -14.0, 14.0, 4200.0, 70.f, false},
            {TEXT("03_monza_serraglio_sopraelevata_bridge"),3245.0,  -4.0,  7.0, 3800.0, 70.f, false},
            {TEXT("04_monza_parabolica_main_straight"),    5520.0,   4.0, 10.0, 5600.0, 68.f, false},
        };

        D.BuildSurvey = []() { return TourCircuit::BuildMonzaSurvey(); };
        D.BuildWorldTrack = [](ATourTrack& Track, const TourCircuit::FTourCircuitSurvey& Survey)
        {
            Track.BuildMonzaWorld(Survey);
        };
        return D;
    }

    const TArray<FTourTrackDescriptor>& BuildRegistry()
    {
        static const TArray<FTourTrackDescriptor> Entries = {
            MakeSilverstoneDescriptor(),
            MakeSpaDescriptor(),
            MakeSuzukaDescriptor(),
            MakeMonzaDescriptor(),
        };
        return Entries;
    }
}

FString FTourTrackRegistry::NormalizeId(const FString& Raw)
{
    FString Out;
    Out.Reserve(Raw.Len());
    for (TCHAR C : Raw)
    {
        if (FChar::IsAlnum(C))
            Out.AppendChar(FChar::ToLower(C));
    }
    return Out;
}

const TArray<FTourTrackDescriptor>& FTourTrackRegistry::All()
{
    return BuildRegistry();
}

TArray<const FTourTrackDescriptor*> FTourTrackRegistry::MenuTracks()
{
    TArray<const FTourTrackDescriptor*> Out;
    for (const FTourTrackDescriptor& Entry : All())
    {
        if (Entry.bExposedInMenu) Out.Add(&Entry);
    }
    return Out;
}

const FTourTrackDescriptor* FTourTrackRegistry::Find(const FString& IdOrAlias)
{
    const FString Key = NormalizeId(IdOrAlias);
    if (Key.IsEmpty()) return nullptr;
    for (const FTourTrackDescriptor& Entry : All())
    {
        if (NormalizeId(Entry.TrackId.ToString()) == Key ||
            NormalizeId(Entry.ShortName) == Key ||
            NormalizeId(Entry.DisplayName) == Key)
        {
            return &Entry;
        }
        for (const FString& Alias : Entry.Aliases)
        {
            if (NormalizeId(Alias) == Key) return &Entry;
        }
    }
    return nullptr;
}

const FTourTrackDescriptor* FTourTrackRegistry::FindById(ETourCircuitId Id)
{
    for (const FTourTrackDescriptor& Entry : All())
    {
        if (Entry.CircuitId == Id) return &Entry;
    }
    return nullptr;
}

const FTourTrackDescriptor& FTourTrackRegistry::ById(ETourCircuitId Id)
{
    if (const FTourTrackDescriptor* Found = FindById(Id)) return *Found;
    return All()[0];
}

const FTourTrackDescriptor& FTourTrackRegistry::SelectedFromCommandLine()
{
    FString Requested;
    const TCHAR* Cmd = FCommandLine::Get();
    if (!FParse::Value(Cmd, TEXT("TourTrack="), Requested) || Requested.IsEmpty())
        FParse::Value(Cmd, TEXT("Track="), Requested);
    if (!Requested.IsEmpty())
    {
        if (const FTourTrackDescriptor* Found = Find(Requested))
            return *Found;
        UE_LOG(LogTemp, Warning, TEXT("TOUR track '%s' not registered yet; falling back to %s"),
            *Requested, *All()[0].TrackId.ToString());
    }
    return All()[0];
}

TSharedRef<const TourCircuit::FTourCircuitSurvey> FTourTrackRegistry::GetSurvey(ETourCircuitId Id)
{
    static TMap<ETourCircuitId, TSharedRef<const TourCircuit::FTourCircuitSurvey>> Cache;
    static FCriticalSection CacheMutex;
    FScopeLock Lock(&CacheMutex);
    if (const auto* Cached = Cache.Find(Id))
        return *Cached;
    const FTourTrackDescriptor& Desc = ById(Id);
    check(Desc.BuildSurvey);
    TSharedRef<const TourCircuit::FTourCircuitSurvey> Built = Desc.BuildSurvey();
    Cache.Add(Desc.CircuitId, Built);
    return Built;
}

FBox2D FTourTrackRegistry::GetRenderedTerrainBoundsCm(ETourCircuitId Id)
{
    if (Id == ETourCircuitId::SilverstoneGP)
    {
        return FBox2D(
            FVector2D(TourCircuit::SilverstoneTerrainCenterXCm - TourCircuit::SilverstoneTerrainOuterHalfXCm,
                      TourCircuit::SilverstoneTerrainCenterYCm - TourCircuit::SilverstoneTerrainOuterHalfYCm),
            FVector2D(TourCircuit::SilverstoneTerrainCenterXCm + TourCircuit::SilverstoneTerrainOuterHalfXCm,
                      TourCircuit::SilverstoneTerrainCenterYCm + TourCircuit::SilverstoneTerrainOuterHalfYCm));
    }

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = GetSurvey(Id);
    if (Survey->ElevationFallback.IsValid() && Survey->ElevationFallback.BoundsCm.bIsValid)
    {
        return Survey->ElevationFallback.BoundsCm;
    }
    return Survey->GroundFallbackBoundsCm;
}

const TArray<FTourTrackDescriptor>& All() { return FTourTrackRegistry::All(); }
TArray<const FTourTrackDescriptor*> MenuTracks() { return FTourTrackRegistry::MenuTracks(); }
FString NormalizeId(const FString& Raw) { return FTourTrackRegistry::NormalizeId(Raw); }
const FTourTrackDescriptor* Find(const FString& IdOrAlias) { return FTourTrackRegistry::Find(IdOrAlias); }
const FTourTrackDescriptor* FindById(ETourCircuitId Id) { return FTourTrackRegistry::FindById(Id); }
const FTourTrackDescriptor& ById(ETourCircuitId Id) { return FTourTrackRegistry::ById(Id); }
const FTourTrackDescriptor& SelectedFromCommandLine() { return FTourTrackRegistry::SelectedFromCommandLine(); }
TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey(ETourCircuitId Id) { return FTourTrackRegistry::GetSurvey(Id); }
FBox2D GetRenderedTerrainBoundsCm(ETourCircuitId Id) { return FTourTrackRegistry::GetRenderedTerrainBoundsCm(Id); }
}
