#include "TourTrackRegistry.h"
#include "TourTrack.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourCircuit
{
    TSharedRef<const FTourCircuitSurvey> BuildSilverstoneSurvey();
    TSharedRef<const FTourCircuitSurvey> BuildSpaSurvey();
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
        D.ShortName = TEXT("Silverstone GP");
        D.CountryTag = TEXT("UK");
        D.Region = TEXT("Northamptonshire, United Kingdom");
        D.LayoutId = TEXT("gp-2024");
        D.LayoutName = TEXT("2024 Grand Prix");
        D.LayoutTag = TEXT("GRAND PRIX");
        D.LayoutDescription = TEXT("Surveyed GP loop through the short-course junctions (current game layout)");
        D.Direction = TEXT("Clockwise");
        D.Description = TEXT("Surveyed 2024 Grand Prix loop. Clockwise, 11.1 m FIA elevation relief, 18 numbered bends from Abbey to Club with variable 12.4-17.2 m road width and kerbed corner complexes.");
        D.LayoutSource = TEXT("Tools/Track/BuildSilverstone.py  /  Source/UnrealTour/Track/Silverstone.inl");
        D.Aliases = {
            TEXT("silverstone"), TEXT("silverstone-gp"), TEXT("silverstone-2024-gp"),
            TEXT("silverstone2024"), TEXT("ss"), TEXT("gb")
        };

        D.LengthM = 5891.0;
        D.ElevationGainM = 11.1;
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
        D.MinimapAspectBias = 1.32;

        // [0] Orbit: Hero Wing, Hamilton Straight & Abbey showcase (clear of foreground roofs)
        D.ShowcaseCameras[0].TargetCm = FVector(12000.0, -7500.0, 400.0);
        D.ShowcaseCameras[0].AzimuthBaseDeg = -124.0;
        D.ShowcaseCameras[0].AzimuthSwingDeg = 18.0;
        D.ShowcaseCameras[0].AzimuthFreqRadS = 0.16;
        D.ShowcaseCameras[0].DistanceCm = 23500.0;
        D.ShowcaseCameras[0].AltitudeCm = 10200.0;
        D.ShowcaseCameras[0].AltitudeSwingCm = 600.0;
        D.ShowcaseCameras[0].AltitudeFreqRadS = 0.22;
        D.ShowcaseCameras[0].RightFrameBiasCm = 3500.0;
        D.ShowcaseCameras[0].TargetZBiasCm = 200.0;
        D.ShowcaseCameras[0].FovDeg = 45.f;
        D.ShowcaseCameras[0].Caption = TEXT("HERO AERIAL  /  HAMILTON STRAIGHT & THE WING");
        D.ShowcaseCameras[0].ShortDescription = TEXT("Aerial hero sweep over The Wing & Abbey");

        // [1] TopDown: Focused helicopter overview within trackside prop/shadow range
        D.ShowcaseCameras[1].TargetCm = FVector(31000.0, 8500.0, 0.0);
        D.ShowcaseCameras[1].AzimuthBaseDeg = -126.0;
        D.ShowcaseCameras[1].AzimuthSwingDeg = 12.0;
        D.ShowcaseCameras[1].AzimuthFreqRadS = 0.14;
        D.ShowcaseCameras[1].DistanceCm = 70000.0;
        D.ShowcaseCameras[1].AltitudeCm = 50000.0;
        D.ShowcaseCameras[1].AltitudeSwingCm = 0.0;
        D.ShowcaseCameras[1].AltitudeFreqRadS = 0.0;
        D.ShowcaseCameras[1].RightFrameBiasCm = 7500.0;
        D.ShowcaseCameras[1].TargetZBiasCm = -800.0;
        D.ShowcaseCameras[1].FovDeg = 46.f;
        D.ShowcaseCameras[1].Caption = TEXT("HELICOPTER OVERVIEW  /  SILVERSTONE GP VENUE");
        D.ShowcaseCameras[1].ShortDescription = TEXT("Helicopter overview of Silverstone GP");

        // [2] Cinematic: Elevated Maggotts-Becketts-Chapel sweep clearing foreground barrier
        D.ShowcaseCameras[2].TargetCm = FVector(70000.0, 28000.0, 200.0);
        D.ShowcaseCameras[2].AzimuthBaseDeg = 26.0;
        D.ShowcaseCameras[2].AzimuthSwingDeg = 18.0;
        D.ShowcaseCameras[2].AzimuthFreqRadS = 0.18;
        D.ShowcaseCameras[2].DistanceCm = 21500.0;
        D.ShowcaseCameras[2].AltitudeCm = 8400.0;
        D.ShowcaseCameras[2].AltitudeSwingCm = 500.0;
        D.ShowcaseCameras[2].AltitudeFreqRadS = 0.25;
        D.ShowcaseCameras[2].RightFrameBiasCm = 2800.0;
        D.ShowcaseCameras[2].TargetZBiasCm = 150.0;
        D.ShowcaseCameras[2].FovDeg = 45.f;
        D.ShowcaseCameras[2].Caption = TEXT("TRACKSIDE SWEEP  /  MAGGOTTS & BECKETTS");
        D.ShowcaseCameras[2].ShortDescription = TEXT("Trackside view of Maggotts & Becketts");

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
        D.ShortName = TEXT("Spa-Francorchamps");
        D.CountryTag = TEXT("BELGIUM");
        D.Region = TEXT("Stavelot, Ardennes, Belgium");
        D.LayoutId = TEXT("gp-24h");
        D.LayoutName = TEXT("FIA GT3 24h Grand Prix");
        D.LayoutTag = TEXT("FIA 24H GP");
        D.LayoutDescription = TEXT("7.004 km FIA Grade 1 Ardennes GP layout with 19 corners and 102.2 m vertical relief");
        D.Direction = TEXT("Clockwise");
        D.Description = TEXT("Iconic 7.004 km Belgian Ardennes Grand Prix circuit featuring 102.2 m of elevation change, 19 flowing corners including La Source, Eau Rouge/Raidillon, Pouhon, Blanchimont, and the Bus Stop chicane.");
        D.LayoutSource = TEXT("Tools/Track/Spa/BuildSpaSurvey.py  /  Source/UnrealTour/Track/SpaSurvey.inl");
        D.Aliases = {
            TEXT("spa"), TEXT("spa-gp"), TEXT("spa-francorchamps"),
            TEXT("spa-francorchamps-gp"), TEXT("francorchamps"), TEXT("be")
        };

        D.LengthM = 7004.0;
        D.ElevationGainM = 102.2;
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
        D.MinimapAspectBias = 1.45;
        // Steep 102.2 m Ardennes relief & 285->65 km/h stops (La Source, Les Combes, Bus Stop):
        // match sustained Step 13 MF6.2 + ABS braking envelope cleanly across all difficulty tiers.
        D.AiBrakeUseScale = 0.86;

        // Classic Spa Red-Yellow FIA Kerbs
        D.KerbStyle.WidthCm = 103.0;
        D.KerbStyle.PeakHeightCm = 4.95;
        D.KerbStyle.RibPitchCm = 66.7;
        D.KerbStyle.InnerLipCm = 14.0;
        D.KerbStyle.PrimaryColor = FLinearColor(0.64f, 0.022f, 0.016f);
        D.KerbStyle.SecondaryColor = FLinearColor(0.90f, 0.62f, 0.014f);
        D.KerbStyle.AntiCutColor = FLinearColor(0.026f, 0.138f, 0.076f);
        D.KerbStyle.bUseAntiCutAstro = true;

        // Ardennes crisp afternoon atmosphere (raking cross-light sculpting Eau Rouge/Raidillon & Kemmel)
        D.Atmosphere.SunPitchDeg = -30.f;
        D.Atmosphere.SunYawDeg = -58.f;
        D.Atmosphere.SunIntensityLux = 11.0f;
        D.Atmosphere.SunTint = FLinearColor(0.985f, 0.972f, 0.945f);
        D.Atmosphere.FogDensity = 0.0019f;
        D.Atmosphere.FogHeightFalloff = 0.22f;
        D.Atmosphere.CloudCoverage = 0.46f;
        D.Atmosphere.SkyIntensity = 1.0f;

        // [0] Orbit: Eau Rouge / Raidillon steep 16.8% uphill showcase
        D.ShowcaseCameras[0].TargetCm = FVector(-29500.0, -76500.0, 1400.0);
        D.ShowcaseCameras[0].AzimuthBaseDeg = -135.0;
        D.ShowcaseCameras[0].AzimuthSwingDeg = 18.0;
        D.ShowcaseCameras[0].AzimuthFreqRadS = 0.16;
        D.ShowcaseCameras[0].DistanceCm = 28000.0;
        D.ShowcaseCameras[0].AltitudeCm = 11500.0;
        D.ShowcaseCameras[0].AltitudeSwingCm = 650.0;
        D.ShowcaseCameras[0].AltitudeFreqRadS = 0.20;
        D.ShowcaseCameras[0].RightFrameBiasCm = 3500.0;
        D.ShowcaseCameras[0].TargetZBiasCm = 600.0;
        D.ShowcaseCameras[0].FovDeg = 46.f;
        D.ShowcaseCameras[0].Caption = TEXT("HERO AERIAL  /  EAU ROUGE & RAIDILLON");
        D.ShowcaseCameras[0].ShortDescription = TEXT("Aerial sweep over Eau Rouge & Raidillon climb");

        // [1] TopDown: Full Ardennes 7.004 km circuit overview
        D.ShowcaseCameras[1].TargetCm = FVector(0.0, 0.0, 3500.0);
        D.ShowcaseCameras[1].AzimuthBaseDeg = -110.0;
        D.ShowcaseCameras[1].AzimuthSwingDeg = 12.0;
        D.ShowcaseCameras[1].AzimuthFreqRadS = 0.14;
        D.ShowcaseCameras[1].DistanceCm = 115000.0;
        D.ShowcaseCameras[1].AltitudeCm = 92000.0;
        D.ShowcaseCameras[1].AltitudeSwingCm = 0.0;
        D.ShowcaseCameras[1].AltitudeFreqRadS = 0.0;
        D.ShowcaseCameras[1].RightFrameBiasCm = 8000.0;
        D.ShowcaseCameras[1].TargetZBiasCm = 0.0;
        D.ShowcaseCameras[1].FovDeg = 46.f;
        D.ShowcaseCameras[1].Caption = TEXT("HELICOPTER OVERVIEW  /  SPA-FRANCORCHAMPS");
        D.ShowcaseCameras[1].ShortDescription = TEXT("Helicopter overview of the 7.004 km Ardennes loop");

        // [2] Cinematic: Pouhon fast double-apex downhill left
        D.ShowcaseCameras[2].TargetCm = FVector(22000.0, -24000.0, 3900.0);
        D.ShowcaseCameras[2].AzimuthBaseDeg = 35.0;
        D.ShowcaseCameras[2].AzimuthSwingDeg = 18.0;
        D.ShowcaseCameras[2].AzimuthFreqRadS = 0.18;
        D.ShowcaseCameras[2].DistanceCm = 24000.0;
        D.ShowcaseCameras[2].AltitudeCm = 9500.0;
        D.ShowcaseCameras[2].AltitudeSwingCm = 500.0;
        D.ShowcaseCameras[2].AltitudeFreqRadS = 0.24;
        D.ShowcaseCameras[2].RightFrameBiasCm = 2800.0;
        D.ShowcaseCameras[2].TargetZBiasCm = 250.0;
        D.ShowcaseCameras[2].FovDeg = 45.f;
        D.ShowcaseCameras[2].Caption = TEXT("TRACKSIDE SWEEP  /  POUHON DOUBLE APEX");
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

        D.TelemetryZones[0] = {TEXT("LaSource"), 135.0, 265.0, 255.0, 335.0, 335.0, 415.0};
        D.TelemetryZones[1] = {TEXT("LesCombes"), 2010.0, 2200.0, 2190.0, 2345.0, 2345.0, 2430.0};
        D.TelemetryZones[2] = {TEXT("BusStop"), 6460.0, 6640.0, 6630.0, 6755.0, 6755.0, 6840.0};

        D.PhotoAuditViews = {
            {TEXT("01-lasource"),     280.0,  -22.0, 17.0,   4200.0, 68.f, false},
            {TEXT("02-eaurouge"),     835.0,   -8.0, 13.0,   5200.0, 70.f, false},
            {TEXT("03-kemmel"),      1580.0,  -12.0, 14.0,   4800.0, 68.f, false},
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

    const TArray<FTourTrackDescriptor>& BuildRegistry()
    {
        static const TArray<FTourTrackDescriptor> Entries = {
            MakeSilverstoneDescriptor(),
            MakeSpaDescriptor(),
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
    const_cast<TourCircuit::FTourCircuitSurvey&>(Built.Get()).AiBrakeUseScale = Desc.AiBrakeUseScale;
    Cache.Add(Desc.CircuitId, Built);
    return Built;
}

const TArray<FTourTrackDescriptor>& All() { return FTourTrackRegistry::All(); }
TArray<const FTourTrackDescriptor*> MenuTracks() { return FTourTrackRegistry::MenuTracks(); }
FString NormalizeId(const FString& Raw) { return FTourTrackRegistry::NormalizeId(Raw); }
const FTourTrackDescriptor* Find(const FString& IdOrAlias) { return FTourTrackRegistry::Find(IdOrAlias); }
const FTourTrackDescriptor* FindById(ETourCircuitId Id) { return FTourTrackRegistry::FindById(Id); }
const FTourTrackDescriptor& ById(ETourCircuitId Id) { return FTourTrackRegistry::ById(Id); }
const FTourTrackDescriptor& SelectedFromCommandLine() { return FTourTrackRegistry::SelectedFromCommandLine(); }
TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey(ETourCircuitId Id) { return FTourTrackRegistry::GetSurvey(Id); }
}
