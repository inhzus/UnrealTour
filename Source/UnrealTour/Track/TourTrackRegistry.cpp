#include "TourTrackRegistry.h"
#include "TourTrack.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourCircuit
{
    TSharedRef<const FTourCircuitSurvey> BuildSilverstoneSurvey();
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
        D.CountryTag = TEXT("GREAT BRITAIN");
        D.Region = TEXT("Northamptonshire, United Kingdom");
        D.LayoutId = TEXT("gp-2024");
        D.LayoutName = TEXT("2024 Grand Prix");
        D.LayoutTag = TEXT("GRAND PRIX");
        D.LayoutDescription = TEXT("Surveyed GP loop through the short-course junctions (current game layout)");
        D.Direction = TEXT("Clockwise");
        D.Description = TEXT("Surveyed 2024 Grand Prix loop. Clockwise, flat asphalt, 18 numbered bends from Abbey to Club with variable 12.4-17.2 m road width and kerbed corner complexes.");
        D.LayoutSource = TEXT("Tools/Track/BuildSilverstone.py  /  Source/UnrealTour/Track/Silverstone.inl");
        D.Aliases = {
            TEXT("silverstone"), TEXT("silverstone-gp"), TEXT("silverstone-2024-gp"),
            TEXT("silverstone2024"), TEXT("ss"), TEXT("gb")
        };

        D.LengthM = 5891.0;
        D.ElevationGainM = 0.0;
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

    const TArray<FTourTrackDescriptor>& BuildRegistry()
    {
        static const TArray<FTourTrackDescriptor> Entries = {
            MakeSilverstoneDescriptor(),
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

const TArray<FTourTrackDescriptor>& All() { return FTourTrackRegistry::All(); }
TArray<const FTourTrackDescriptor*> MenuTracks() { return FTourTrackRegistry::MenuTracks(); }
FString NormalizeId(const FString& Raw) { return FTourTrackRegistry::NormalizeId(Raw); }
const FTourTrackDescriptor* Find(const FString& IdOrAlias) { return FTourTrackRegistry::Find(IdOrAlias); }
const FTourTrackDescriptor* FindById(ETourCircuitId Id) { return FTourTrackRegistry::FindById(Id); }
const FTourTrackDescriptor& ById(ETourCircuitId Id) { return FTourTrackRegistry::ById(Id); }
const FTourTrackDescriptor& SelectedFromCommandLine() { return FTourTrackRegistry::SelectedFromCommandLine(); }
TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey(ETourCircuitId Id) { return FTourTrackRegistry::GetSurvey(Id); }
}
