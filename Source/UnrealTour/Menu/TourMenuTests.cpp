#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "TourMenuModel.h"
#include "TourMenuSafeFrame.h"
#include "TourMenuStage.h"
#include "TourLocalization.h"
#include "TourInputGlyphs.h"
#include "TourMenuMap.h"
#include "TourCircuitDiagram.h"
#include "../HUD/TourSlatePauseMenu.h"
#include "../HUD/TourSlateRaceResults.h"
#include "../HUD/TourSlateAIGrid.h"
#include "../HUD/TourDisplayInternal.h"
#include "../TourDisplay.h"
#include "../TourMode.h"
#include "../TourRaceSession.h"
#include "../Track/CircuitLayout.h"
#include "../Track/MonzaSurveyMeta.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
    FString MenuTestDir()
    {
        return FPaths::ProjectSavedDir() / TEXT("MenuTest") / FString::Printf(TEXT("%d"), FPlatformProcess::GetCurrentProcessId());
    }

    bool Finite(const FVector& V)
    {
        return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z);
    }

    bool Finite(const FLinearColor& C)
    {
        return FMath::IsFinite(C.R) && FMath::IsFinite(C.G) && FMath::IsFinite(C.B) && FMath::IsFinite(C.A);
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuRegistryTest, "UnrealTour.Menu.Registry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuRegistryTest::RunTest(const FString&)
{
    using namespace TourMenu;
    const TArray<FVehicleEntry>& Vehicles = TourMenu::Vehicles();
    TestEqual(TEXT("Six vehicles are registered (SU7 + 5 GT3s)"), Vehicles.Num(), 6);
    int32 Su7Index = INDEX_NONE;
    int32 Gt3Index = INDEX_NONE;
    int32 PorscheIndex = INDEX_NONE;
    int32 AmgIndex = INDEX_NONE;
    int32 BmwIndex = INDEX_NONE;
    int32 McLarenIndex = INDEX_NONE;
    for (int32 I = 0; I < Vehicles.Num(); ++I)
    {
        if (Vehicles[I].Id == TEXT("su7-ultra")) Su7Index = I;
        if (Vehicles[I].Id == TEXT("huracan-gt3")) Gt3Index = I;
        if (Vehicles[I].Id == TEXT("porsche-992-gt3-r")) PorscheIndex = I;
        if (Vehicles[I].Id == TEXT("mercedes-amg-gt3-evo")) AmgIndex = I;
        if (Vehicles[I].Id == TEXT("bmw-m4-gt3")) BmwIndex = I;
        if (Vehicles[I].Id == TEXT("mclaren-720s-gt3")) McLarenIndex = I;
    }
    TestTrue(TEXT("Xiaomi SU7 Ultra is registered"), Su7Index != INDEX_NONE);
    TestTrue(TEXT("Lamborghini Huracan GT3 is registered"), Gt3Index != INDEX_NONE);
    TestTrue(TEXT("Porsche 911 GT3 R (992) is registered"), PorscheIndex != INDEX_NONE);
    TestTrue(TEXT("Mercedes-AMG GT3 Evo is registered"), AmgIndex != INDEX_NONE);
    TestTrue(TEXT("BMW M4 GT3 is registered"), BmwIndex != INDEX_NONE);
    TestTrue(TEXT("McLaren 720S GT3 is registered"), McLarenIndex != INDEX_NONE);
    if (AmgIndex != INDEX_NONE && BmwIndex != INDEX_NONE && McLarenIndex != INDEX_NONE)
    {
        TestEqual(TEXT("AMG registry id"), Vehicles[AmgIndex].RegistryId, FString(TEXT("MercedesAmgGT3Evo")));
        TestTrue(TEXT("AMG authentic showcase specs (423 kW / 635 Nm / 1330 kg)"),
            FMath::IsNearlyEqual(Vehicles[AmgIndex].PeakPowerKw, 423.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[AmgIndex].TorqueNm, 635.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[AmgIndex].MassKg, 1330.0, 0.5));
        TestEqual(TEXT("BMW registry id"), Vehicles[BmwIndex].RegistryId, FString(TEXT("BmwM4GT3")));
        TestTrue(TEXT("BMW authentic showcase specs (425 kW / 650 Nm / 1325 kg / 2.917 m WB)"),
            FMath::IsNearlyEqual(Vehicles[BmwIndex].PeakPowerKw, 425.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[BmwIndex].TorqueNm, 650.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[BmwIndex].MassKg, 1325.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[BmwIndex].WheelbaseM, 2.917, 0.002));
        TestEqual(TEXT("McLaren registry id"), Vehicles[McLarenIndex].RegistryId, FString(TEXT("McLaren720SGT3")));
        TestTrue(TEXT("McLaren authentic showcase specs (419 kW / 640 Nm / 1290 kg)"),
            FMath::IsNearlyEqual(Vehicles[McLarenIndex].PeakPowerKw, 419.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[McLarenIndex].TorqueNm, 640.0, 0.5) &&
            FMath::IsNearlyEqual(Vehicles[McLarenIndex].MassKg, 1290.0, 0.5));

        // Verify CLI alias resolution & cycling across all 6 vehicles cleanly.
        FMenuState AliasState;
        FConfigValues Cli;
        Cli.Vehicle = TEXT("AMG"); ApplyConfig(AliasState, Cli);
        TestEqual(TEXT("AMG alias selects mercedes-amg-gt3-evo"), GetVehicle(AliasState).Id, FString(TEXT("mercedes-amg-gt3-evo")));
        Cli.Vehicle = TEXT("M4"); ApplyConfig(AliasState, Cli);
        TestEqual(TEXT("M4 alias selects bmw-m4-gt3"), GetVehicle(AliasState).Id, FString(TEXT("bmw-m4-gt3")));
        Cli.Vehicle = TEXT("720S"); ApplyConfig(AliasState, Cli);
        TestEqual(TEXT("720S alias selects mclaren-720s-gt3"), GetVehicle(AliasState).Id, FString(TEXT("mclaren-720s-gt3")));
    }
    if (PorscheIndex != INDEX_NONE)
    {
        const FVehicleEntry& P992 = Vehicles[PorscheIndex];
        TestEqual(TEXT("Porsche registry id"), P992.RegistryId, FString(TEXT("Porsche992GT3R")));
        TestEqual(TEXT("Porsche brand"), P992.Brand, FString(TEXT("PORSCHE")));
        TestEqual(TEXT("Porsche banner tag"), P992.BannerTag, FString(TEXT("GT3")));
        TestEqual(TEXT("Porsche hero title"), P992.HeroTitle, FString(TEXT("911 GT3 R")));
        TestTrue(TEXT("Porsche combustion flag & GT3 class"), P992.bCombustion && P992.VehicleClass == ETourVehicleClass::Gt3);
        TestEqual(TEXT("Porsche default livery"), P992.Paint(0).Id, FString(TEXT("rexy-80")));
        TestTrue(TEXT("Porsche has multiple paints"), P992.Paints.Num() >= 5);
        // Verify CLI alias & INI round-trip for Porsche992GT3R.
        FMenuState P992State;
        FConfigValues P992Cli;
        P992Cli.Vehicle = TEXT("992");
        ApplyConfig(P992State, P992Cli);
        TestEqual(TEXT("992 alias selects porsche-992-gt3-r"), GetVehicle(P992State).Id, FString(TEXT("porsche-992-gt3-r")));
    }

    // Verify Scheme A2 Garage 6-car horizontal plaque rail displays all vehicles cleanly in [147, 1555] with zero overlap.
    for (const int32 Count : {2, 3, 4, 5, 6})
    {
        for (int32 Sel = 0; Sel < Count; ++Sel)
        {
            int32 VisibleCount = 0;
            bool bSelectedVisible = false;
            float PrevRight = -1.f;
            for (int32 I = 0; I < Count; ++I)
            {
                const TourUI::FGarageCardRect R = TourUI::ComputeGarageCardLayout(Count, Sel, I);
                if (!R.bVisible) continue;
                ++VisibleCount;
                if (I == Sel) bSelectedVisible = true;
                TestTrue(FString::Printf(TEXT("Garage card %d/%d fits strictly inside [147, 1555]"), I, Count),
                    R.X >= 147.f && R.X + R.W <= 1555.5f && R.W >= 200.f);
                if (PrevRight > 0.f)
                {
                    TestTrue(FString::Printf(TEXT("Garage card %d/%d does not overlap previous card"), I, Count),
                        R.X >= PrevRight + 4.f);
                }
                PrevRight = R.X + R.W;
            }
            TestEqual(FString::Printf(TEXT("Garage visible card count for %d cars"), Count), VisibleCount, Count);
            TestTrue(FString::Printf(TEXT("Selected car %d is visible in %d-car Garage"), Sel, Count), bSelectedVisible);
        }
    }
    if (Gt3Index != INDEX_NONE)
    {
        const FVehicleEntry& Gt3 = Vehicles[Gt3Index];
        TestEqual(TEXT("GT3 registry id"), Gt3.RegistryId, FString(TEXT("GT3")));
        TestTrue(TEXT("GT3 combustion flag"), Gt3.bCombustion && FMath::IsNearlyZero(Gt3.BatteryKwh));
        TestTrue(TEXT("GT3 FIA GT3 Silverstone BoP peak power 424.7 kW"), FMath::IsNearlyEqual(Gt3.PeakPowerKw, 424.743, 0.1));
        TestTrue(TEXT("GT3 FIA GT3 Silverstone BoP torque 554 Nm"), FMath::IsNearlyEqual(Gt3.TorqueNm, 554., 0.1));
        TestTrue(TEXT("GT3 mass 1300 kg"), FMath::IsNearlyEqual(Gt3.MassKg, 1300., 0.1));
        TestFalse(TEXT("GT3 credit line present"), Gt3.CreditLine.IsEmpty());
        TestEqual(TEXT("GT3 default livery"), Gt3.Paint(0).Id, FString(TEXT("iron-dames-83")));
    }
    if (Su7Index != INDEX_NONE)
    {
        const FVehicleEntry& Car = Vehicles[Su7Index];
        TestTrue(TEXT("Peak power matches drivetrain constants"), FMath::IsNearlyEqual(Car.PeakPowerKw, TourUltra::FSpec::PeakW * 0.001, 0.01));
        TestTrue(TEXT("Rated power matches drivetrain constants"), FMath::IsNearlyEqual(Car.RatedPowerKw, 600., 0.01));
        TestTrue(TEXT("Motor power matches motor map"), FMath::IsNearlyEqual(Car.MotorPowerKw, 1138., 0.01));
        TestTrue(TEXT("Torque matches motor map"), FMath::IsNearlyEqual(Car.TorqueNm, 1770., 0.01));
        TestTrue(TEXT("Mass matches curb + driver"), FMath::IsNearlyEqual(Car.MassKg, TourUltra::FSpec::Mass, 0.01));
        TestTrue(TEXT("Usable battery"), FMath::IsNearlyEqual(Car.BatteryKwh, 90., 0.01));
        TestTrue(TEXT("0-100 estimate"), FMath::IsNearlyEqual(Car.ZeroTo100S, 2.39, 0.001));
        TestTrue(TEXT("Top speed estimate"), FMath::IsNearlyEqual(Car.TopSpeedKph, 362., 0.001));
        TestEqual(TEXT("Three motors"), Car.MotorCount, 3);
        TestTrue(TEXT("Paint variants available"), Car.Paints.Num() >= 2);
        TSet<FString> PaintIds;
        for (const FPaintVariant& Paint : Car.Paints)
        {
            TestFalse(TEXT("Paint id non-empty"), Paint.Id.IsEmpty());
            TestFalse(TEXT("Paint name non-empty"), Paint.Name.IsEmpty());
            PaintIds.Add(Paint.Id);
        }
        TestEqual(TEXT("Paint ids unique"), PaintIds.Num(), Car.Paints.Num());
        TestEqual(TEXT("Default paint is Lightning Yellow"), Car.Paint(0).Id, FString(TEXT("lightning-yellow")));
        TestEqual(TEXT("SU7 has 7 curated Wave B paint presets including Rosso Corsa"), Car.Paints.Num(), 7);
        const int32 RossoIdx = Car.Paints.IndexOfByPredicate([](const FPaintVariant& P) { return P.Id == TEXT("rosso-corsa-clean"); });
        TestTrue(TEXT("Rosso Corsa paint is registered on SU7 Ultra"), RossoIdx != INDEX_NONE);
        if (RossoIdx != INDEX_NONE)
        {
            const FPaintVariant& Rosso = Car.Paints[RossoIdx];
            TestEqual(TEXT("Rosso Corsa display name"), Rosso.Name, FString(TEXT("Rosso Corsa")));
            TestTrue(TEXT("Rosso Corsa is crimson-dominant linear albedo"),
                Rosso.Color.R > 0.45f && Rosso.Color.R < 0.75f && Rosso.Color.G < 0.03f && Rosso.Color.B < 0.02f);
            TestTrue(TEXT("Rosso Corsa glossy clearcoat calibration"),
                Rosso.Metallic >= 0.05f && Rosso.Metallic <= 0.30f && Rosso.Roughness >= 0.08f && Rosso.Roughness <= 0.22f
                && FMath::IsNearlyEqual(Rosso.Coat, TourVehiclePbr::GlossCoatWeight, 0.01f)
                && FMath::IsNearlyEqual(Rosso.CoatRoughness, TourVehiclePbr::GlossCoatRoughness, 0.005f));
            TestFalse(TEXT("Rosso Corsa clean factory paint uses stripe-delete"), Rosso.bShowStripe);
        }
        TestEqual(TEXT("Paint index wraps"), Car.Paint(999).Id, Car.Paint(999 % Car.Paints.Num()).Id);
    }

    const TArray<FTrackEntry>& Tracks = TourMenu::Tracks();
    TestTrue(TEXT("All 4 circuits (Silverstone, Spa, Suzuka, Monza) are registered in Menu"), Tracks.Num() >= 4);
    int32 SilverIndex = INDEX_NONE;
    int32 SpaIndex = INDEX_NONE;
    int32 SuzukaIndex = INDEX_NONE;
    int32 MonzaIndex = INDEX_NONE;
    for (int32 I = 0; I < Tracks.Num(); ++I)
    {
        if (Tracks[I].Id == TEXT("silverstone-2024-gp")) SilverIndex = I;
        if (Tracks[I].Id == TEXT("spa-francorchamps-gp")) SpaIndex = I;
        if (Tracks[I].Id == TEXT("suzuka-gp")) SuzukaIndex = I;
        if (Tracks[I].Id == TEXT("monza-gp")) MonzaIndex = I;
    }
    TestTrue(TEXT("Silverstone 2024 GP is registered"), SilverIndex != INDEX_NONE);
    TestTrue(TEXT("Spa-Francorchamps GP is registered in Menu"), SpaIndex != INDEX_NONE);
    TestTrue(TEXT("Suzuka Circuit GP is registered in Menu"), SuzukaIndex != INDEX_NONE);
    TestTrue(TEXT("Monza GP is registered in Menu"), MonzaIndex != INDEX_NONE);
    if (SilverIndex != INDEX_NONE)
    {
        const FTrackEntry& Track = Tracks[SilverIndex];
        TestTrue(TEXT("Surveyed length 5891 m"), FMath::IsNearlyEqual(Track.LengthM, 5891., 1.5));
        TestTrue(TEXT("FIA length 5891 m"), FMath::IsNearlyEqual(Track.FiaLengthM, 5891., 0.1));
        TestEqual(TEXT("Silverstone country tag UK"), Track.CountryTag, FString(TEXT("UK")));
        TestTrue(TEXT("Silverstone elevation relief 11.1 m"), FMath::IsNearlyEqual(Track.ElevationGainM, 11.1, 0.2));
        TestEqual(TEXT("Silverstone direction"),Track.Direction,FString(TEXT("Clockwise")));
        TestTrue(TEXT("An empty paint list resolves safely"),FVehicleEntry{}.Paint(0).Id.IsEmpty());
        TestTrue(TEXT("An empty layout list resolves safely"),FTrackEntry{}.Variation(0).Id.IsEmpty());
        TestEqual(TEXT("18 numbered GP bends"), Track.CornerCount, 18);
        TestEqual(TEXT("2946 survey samples"), Track.SampleCount, TourCircuit::Samples);
        TestTrue(TEXT("Surveyed minimum width 12.38 m"), FMath::IsNearlyEqual(Track.MinWidthM, 12.38, 0.05));
        TestTrue(TEXT("Surveyed maximum width 17.18 m"), FMath::IsNearlyEqual(Track.MaxWidthM, 17.18, 0.05));
        TestEqual(TEXT("One label per bend"), Track.BendLabels.Num(), Track.CornerCount);
        TestEqual(TEXT("One surveyed variation"), Track.Variations.Num(), 1);
        TestEqual(TEXT("Current GP variation"), Track.Variation(0).Id, FString(TEXT("gp-2024")));
        TestTrue(TEXT("Variation wraps"), Track.Variation(-1).Id == Track.Variation(0).Id);
        TestFalse(TEXT("Description present"), Track.Description.IsEmpty());
        TestFalse(TEXT("Character summary present"), Track.CharacterSummary.IsEmpty());
        TestEqual(TEXT("Silverstone 6 corner highlights"), Track.Highlights.Num(), 6);
        TestTrue(TEXT("Named corner complexes"), Track.CornerNames.Num() >= 15);
    }
    if (SpaIndex != INDEX_NONE)
    {
        const FTrackEntry& Spa = Tracks[SpaIndex];
        TestEqual(TEXT("Spa CircuitId"), Spa.CircuitId, TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        TestEqual(TEXT("Spa country tag BELGIUM"), Spa.CountryTag, FString(TEXT("BELGIUM")));
        TestTrue(TEXT("Spa FIA length 7004 m"), FMath::IsNearlyEqual(Spa.FiaLengthM, 7004., 0.1));
        TestTrue(TEXT("Spa surveyed length ~7004 m"), FMath::IsNearlyEqual(Spa.LengthM, 7004., 5.0));
        TestEqual(TEXT("Spa 19 FIA corners"), Spa.CornerCount, 19);
        TestTrue(TEXT("Spa elevation relief 102.2 m"), FMath::IsNearlyEqual(Spa.ElevationGainM, 102.2, 0.2));
        TestFalse(TEXT("Spa description present"), Spa.Description.IsEmpty());
        TestFalse(TEXT("Spa character summary present"), Spa.CharacterSummary.IsEmpty());
        TestEqual(TEXT("Spa 6 corner-by-corner highlights"), Spa.Highlights.Num(), 6);
        bool bHasEauRouge = false, bHasKemmel = false, bHasLesCombes = false,
             bHasPouhon = false, bHasBlanchimont = false, bHasBusStop = false;
        for (const FCornerHighlight& Hl : Spa.Highlights)
        {
            if (Hl.Name.Contains(TEXT("Eau Rouge"))) bHasEauRouge = true;
            if (Hl.Name.Contains(TEXT("Kemmel"))) bHasKemmel = true;
            if (Hl.Name.Contains(TEXT("Les Combes"))) bHasLesCombes = true;
            if (Hl.Name.Contains(TEXT("Pouhon"))) bHasPouhon = true;
            if (Hl.Name.Contains(TEXT("Blanchimont"))) bHasBlanchimont = true;
            if (Hl.Name.Contains(TEXT("Bus Stop"))) bHasBusStop = true;
        }
        TestTrue(TEXT("Spa guide includes Eau Rouge/Raidillon, Kemmel, Les Combes, Pouhon, Blanchimont, Bus Stop"),
            bHasEauRouge && bHasKemmel && bHasLesCombes && bHasPouhon && bHasBlanchimont && bHasBusStop);

        FTrackVisualData SpaVisual;
        TestTrue(TEXT("Spa visual data builds"), BuildTrackVisualData(Spa, SpaVisual));
        TestEqual(TEXT("Spa bends converted"), SpaVisual.Bends.Num(), 19);
        TestTrue(TEXT("Spa 2D diagram points populated"), DiagramPoints(Spa.CircuitId).Num() > 1000);
        TestTrue(TEXT("Spa 2D diagram landmarks populated"), DiagramLandmarks(Spa.CircuitId).Num() >= 9);
    }
    if (SuzukaIndex != INDEX_NONE)
    {
        const FTrackEntry& Suzuka = Tracks[SuzukaIndex];
        TestEqual(TEXT("Suzuka CircuitId"), Suzuka.CircuitId, TourTrackRegistry::ETourCircuitId::SuzukaGP);
        TestEqual(TEXT("Suzuka country tag JAPAN"), Suzuka.CountryTag, FString(TEXT("JAPAN")));
        TestEqual(TEXT("Suzuka direction Figure-8"), Suzuka.Direction, FString(TEXT("Figure-8")));
        TestTrue(TEXT("Suzuka FIA length 5807 m"), FMath::IsNearlyEqual(Suzuka.FiaLengthM, 5807., 0.1));
        TestTrue(TEXT("Suzuka surveyed length ~5807 m"), FMath::IsNearlyEqual(Suzuka.LengthM, 5807., 5.0));
        TestEqual(TEXT("Suzuka 18 FIA corners"), Suzuka.CornerCount, 18);
        TestTrue(TEXT("Suzuka elevation relief 40.4 m"), FMath::IsNearlyEqual(Suzuka.ElevationGainM, 40.4, 0.2));
        TestFalse(TEXT("Suzuka description present"), Suzuka.Description.IsEmpty());
        TestFalse(TEXT("Suzuka character summary present"), Suzuka.CharacterSummary.IsEmpty());
        TestEqual(TEXT("Suzuka 6 corner-by-corner highlights"), Suzuka.Highlights.Num(), 6);

        FTrackVisualData SuzukaVisual;
        TestTrue(TEXT("Suzuka visual data builds"), BuildTrackVisualData(Suzuka, SuzukaVisual));
        TestEqual(TEXT("Suzuka bends converted"), SuzukaVisual.Bends.Num(), 18);
        TestTrue(TEXT("Suzuka 2D diagram points populated"), DiagramPoints(Suzuka.CircuitId).Num() > 1000);
        TestTrue(TEXT("Suzuka 2D diagram landmarks populated"), DiagramLandmarks(Suzuka.CircuitId).Num() >= 8);
        int32 BrgFirst = 0, BrgLast = 0;
        TestTrue(TEXT("Suzuka Figure-8 diagram reports overpass bridge break"),
            DiagramOverpassRange(Suzuka.CircuitId, BrgFirst, BrgLast) && BrgLast > BrgFirst);
    }
    if (MonzaIndex != INDEX_NONE)
    {
        const FTrackEntry& Monza = Tracks[MonzaIndex];
        TestEqual(TEXT("Monza CircuitId"), Monza.CircuitId, TourTrackRegistry::ETourCircuitId::MonzaGP);
        TestEqual(TEXT("Monza country tag ITALY"), Monza.CountryTag, FString(TEXT("ITALY")));
        TestEqual(TEXT("Monza direction Clockwise"), Monza.Direction, FString(TEXT("Clockwise")));
        TestTrue(TEXT("Monza FIA length 5793 m"), FMath::IsNearlyEqual(Monza.FiaLengthM, 5793., 0.5));
        TestTrue(TEXT("Monza surveyed length ~5793 m"), FMath::IsNearlyEqual(Monza.LengthM, 5793., 5.0));
        TestEqual(TEXT("Monza 11 FIA corners"), Monza.CornerCount, 11);
        TestTrue(TEXT("Monza elevation relief 12.8 m"), FMath::IsNearlyEqual(Monza.ElevationGainM, 12.8, 0.5));
        TestFalse(TEXT("Monza description present"), Monza.Description.IsEmpty());
        TestFalse(TEXT("Monza character summary present"), Monza.CharacterSummary.IsEmpty());
        TestEqual(TEXT("Monza 6 corner-by-corner highlights"), Monza.Highlights.Num(), 6);
        for (int32 HIdx = 0; HIdx < Monza.Highlights.Num(); ++HIdx)
        {
            TestTrue(*FString::Printf(TEXT("Monza highlight %d EN note <= 90 chars"), HIdx),
                !Monza.Highlights[HIdx].Note.IsEmpty() && Monza.Highlights[HIdx].Note.Len() <= 90);
        }

        FTrackVisualData MonzaVisual;
        TestTrue(TEXT("Monza visual data builds"), BuildTrackVisualData(Monza, MonzaVisual));
        TestEqual(TEXT("Monza bends converted"), MonzaVisual.Bends.Num(), 11);
        TestTrue(TEXT("Monza 2D diagram points populated"), DiagramPoints(Monza.CircuitId).Num() > 1000);
        TestTrue(TEXT("Monza 2D diagram landmarks populated"), DiagramLandmarks(Monza.CircuitId).Num() >= 8);
        int32 BrgFirst = 0, BrgLast = 0;
        TestFalse(TEXT("Monza non-drivable Sopraelevata does NOT set Figure-8 overpass bridge break"),
            DiagramOverpassRange(Monza.CircuitId, BrgFirst, BrgLast));
    }

    for (int32 I = 0; I < int32(EMapView::Count); ++I)
    {
        const EMapView View = EMapView(I);
        EMapView Parsed = EMapView::Count;
        TestTrue(TEXT("Map view id round-trips"), ParseMapView(MapViewId(View), Parsed) && Parsed == View);
        TestTrue(TEXT("Map view label round-trips"), ParseMapView(MapViewLabel(View), Parsed) && Parsed == View);
    }
    TestEqual(TEXT("Short label Orbit"), MapViewShortLabel(EMapView::Orbit), FString(TEXT("AERIAL")));
    TestEqual(TEXT("Short label TopDown"), MapViewShortLabel(EMapView::TopDown), FString(TEXT("OVERVIEW")));
    TestEqual(TEXT("Short label Cinematic"), MapViewShortLabel(EMapView::Cinematic), FString(TEXT("TRACKSIDE")));
    if (SilverIndex != INDEX_NONE)
    {
        TestEqual(TEXT("Silverstone Aerial location caption"),
            MapViewLocationCaption(EMapView::Orbit, &Tracks[SilverIndex]), FString(TEXT("HAMILTON STRAIGHT & THE WING")));
        TestEqual(TEXT("Silverstone Overview location caption"),
            MapViewLocationCaption(EMapView::TopDown, &Tracks[SilverIndex]), FString(TEXT("SILVERSTONE GP VENUE")));
        TestEqual(TEXT("Silverstone Trackside location caption"),
            MapViewLocationCaption(EMapView::Cinematic, &Tracks[SilverIndex]), FString(TEXT("MAGGOTTS & BECKETTS")));
    }
    if (SpaIndex != INDEX_NONE)
    {
        TestEqual(TEXT("Spa Aerial location caption"),
            MapViewLocationCaption(EMapView::Orbit, &Tracks[SpaIndex]), FString(TEXT("EAU ROUGE & RAIDILLON")));
        TestEqual(TEXT("Spa Overview location caption"),
            MapViewLocationCaption(EMapView::TopDown, &Tracks[SpaIndex]), FString(TEXT("SPA-FRANCORCHAMPS")));
        TestEqual(TEXT("Spa Trackside location caption"),
            MapViewLocationCaption(EMapView::Cinematic, &Tracks[SpaIndex]), FString(TEXT("POUHON DOUBLE APEX")));
    }
    if (SuzukaIndex != INDEX_NONE)
    {
        TestEqual(TEXT("Suzuka Aerial location caption"),
            MapViewLocationCaption(EMapView::Orbit, &Tracks[SuzukaIndex]), FString(TEXT("MAIN STRAIGHT & FERRIS WHEEL")));
        TestEqual(TEXT("Suzuka Overview location caption"),
            MapViewLocationCaption(EMapView::TopDown, &Tracks[SuzukaIndex]), FString(TEXT("SUZUKA FIGURE-8")));
        TestEqual(TEXT("Suzuka Trackside location caption"),
            MapViewLocationCaption(EMapView::Cinematic, &Tracks[SuzukaIndex]), FString(TEXT("3D CROSSOVER BRIDGE & 130R")));
    }
    if (MonzaIndex != INDEX_NONE)
    {
        TestEqual(TEXT("Monza Aerial location caption"),
            MapViewLocationCaption(EMapView::Orbit, &Tracks[MonzaIndex]), FString(TEXT("RETTIFILO STRAIGHT & PIT COMPLEX")));
        TestEqual(TEXT("Monza Overview location caption"),
            MapViewLocationCaption(EMapView::TopDown, &Tracks[MonzaIndex]), FString(TEXT("PARCO DI MONZA")));
        TestEqual(TEXT("Monza Trackside location caption"),
            MapViewLocationCaption(EMapView::Cinematic, &Tracks[MonzaIndex]), FString(TEXT("SOPRAELEVATA & ASCARI")));
    }
    EMapView Ignored = EMapView::Orbit;
    TestFalse(TEXT("Unknown map view rejected"), ParseMapView(TEXT("sideways"), Ignored));

    // Visual data accepts the real survey and rejects unknown tracks.
    FTrackVisualData Visual;
    TestTrue(TEXT("Silverstone visual data builds"), BuildTrackVisualData(Tracks[SilverIndex], Visual));
    TestEqual(TEXT("All survey samples converted"), Visual.Points.Num(), TourCircuit::Samples);
    TestEqual(TEXT("All bends converted"), Visual.Bends.Num(), 18);
    TestTrue(TEXT("Real length preserved"), FMath::IsNearlyEqual(Visual.RealLengthM, Tracks[SilverIndex].LengthM, 0.5));
    TestTrue(TEXT("Display scale 1:100"), FMath::IsNearlyEqual(Visual.Length, Visual.RealLengthM * 100. * MapDisplayScale, 2.));
    TestTrue(TEXT("Widths use visual exaggeration"), FMath::IsNearlyEqual(Visual.HalfWidths[0], Visual.RealHalfWidthM[0] * 100. * MapDisplayScale * MapWidthExaggeration, 0.01));
    for (const FTrackBendVisual& Bend : Visual.Bends)
    {
        TestTrue(TEXT("Apex inside bend range"), Bend.ApexIndex >= Bend.StartIndex && Bend.ApexIndex <= Bend.EndIndex);
        TestFalse(TEXT("Bend label present"), Bend.Label.IsEmpty());
    }
    FTrackEntry Unknown;
    Unknown.Id = TEXT("unknown-track");
    FTrackVisualData UnknownVisual;
    TestFalse(TEXT("Unknown track has no provider"), BuildTrackVisualData(Unknown, UnknownVisual));
    TestTrue(TEXT("Unknown provider leaves empty data"), UnknownVisual.Points.IsEmpty());
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuStateTest, "UnrealTour.Menu.State",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuStateTest::RunTest(const FString&)
{
    using namespace TourMenu;
    FMenuState State;
    TestEqual(TEXT("Default vehicle"), State.Vehicle, 0);
    TestEqual(TEXT("Default paint"), State.Paint, 0);
    TestEqual(TEXT("Default track"), State.Track, 0);
    TestEqual(TEXT("Default variation"), State.Variation, 0);
    TestTrue(TEXT("Default view is Orbit"), State.MapView == EMapView::Orbit);
    TestEqual(TEXT("Default focus is Start"), State.Focus, int32(EFocus::Start));
    TestTrue(TEXT("Default session mode is Race"), State.RaceMode == ERaceMode::Race);
    TestEqual(TEXT("Default Race AI count is 7"), State.AICount, DefaultRaceAICount);
    TestEqual(TEXT("Default Race lap count is 3"), State.LapCount, DefaultLapCount);
    TestFalse(TEXT("No initial status"), HasStatus(State));

    // LapCount preset stepping (1 / 3 / 5 / 10 / 15) & wrap-around.
    StepLapCount(State, -1);
    TestEqual(TEXT("StepLapCount -1 from 3 -> 1"), State.LapCount, 1);
    StepLapCount(State, -1);
    TestEqual(TEXT("StepLapCount -1 from 1 wraps -> 15"), State.LapCount, 15);
    StepLapCount(State, 1);
    TestEqual(TEXT("StepLapCount +1 from 15 wraps -> 1"), State.LapCount, 1);
    StepLapCount(State, 1);
    TestEqual(TEXT("StepLapCount +1 from 1 -> 3"), State.LapCount, 3);
    StepLapCount(State, 1);
    TestEqual(TEXT("StepLapCount +1 from 3 -> 5"), State.LapCount, 5);
    StepLapCount(State, 1);
    TestEqual(TEXT("StepLapCount +1 from 5 -> 10"), State.LapCount, 10);
    StepLapCount(State, 1);
    TestEqual(TEXT("StepLapCount +1 from 10 -> 15"), State.LapCount, 15);
    SetLapCount(State, DefaultLapCount);

    // Qualifying mode dims/disables finite laps & auto-upgrades to Race with 2.5s toast on AICount >= 2.
    SetRaceMode(State, ERaceMode::Qualifying);
    TestFalse(TEXT("Qualifying disables finite laps"), UsesFiniteLaps(State.RaceMode));
    TestEqual(TEXT("Qualifying EffectiveLapCount is 0"), EffectiveLapCount(State), 0);
    TestEqual(TEXT("Qualifying defaults to 0 AI (Solo)"), EffectiveAICount(State), 0);
    MoveAICount(State, 1);
    TestTrue(TEXT("Qualifying 0 -> 1 AI stays Qualifying"), State.RaceMode == ERaceMode::Qualifying && State.AICount == 1);
    TestFalse(TEXT("Qualifying 0 -> 1 AI does not emit auto-upgrade toast"), HasStatus(State));
    MoveAICount(State, 1);
    TestTrue(TEXT("Qualifying 1 -> 2 AI auto-upgrades to Race (2 AI)"), State.RaceMode == ERaceMode::Race && State.AICount == 2);
    TestTrue(TEXT("Qualifying -> Race auto-upgrade emits 2.5s status toast"),
        HasStatus(State) && State.Status == QualifyingAutoUpgradeToast() &&
        FMath::IsNearlyEqual(State.StatusUntil - State.Clock, QualifyingAutoUpgradeToastSeconds, 0.01));
    State.Status.Reset();
    State.StatusUntil = -1.;
    SetRaceMode(State, ERaceMode::Race);
    SetAICount(State, DefaultRaceAICount);

    const int32 PaintCount = GetVehicle(State).Paints.Num();
    MovePaint(State, -1);
    TestEqual(TEXT("Paint wraps backwards"), State.Paint, PaintCount - 1);
    MovePaint(State, 1);
    TestEqual(TEXT("Paint wraps forwards"), State.Paint, 0);
    SetPaint(State, 1000);
    TestEqual(TEXT("SetPaint wraps"), State.Paint, 1000 % PaintCount);
    MoveVehicle(State, 1);
    TestEqual(TEXT("MoveVehicle advances to GT3"), State.Vehicle, 1);
    TestTrue(TEXT("Paint stays valid for GT3"), State.Paint >= 0 && State.Paint < GetVehicle(State).Paints.Num());
    MoveVehicle(State, -1);
    TestEqual(TEXT("MoveVehicle returns to SU7"), State.Vehicle, 0);
    TestTrue(TEXT("Paint stays valid for SU7"), State.Paint >= 0 && State.Paint < GetVehicle(State).Paints.Num());

    // Dynamic N-track cycling across all registered circuits (Silverstone, Spa, Suzuka, Monza, ...).
    const TArray<FTrackEntry>& AllTracks = Tracks();
    const int32 NumTracks = AllTracks.Num();
    TestTrue(TEXT("At least 4 menu tracks registered"), NumTracks >= 4);
    TestEqual(TEXT("Default track is index 0 (Silverstone)"), GetTrack(State).Id, AllTracks[0].Id);
    for (int32 Step = 1; Step <= NumTracks; ++Step)
    {
        MoveTrack(State, 1);
        TestEqual(*FString::Printf(TEXT("MoveTrack +1 step %d reaches track %d"), Step, Step % NumTracks),
            GetTrack(State).Id, AllTracks[Step % NumTracks].Id);
    }
    for (int32 Step = 1; Step <= NumTracks; ++Step)
    {
        MoveTrack(State, -1);
        const int32 ExpectedIdx = ((NumTracks - Step) % NumTracks + NumTracks) % NumTracks;
        TestEqual(*FString::Printf(TEXT("MoveTrack -1 step %d reaches track %d"), Step, ExpectedIdx),
            GetTrack(State).Id, AllTracks[ExpectedIdx].Id);
    }

    MoveMapView(State, 1);
    TestTrue(TEXT("Map view advances"), State.MapView == EMapView::TopDown);
    MoveMapView(State, -1);
    TestTrue(TEXT("Map view wraps"), State.MapView == EMapView::Orbit);
    MoveMapView(State, -1);
    TestTrue(TEXT("Map view wraps backwards"), State.MapView == EMapView::Cinematic);
    // Switching circuits resets MapView cleanly to Orbit (Hero Aerial).
    MoveTrack(State, 1);
    TestTrue(TEXT("MoveTrack resets MapView to Orbit"), State.MapView == EMapView::Orbit);
    MoveTrack(State, -1);
    SetMapView(State, EMapView::TopDown);
    TestTrue(TEXT("SetMapView"), State.MapView == EMapView::TopDown);

    SetFocus(State, EFocus::Start);
    MoveFocus(State, 1);
    TestEqual(TEXT("Focus advances"), State.Focus, int32(EFocus::Settings));
    MoveFocus(State, 1);
    TestEqual(TEXT("Focus advances to Quit"), State.Focus, int32(EFocus::Quit));
    MoveFocus(State, 1);
    TestEqual(TEXT("Focus wraps to Vehicle"), State.Focus, int32(EFocus::Vehicle));
    MoveFocus(State, -1);
    TestEqual(TEXT("Focus wraps back to Quit"), State.Focus, int32(EFocus::Quit));

    // Selector rows consume left/right; action rows do not.
    SetFocus(State, EFocus::Paint);
    const int32 BeforePaint = State.Paint;
    TestTrue(TEXT("Paint row adjusts"), AdjustFocus(State, 1));
    TestEqual(TEXT("Paint changed"), State.Paint, (BeforePaint + 1) % PaintCount);
    SetFocus(State, EFocus::MapView);
    TestTrue(TEXT("Map view row adjusts"), AdjustFocus(State, 1));
    SetFocus(State, EFocus::RaceMode);
    TestEqual(TEXT("RaceMode focus label"), FocusLabel(EFocus::RaceMode), FString(TEXT("Session mode")));
    TestTrue(TEXT("RaceMode row adjusts Race -> Qualifying"), AdjustFocus(State, 1) && State.RaceMode == ERaceMode::Qualifying);
    SetRaceMode(State, ERaceMode::Race);
    SetFocus(State, EFocus::LapCount);
    TestEqual(TEXT("LapCount focus label"), FocusLabel(EFocus::LapCount), FString(TEXT("Laps")));
    const int32 BeforeLaps = State.LapCount;
    TestTrue(TEXT("LapCount row adjusts in Race mode"), AdjustFocus(State, 1) && State.LapCount != BeforeLaps);
    SetFocus(State, EFocus::AICount);
    TestEqual(TEXT("AICount focus label"), FocusLabel(EFocus::AICount), FString(TEXT("Opponents")));
    const int32 BeforeAi = State.AICount;
    TestTrue(TEXT("AICount row adjusts in Race mode"), AdjustFocus(State, 1) && State.AICount != BeforeAi);
    SetFocus(State, EFocus::Difficulty);
    TestEqual(TEXT("Difficulty focus label"), FocusLabel(EFocus::Difficulty), FString(TEXT("Difficulty")));
    SetRaceMode(State, ERaceMode::Qualifying);
    SetFocus(State, EFocus::LapCount);
    TestFalse(TEXT("LapCount does not adjust in Qualifying mode"), AdjustFocus(State, 1));
    SetFocus(State, EFocus::Start);
    TestFalse(TEXT("Start row has no left/right adjustment"), AdjustFocus(State, 1));
    TestEqual(TEXT("Start activates"), ActivateFocus(State), EMenuCommand::Start);
    SetFocus(State, EFocus::Settings);
    TestEqual(TEXT("Settings activates"), ActivateFocus(State), EMenuCommand::Settings);
    SetFocus(State, EFocus::Quit);
    TestEqual(TEXT("Quit activates"), ActivateFocus(State), EMenuCommand::Quit);
    SetFocus(State, EFocus::Vehicle);
    TestEqual(TEXT("Selector activates as change"), ActivateFocus(State), EMenuCommand::Changed);
    SetFocus(State, EFocus::RaceMode);
    TestEqual(TEXT("RaceMode activates as change"), ActivateFocus(State), EMenuCommand::Changed);
    SetRaceMode(State, ERaceMode::Race);

    State.Status = TEXT("hello");
    State.StatusUntil = 5.;
    State.Clock = 2.;
    TestTrue(TEXT("Status visible before expiry"), HasStatus(State));
    State.Clock = 6.;
    TestFalse(TEXT("Status expires"), HasStatus(State));

    // Out-of-range persisted indices must resolve safely.
    State.Vehicle = 12345;
    State.Track = -77;
    State.Paint = 999;
    State.Variation = -5;
    TestFalse(TEXT("Wrapped vehicle resolves"), GetVehicle(State).Id.IsEmpty());
    TestFalse(TEXT("Wrapped paint resolves"), GetPaint(State).Id.IsEmpty());
    TestFalse(TEXT("Wrapped track resolves"), GetTrack(State).Id.IsEmpty());
    TestFalse(TEXT("Wrapped variation resolves"), GetVariation(State).Id.IsEmpty());

    // Phase 2 (Item 160): Discrete gamepad Left Stick & LT/RT trigger hysteresis.
    FGamepadDiscreteNav Nav;
    // Below 0.55 stick threshold must not trigger.
    FGamepadNavEdge E = Nav.Step(0.54f, 0.54f, false, false, 0.54f, false, false, 0.54f);
    TestEqual(TEXT("Stick X below 0.55 ignored"), E.StickX, 0);
    TestEqual(TEXT("Stick Y below 0.55 ignored"), E.StickY, 0);
    TestFalse(TEXT("LT below 0.55 ignored"), E.bLeftTrigger);
    TestFalse(TEXT("RT below 0.55 ignored"), E.bRightTrigger);

    // Crossing >= 0.55 triggers once; holding never repeats.
    E = Nav.Step(0.f, 0.55f, false, false, 0.f, false, false, 0.60f);
    TestEqual(TEXT("Stick Y >= 0.55 triggers Up once"), E.StickY, 1);
    TestTrue(TEXT("RT >= 0.55 triggers once"), E.bRightTrigger);
    E = Nav.Step(0.f, 0.85f, false, false, 0.f, false, false, 0.90f);
    TestEqual(TEXT("Held Stick Y does not hold-repeat"), E.StickY, 0);
    TestFalse(TEXT("Held RT does not hold-repeat"), E.bRightTrigger);

    // Dipping to 0.30 (>= 0.25) must NOT re-arm.
    E = Nav.Step(0.f, 0.30f, false, false, 0.f, false, false, 0.30f);
    E = Nav.Step(0.f, 0.75f, false, false, 0.f, false, false, 0.75f);
    TestEqual(TEXT("Stick Y stays latched above 0.25 re-arm"), E.StickY, 0);
    TestFalse(TEXT("RT stays latched above 0.25 re-arm"), E.bRightTrigger);

    // Returning < 0.25 re-arms cleanly.
    E = Nav.Step(0.f, 0.24f, false, false, 0.f, false, false, 0.24f);
    E = Nav.Step(0.f, 0.65f, false, false, 0.f, false, false, 0.65f);
    TestEqual(TEXT("Stick Y re-arms below 0.25"), E.StickY, 1);
    TestTrue(TEXT("RT re-arms below 0.25"), E.bRightTrigger);

    // Digital + analog LT on same pull deduplicates to a single edge.
    E = Nav.Step(0.f, 0.f, true, true, 0.60f, false, false, 0.f);
    TestTrue(TEXT("LT digital+analog fires once"), E.bLeftTrigger);
    E = Nav.Step(0.f, 0.f, false, true, 0.80f, false, false, 0.f);
    TestFalse(TEXT("LT stays latched while held"), E.bLeftTrigger);
    E = Nav.Step(0.f, 0.f, false, false, 0.10f, false, false, 0.f);
    E = Nav.Step(0.f, 0.f, true, false, 0.f, false, false, 0.f);
    TestTrue(TEXT("LT quick digital tap fires and immediately re-arms"), E.bLeftTrigger);
    TestFalse(TEXT("LT quick digital tap leaves trigger unlatched"), Nav.bLeftTriggerLatched);

    // Dominant-axis arbitration avoids diagonal double-triggers.
    Nav.Reset();
    E = Nav.Step(0.80f, 0.60f, false, false, 0.f, false, false, 0.f);
    TestEqual(TEXT("Diagonal push triggers dominant X axis"), E.StickX, 1);
    TestEqual(TEXT("Diagonal push suppresses minor Y axis"), E.StickY, 0);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuConfigTest, "UnrealTour.Menu.Config",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuConfigTest::RunTest(const FString&)
{
    using namespace TourMenu;
    const FString Dir = MenuTestDir();
    const FString UserPath = Dir / TEXT("MainMenu.ini");
    IFileManager::Get().DeleteDirectory(*Dir, false, true);

    TestTrue(TEXT("Checked-in default menu config exists"), IFileManager::Get().FileExists(*DefaultMenuConfigPath()));
    const FConfigValues Shipped = ReadConfigFile(DefaultMenuConfigPath());
    TestEqual(TEXT("Default vehicle"), Shipped.Vehicle, FString(TEXT("su7-ultra")));
    TestEqual(TEXT("Default paint"), Shipped.Paint, FString(TEXT("lightning-yellow")));
    TestEqual(TEXT("Default track"), Shipped.Track, FString(TEXT("silverstone-2024-gp")));
    TestEqual(TEXT("Default variation"), Shipped.Variation, FString(TEXT("gp-2024")));
    TestEqual(TEXT("Default map view"), Shipped.MapView, FString(TEXT("orbit")));
    TestEqual(TEXT("Default time of day"), Shipped.TimeOfDay, FString(TEXT("auto")));
    TestEqual(TEXT("Default weather"), Shipped.Weather, FString(TEXT("clear")));

    const FConfigValues Missing = ReadConfigFile(Dir / TEXT("does-not-exist.ini"));
    TestFalse(TEXT("Missing file yields empty config"), Missing.AnySelection());
    TestTrue(TEXT("Missing file has empty settings command"), Missing.SettingsCommand.IsEmpty());

    // User persistence round-trip.
    FMenuState Saved;
    SetPaint(Saved, 2);
    SetMapView(Saved, EMapView::TopDown);
    TestTrue(TEXT("User config writes"), WriteUserConfig(UserPath, Saved, TEXT("OpenTourSettings")));
    TestTrue(TEXT("User config exists"), IFileManager::Get().FileExists(*UserPath));
    const FConfigValues Reloaded = ReadConfigFile(UserPath);
    TestEqual(TEXT("Saved paint id"), Reloaded.Paint, FString(TEXT("obsidian-gold")));
    TestEqual(TEXT("Saved map view id"), Reloaded.MapView, FString(TEXT("topdown")));
    TestEqual(TEXT("Saved track id"), Reloaded.Track, FString(TEXT("silverstone-2024-gp")));
    TestEqual(TEXT("Saved settings command"), Reloaded.SettingsCommand, FString(TEXT("OpenTourSettings")));

    // Precedence: shipped defaults < user file < CLI overrides.
    FConfigValues Defaults;
    Defaults.Vehicle = TEXT("su7-ultra");
    Defaults.Paint = TEXT("space-silver-clean");
    Defaults.Track = TEXT("silverstone-2024-gp");
    Defaults.Variation = TEXT("gp-2024");
    Defaults.MapView = TEXT("topdown");
    Defaults.SettingsCommand = TEXT("DefaultSettingsCommand");
    FConfigValues User;
    User.Paint = TEXT("obsidian-gold");
    User.MapView = TEXT("cinematic");
    User.SettingsCommand = TEXT("UserSettingsCommand");
    FConfigValues Cli;
    Cli.Paint = TEXT("pearl-white-track");
    Cli.Track = TEXT("missing-track");
    Cli.Variation = TEXT("missing-variation");
    Cli.MapView = TEXT("orbit");
    FMenuState Resolved;
    FString SettingsCommand;
    ResolveConfig(Resolved, Defaults, User, Cli, &SettingsCommand);
    TestEqual(TEXT("Defaults apply"), GetVehicle(Resolved).Id, FString(TEXT("su7-ultra")));
    TestEqual(TEXT("User overrides defaults"), GetTrack(Resolved).Id, FString(TEXT("silverstone-2024-gp")));
    TestEqual(TEXT("CLI overrides user paint"), GetPaint(Resolved).Id, FString(TEXT("pearl-white-track")));
    TestTrue(TEXT("CLI overrides user map view"), Resolved.MapView == EMapView::Orbit);
    TestEqual(TEXT("Unknown track is ignored"), GetTrack(Resolved).Id, FString(TEXT("silverstone-2024-gp")));
    TestEqual(TEXT("Unknown variation keeps default"), GetVariation(Resolved).Id, FString(TEXT("gp-2024")));
    TestEqual(TEXT("User settings command wins"), SettingsCommand, FString(TEXT("UserSettingsCommand")));

    FConfigValues Bad;
    Bad.Vehicle = TEXT("not-a-car");
    Bad.Paint = TEXT("not-a-paint");
    Bad.MapView = TEXT("sideways");
    FMenuState Safe;
    ApplyConfig(Safe, Bad);
    TestEqual(TEXT("Bad vehicle stays default"), Safe.Vehicle, 0);
    TestEqual(TEXT("Bad paint stays default"), Safe.Paint, 0);
    TestTrue(TEXT("Bad map view stays default"), Safe.MapView == EMapView::Orbit);

    // Layer ordering: paint from an earlier layer survives if a later layer only sets map view.
    FConfigValues Later;
    Later.MapView = TEXT("topdown");
    ApplyConfig(Safe, Later);
    TestTrue(TEXT("Partial layer keeps other selections"), Safe.MapView == EMapView::TopDown && Safe.Paint == 0);

    // Case-insensitive matching.
    FConfigValues Upper;
    Upper.Paint = TEXT("SPACE-SILVER-CLEAN");
    Upper.MapView = TEXT("CINEMATIC");
    ApplyConfig(Safe, Upper);
    TestEqual(TEXT("Config ids are case-insensitive"), GetPaint(Safe).Id, FString(TEXT("space-silver-clean")));
    TestTrue(TEXT("Map view ids are case-insensitive"), Safe.MapView == EMapView::Cinematic);

    // Rosso Corsa persistence round-trip & case-insensitive config resolution.
    FMenuState RossoState;
    FConfigValues RossoCfg;
    RossoCfg.Vehicle = TEXT("su7-ultra");
    RossoCfg.Paint = TEXT("ROSSO-CORSA-CLEAN");
    ApplyConfig(RossoState, RossoCfg);
    TestEqual(TEXT("Rosso Corsa resolves case-insensitively"), GetPaint(RossoState).Id, FString(TEXT("rosso-corsa-clean")));
    TestTrue(TEXT("Rosso Corsa user config writes"), WriteUserConfig(UserPath, RossoState, TEXT("")));
    const FConfigValues RossoReloaded = ReadConfigFile(UserPath);
    TestEqual(TEXT("Rosso Corsa saved paint id"), RossoReloaded.Paint, FString(TEXT("rosso-corsa-clean")));
    FMenuState RossoRestored;
    ResolveConfig(RossoRestored, Defaults, RossoReloaded, FConfigValues());
    TestEqual(TEXT("Rosso Corsa restores from user config"), GetPaint(RossoRestored).Id, FString(TEXT("rosso-corsa-clean")));

    // GT3 selection persistence round-trip and registry alias resolution.
    FConfigValues Gt3Alias;
    Gt3Alias.Vehicle = TEXT("GT3");
    FMenuState Gt3State;
    SetPaint(Gt3State, 2);
    ApplyConfig(Gt3State, Gt3Alias);
    TestEqual(TEXT("GT3 alias selects huracan-gt3"), GetVehicle(Gt3State).Id, FString(TEXT("huracan-gt3")));
    TestEqual(TEXT("GT3 paint wraps to livery"), GetPaint(Gt3State).Id, FString(TEXT("iron-dames-83")));
    MovePaint(Gt3State, -1);
    TestEqual(TEXT("GT3 reverse wrap"), GetPaint(Gt3State).Id, FString(TEXT("nero-nemesis")));
    SetPaint(Gt3State, 4);
    TestTrue(TEXT("GT3 user config writes"), WriteUserConfig(UserPath, Gt3State, TEXT("")));
    const FConfigValues Gt3Reloaded = ReadConfigFile(UserPath);
    TestEqual(TEXT("GT3 saved vehicle id"), Gt3Reloaded.Vehicle, FString(TEXT("huracan-gt3")));
    FMenuState Gt3Restored;
    ApplyConfig(Gt3Restored, Gt3Reloaded);
    TestEqual(TEXT("GT3 paint reload"), GetPaint(Gt3Restored).Id, FString(TEXT("blu-cepheus")));
    MoveVehicle(Gt3Restored, -1);
    TestEqual(TEXT("Independent SU7 paint"), GetPaint(Gt3Restored).Id, FString(TEXT("obsidian-gold")));
    MoveVehicle(Gt3Restored, 1);
    TestEqual(TEXT("GT3 paint retained"), GetPaint(Gt3Restored).Id, FString(TEXT("blu-cepheus")));
    TestEqual(TEXT("GT3 restores from user config"), GetVehicle(Gt3Restored).Id, FString(TEXT("huracan-gt3")));

    // Monza GP CLI alias & INI persistence round-trip.
    {
        const FConfigValues CliMonza = CliConfigFrom(TEXT("-TourTrack=monza"));
        TestEqual(TEXT("CLI -TourTrack=monza parsed"), CliMonza.Track, FString(TEXT("monza")));
        FMenuState MonzaState;
        ApplyConfig(MonzaState, CliMonza);
        TestEqual(TEXT("CLI monza alias selects monza-gp"), GetTrack(MonzaState).Id, FString(TEXT("monza-gp")));
        TestEqual(TEXT("Monza CircuitId resolved"), GetTrack(MonzaState).CircuitId, TourTrackRegistry::ETourCircuitId::MonzaGP);
        TestTrue(TEXT("Monza user config writes"), WriteUserConfig(UserPath, MonzaState, TEXT("")));
        const FConfigValues MonzaReloaded = ReadConfigFile(UserPath);
        TestEqual(TEXT("Monza saved track id"), MonzaReloaded.Track, FString(TEXT("monza-gp")));
        FMenuState MonzaRestored;
        ResolveConfig(MonzaRestored, Defaults, MonzaReloaded, FConfigValues());
        TestEqual(TEXT("Monza restores from user config"), GetTrack(MonzaRestored).Id, FString(TEXT("monza-gp")));
    }

    // Spa selection persistence round-trip and -Track=Spa alias resolution.
    FMenuState SpaState;
    FConfigValues SpaAlias;
    SpaAlias.Track = TEXT("Spa");
    ApplyConfig(SpaState, SpaAlias);
    TestEqual(TEXT("Spa alias resolves to spa-francorchamps-gp"), GetTrack(SpaState).Id, FString(TEXT("spa-francorchamps-gp")));
    TestTrue(TEXT("Spa user config writes"), WriteUserConfig(UserPath, SpaState, TEXT("")));
    const FConfigValues SpaReloaded = ReadConfigFile(UserPath);
    TestEqual(TEXT("Spa saved track id"), SpaReloaded.Track, FString(TEXT("spa-francorchamps-gp")));
    FMenuState SpaRestored;
    ResolveConfig(SpaRestored, Defaults, SpaReloaded, FConfigValues());
    TestEqual(TEXT("Spa restores from user config"), GetTrack(SpaRestored).Id, FString(TEXT("spa-francorchamps-gp")));
    FConfigValues SilverCli;
    SilverCli.Track = TEXT("Silverstone");
    ResolveConfig(SpaRestored, Defaults, SpaReloaded, SilverCli);
    TestEqual(TEXT("CLI Silverstone overrides saved Spa"), GetTrack(SpaRestored).Id, FString(TEXT("silverstone-2024-gp")));

    // Suzuka selection persistence round-trip and -Track=Suzuka alias resolution.
    FMenuState SuzukaState;
    FConfigValues SuzukaAlias;
    SuzukaAlias.Track = TEXT("Suzuka");
    ApplyConfig(SuzukaState, SuzukaAlias);
    TestEqual(TEXT("Suzuka alias resolves to suzuka-gp"), GetTrack(SuzukaState).Id, FString(TEXT("suzuka-gp")));
    TestTrue(TEXT("Suzuka user config writes"), WriteUserConfig(UserPath, SuzukaState, TEXT("")));
    const FConfigValues SuzukaReloaded = ReadConfigFile(UserPath);
    TestEqual(TEXT("Suzuka saved track id"), SuzukaReloaded.Track, FString(TEXT("suzuka-gp")));
    FMenuState SuzukaRestored;
    ResolveConfig(SuzukaRestored, Defaults, SuzukaReloaded, FConfigValues());
    TestEqual(TEXT("Suzuka restores from user config"), GetTrack(SuzukaRestored).Id, FString(TEXT("suzuka-gp")));

    IFileManager::Get().DeleteDirectory(*Dir, false, true);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuMapTest, "UnrealTour.Menu.Map",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuMapTest::RunTest(const FString&)
{
    using namespace TourMenu;
    const TArray<FTrackEntry>& Tracks = TourMenu::Tracks();
    TestTrue(TEXT("Tracks available"), Tracks.Num() > 0);
    FTrackVisualData Visual;
    TestTrue(TEXT("Silverstone visual data"), BuildTrackVisualData(Tracks[0], Visual));
    TestTrue(TEXT("Sector fractions match HUD split bins"),
        FMath::IsNearlyEqual(Visual.SectorFractions[0], double(FTourTelemetry::SplitOne) / FTourTelemetry::Bins, 1e-9)
        && FMath::IsNearlyEqual(Visual.SectorFractions[1], double(FTourTelemetry::SplitTwo) / FTourTelemetry::Bins, 1e-9));
    TestTrue(TEXT("Display path centred on origin"),
        FMath::Abs(Visual.BoundsMin.X + Visual.BoundsMax.X) < 5. && FMath::Abs(Visual.BoundsMin.Y + Visual.BoundsMax.Y) < 5.);

    const FMapMesh Mesh = BuildTrackMapMesh(Visual);
    TestTrue(TEXT("Terrain and relief generated"), Mesh.Ground.Positions.Num() > 10000 && Mesh.Ground.Indices.Num() > 30000);
    TestTrue(TEXT("Road generated"), Mesh.Road.Positions.Num() > 10000 && Mesh.Road.Indices.Num() > 20000);
    TestTrue(TEXT("Kerbs generated"), Mesh.Kerbs.Positions.Num() > 500 && Mesh.Kerbs.Indices.Num() > 500);
    TestTrue(TEXT("Emissive lines and markers generated"), Mesh.Lines.Positions.Num() > 10000);
    TestTrue(TEXT("Start gantry generated"), Mesh.Accents.Positions.Num() > 50);
    TestTrue(TEXT("Total geometry budget"), Mesh.TriangleCount() > 40000 && Mesh.TriangleCount() < 250000);

    // Every vertex stream must be finite, normalised and indexed in range.
    auto Validate = [this](const TCHAR* Name, const FMeshSection& Section)
    {
        TestEqual(*FString::Printf(TEXT("%s normals count"), Name), Section.Normals.Num(), Section.Positions.Num());
        TestEqual(*FString::Printf(TEXT("%s colors count"), Name), Section.Colors.Num(), Section.Positions.Num());
        TestEqual(*FString::Printf(TEXT("%s tangents count"), Name), Section.Tangents.Num(), Section.Positions.Num());
        TestEqual(*FString::Printf(TEXT("%s indices multiple of three"), Name), Section.Indices.Num() % 3, 0);
        for (const FVector& P : Section.Positions)
            if (!Finite(P)) { AddError(FString::Printf(TEXT("%s has non-finite position"), Name)); return; }
        for (const FVector& N : Section.Normals)
            if (!Finite(N) || !N.IsNormalized()) { AddError(FString::Printf(TEXT("%s has invalid normal"), Name)); return; }
        for (const FLinearColor& C : Section.Colors)
            if (!Finite(C)) { AddError(FString::Printf(TEXT("%s has non-finite color"), Name)); return; }
        for (int32 Index : Section.Indices)
            if (!Section.Positions.IsValidIndex(Index)) { AddError(FString::Printf(TEXT("%s index out of range"), Name)); return; }
    };
    Validate(TEXT("Ground"), Mesh.Ground);
    Validate(TEXT("Road"), Mesh.Road);
    Validate(TEXT("Kerbs"), Mesh.Kerbs);
    Validate(TEXT("Lines"), Mesh.Lines);
    Validate(TEXT("Accents"), Mesh.Accents);

    TestTrue(TEXT("Fit width covers tile"), Mesh.FitWidth > Visual.BoundsMax.X - Visual.BoundsMin.X);
    TestTrue(TEXT("Fit height covers tile"), Mesh.FitHeight > Visual.BoundsMax.Y - Visual.BoundsMin.Y);
    TestTrue(TEXT("Elevation relief varies"), Mesh.MaxZ - Mesh.MinZ > 25.f);
    TestTrue(TEXT("Table sits below terrain"), Mesh.TableZ < Mesh.MinZ);
    TestTrue(TEXT("Pulse path sampled along lap"), Mesh.PulsePath.Num() > 300);
    TestTrue(TEXT("Pulse path is closed"), Mesh.PulsePath[0].Equals(Mesh.PulsePath.Last(), 0.01));
    TestTrue(TEXT("Pulse arc is monotonic"), Mesh.PulseArc.Last() > 5000.f);
    for (int32 I = 1; I < Mesh.PulseArc.Num(); ++I)
        TestTrue(TEXT("Pulse arc increases"), Mesh.PulseArc[I] >= Mesh.PulseArc[I - 1]);
    TestTrue(TEXT("Pulse length visible"), Mesh.PulseLength > 200.f && Mesh.PulseLength < 800.f);

    // Deterministic rebuild.
    const FMapMesh Again = BuildTrackMapMesh(Visual);
    TestEqual(TEXT("Deterministic ground"), Again.Ground.Positions.Num(), Mesh.Ground.Positions.Num());
    TestEqual(TEXT("Deterministic road"), Again.Road.Indices.Num(), Mesh.Road.Indices.Num());
    TestEqual(TEXT("Deterministic lines"), Again.Lines.Positions.Num(), Mesh.Lines.Positions.Num());
    TestTrue(TEXT("Deterministic bounds"), Again.Ground.Positions[0].Equals(Mesh.Ground.Positions[0], 0.001));

    // Renderer accepts a different track layout supplied as data.
    FTrackVisualData Fixture;
    Fixture.TrackId = TEXT("fixture-oval");
    const int32 Samples = 180;
    for (int32 I = 0; I < Samples; ++I)
    {
        const double A = 2. * UE_DOUBLE_PI * I / Samples;
        Fixture.Points.Add(FVector2D(FMath::Cos(A) * 900., FMath::Sin(A) * 520.));
        Fixture.HalfWidths.Add(18.);
        Fixture.RealHalfWidthM.Add(8.);
    }
    Fixture.Length = 2. * UE_DOUBLE_PI * FMath::Sqrt((900. * 900. + 520. * 520.) * 0.5);
    Fixture.RealLengthM = Fixture.Length;
    Fixture.BoundsMin = FVector2D(-900., -520.);
    Fixture.BoundsMax = FVector2D(900., 520.);
    FTrackBendVisual Bend;
    Bend.Label = TEXT("Test Bend");
    Bend.StartIndex = 10; Bend.ApexIndex = 45; Bend.EndIndex = 80;
    Bend.bRight = true;
    Fixture.Bends.Add(Bend);
    const FMapMesh FixtureMesh = BuildTrackMapMesh(Fixture);
    TestTrue(TEXT("Fixture track builds"), FixtureMesh.TriangleCount() > 5000);
    TestFalse(TEXT("Fixture differs from Silverstone"), FixtureMesh.FitWidth == Mesh.FitWidth && FixtureMesh.FitHeight == Mesh.FitHeight);
    TestTrue(TEXT("Fixture bounds follow its data"), FMath::IsNearlyEqual(FixtureMesh.FitWidth, 900. * 2. + 340., 1.));

    // Facing helper orients front faces with the requested outward direction.
    FMeshSection Facing;
    const int32 A = Facing.AddVertex(FVector(0, 0, 0), FVector::UpVector, FLinearColor::White);
    const int32 B = Facing.AddVertex(FVector(0, 100, 0), FVector::UpVector, FLinearColor::White);
    const int32 C = Facing.AddVertex(FVector(100, 100, 0), FVector::UpVector, FLinearColor::White);
    const int32 D = Facing.AddVertex(FVector(100, 0, 0), FVector::UpVector, FLinearColor::White);
    Facing.QuadFacing(A, B, C, D, FVector::UpVector);
    const FVector Front = (Facing.Positions[Facing.Indices[2]] - Facing.Positions[Facing.Indices[0]])
        ^ (Facing.Positions[Facing.Indices[1]] - Facing.Positions[Facing.Indices[0]]);
    TestTrue(TEXT("QuadFacing points up"), Front.Z > 0.);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPauseMenuModelTest, "UnrealTour.Menu.PauseMenuModel",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourPauseMenuModelTest::RunTest(const FString&)
{
    using namespace TourPauseMenu;

    // 1. Exact vertical option ordering and hitbox name round-trip (5 rows: Item 209).
    TestEqual(TEXT("5 pause menu options"), OptionCount, 5);
    TestEqual(TEXT("Option 0 is RESUME"), FString(OptionLabel(EOption::Resume)), FString(TEXT("RESUME")));
    TestEqual(TEXT("Option 1 is RESTART RACE"), FString(OptionLabel(EOption::Restart)), FString(TEXT("RESTART RACE")));
    TestEqual(TEXT("Option 2 is SETTINGS"), FString(OptionLabel(EOption::Settings)), FString(TEXT("SETTINGS")));
    TestEqual(TEXT("Option 3 is RETURN TO MENU"), FString(OptionLabel(EOption::ReturnToMenu)), FString(TEXT("RETURN TO MENU")));
    TestEqual(TEXT("Option 4 is EXIT GAME"), FString(OptionLabel(EOption::ExitGame)), FString(TEXT("EXIT GAME")));
    for (int32 I = 0; I < OptionCount; ++I)
    {
        EOption Parsed = EOption::Count;
        TestTrue(*FString::Printf(TEXT("Option %d hitbox name round-trips"), I),
            ParseOptionHitBoxName(OptionHitBoxName(EOption(I)), Parsed) && Parsed == EOption(I));
    }
    EOption InvalidParsed = EOption::Count;
    TestFalse(TEXT("Unknown hitbox name rejected"), ParseOptionHitBoxName(FName(TEXT("MenuStart")), InvalidParsed));

    // 2. State machine navigation, wrap-around, and reset semantics.
    FState State;
    TestFalse(TEXT("Closed by default"), State.bOpen);
    State.Open(42);
    TestTrue(TEXT("Open sets bOpen and defaults focus to Resume"),
        State.bOpen && !State.bOpenedSettingsFromPause && State.SelectedOption() == EOption::Resume && State.OpenedFrame == 42);
    State.MoveSelection(1);
    TestEqual(TEXT("Down -> Restart"), State.SelectedOption(), EOption::Restart);
    State.MoveSelection(1);
    TestEqual(TEXT("Down -> Settings"), State.SelectedOption(), EOption::Settings);
    State.MoveSelection(1);
    TestEqual(TEXT("Down -> ReturnToMenu"), State.SelectedOption(), EOption::ReturnToMenu);
    State.MoveSelection(1);
    TestEqual(TEXT("Down -> ExitGame"), State.SelectedOption(), EOption::ExitGame);
    State.MoveSelection(1);
    TestEqual(TEXT("Down wraps to Resume"), State.SelectedOption(), EOption::Resume);
    State.MoveSelection(-1);
    TestEqual(TEXT("Up wraps to ExitGame"), State.SelectedOption(), EOption::ExitGame);
    State.SetSelection(99);
    TestEqual(TEXT("Out-of-range SetSelection ignored"), State.SelectedOption(), EOption::ExitGame);
    State.Close();
    TestTrue(TEXT("Close resets open and selection"),
        !State.bOpen && State.SelectedOption() == EOption::Resume && State.HoveredIndex == INDEX_NONE);

    // 3. Layout geometry, centering, zero overlap, hit-testing, and 1080p/4K physical scaling.
    const FTourHudRect CardD = ComputeCardRectDesign();
    const FTourHudRect CardS = ComputeCardRectSlate();
    TestTrue(TEXT("Card width in compact 360-400 logical px range"), CardD.W >= 360.f && CardD.W <= 400.f);
    TestTrue(TEXT("Card horizontally centered at 1080p"),
        FMath::IsNearlyEqual(CardD.X + CardD.W * 0.5f, TourHudLayout::DesignRefW * 0.5f, 0.01f));
    TestTrue(TEXT("Card vertically centered at 1080p"),
        FMath::IsNearlyEqual(CardD.Y + CardD.H * 0.5f, TourHudLayout::DesignRefH * 0.5f, 0.01f));
    TestTrue(TEXT("Slate card matches DesignToSlate scale"),
        FMath::IsNearlyEqual(CardS.W, CardD.W * TourHudLayout::DesignToSlate, 0.01f) &&
        FMath::IsNearlyEqual(CardS.H, CardD.H * TourHudLayout::DesignToSlate, 0.01f));

    FTourHudRect PrevRow{};
    for (int32 I = 0; I < OptionCount; ++I)
    {
        const FTourHudRect RowD = ComputeRowRectDesign(I);
        const FTourHudRect RowS = ComputeRowRectSlate(I);
        TestTrue(*FString::Printf(TEXT("Row %d strictly inside card"), I),
            RowD.bVisible && RowD.X > CardD.X && RowD.X + RowD.W < CardD.X + CardD.W &&
            RowD.Y > CardD.Y + HeaderDesignH && RowD.Y + RowD.H < CardD.Y + FooterDividerOffsetY);
        if (I > 0)
        {
            TestTrue(*FString::Printf(TEXT("Row %d strictly below row %d"), I, I - 1),
                RowD.Y >= PrevRow.Y + PrevRow.H + 1.f);
        }
        PrevRow = RowD;
        TestEqual(*FString::Printf(TEXT("HitTest hits row %d center"), I),
            HitTestOptionSlate(RowS.X + RowS.W * 0.5f, RowS.Y + RowS.H * 0.5f), I);
    }
    TestEqual(TEXT("HitTest outside card returns INDEX_NONE"), HitTestOptionSlate(10.f, 10.f), INDEX_NONE);
    TestEqual(TEXT("HitTest in card header returns INDEX_NONE"),
        HitTestOptionSlate(CardS.X + CardS.W * 0.5f, CardS.Y + 10.f), INDEX_NONE);

    // Physical pixel scaling verification at 1080p & 4K.
    for (const float Scale : {1.0f, 2.0f})
    {
        const float ResW = TourHudLayout::DesignRefW * Scale;
        const float ResH = TourHudLayout::DesignRefH * Scale;
        const float SlateScale = FMath::Min(ResW / TourHudLayout::SafeFrameW, ResH / TourHudLayout::SafeFrameH);
        const float PhysW = CardS.W * SlateScale;
        const float PhysH = CardS.H * SlateScale;
        TestTrue(*FString::Printf(TEXT("Card scales cleanly at %.0fx"), Scale),
            FMath::IsNearlyEqual(PhysW, CardD.W * Scale, 0.5f) &&
            FMath::IsNearlyEqual(PhysH, CardD.H * Scale, 0.5f));
    }

    // 4. Track Recovery Eligibility Gate & AI-avoiding spot selector (Item 209).
    {
        using namespace TourTrackRecovery;

        // Clean asphalt moving & slow/braking MUST NOT trigger.
        FEligibilityInput OnAsphalt;
        OnAsphalt.CenterBeyondCm = -300.0;
        OnAsphalt.CenterSurfaceKind = int32(TourTire::ESurface::DryAsphalt);
        OnAsphalt.SpeedMps = 45.0;
        OnAsphalt.HeadingErrorDeg = 5.0;
        TestFalse(TEXT("Fast driving on asphalt is NOT recovery-eligible"), EvaluateEligibility(OnAsphalt).bEligible);

        FEligibilityInput SlowBrakingAsphalt = OnAsphalt;
        SlowBrakingAsphalt.SpeedMps = 0.4;
        SlowBrakingAsphalt.HeadingErrorDeg = 12.0;
        TestFalse(TEXT("Slow braking cleanly on asphalt is NOT recovery-eligible"), EvaluateEligibility(SlowBrakingAsphalt).bEligible);

        // Legal kerb inside track limits MUST NOT trigger.
        FEligibilityInput OnKerb;
        OnKerb.CenterBeyondCm = 45.0;
        OnKerb.CenterSurfaceKind = int32(TourTire::ESurface::Kerb);
        OnKerb.GrassOrGravelWheelCount = 0;
        OnKerb.bAnyDrivenWheelGrassOrGravel = false;
        OnKerb.SpeedMps = 35.0;
        TestFalse(TEXT("Riding legal painted kerb is NOT recovery-eligible"), EvaluateEligibility(OnKerb).bEligible);

        // Center off-track onto grass / gravel / runoff triggers.
        FEligibilityInput OffTrackGrass = OnAsphalt;
        OffTrackGrass.CenterBeyondCm = 250.0;
        OffTrackGrass.CenterSurfaceKind = int32(TourTire::ESurface::Grass);
        const FEligibilityResult GrassRes = EvaluateEligibility(OffTrackGrass);
        TestTrue(TEXT("Center off-track on grass IS recovery-eligible"),
            GrassRes.bEligible && GrassRes.Reason == EReason::OffTrackCenter);

        FEligibilityInput OffTrackGravel = OnAsphalt;
        OffTrackGravel.CenterBeyondCm = 420.0;
        OffTrackGravel.CenterSurfaceKind = int32(TourTire::ESurface::Gravel);
        TestTrue(TEXT("Center off-track in gravel trap IS recovery-eligible"), EvaluateEligibility(OffTrackGravel).bEligible);

        // Driven wheels / majority wheels on Grass or Gravel triggers even if center barely inside.
        FEligibilityInput RearGravel = OnAsphalt;
        RearGravel.GrassOrGravelWheelCount = 2;
        RearGravel.bAnyDrivenWheelGrassOrGravel = true;
        const FEligibilityResult WheelRes = EvaluateEligibility(RearGravel);
        TestTrue(TEXT("Wheels on grass/gravel ARE recovery-eligible"),
            WheelRes.bEligible && WheelRes.Reason == EReason::OffTrackWheels);

        // Overturned / rolled triggers even on asphalt.
        FEligibilityInput Rolled = OnAsphalt;
        Rolled.ActorUpZ = 0.20;
        const FEligibilityResult RollRes = EvaluateEligibility(Rolled);
        TestTrue(TEXT("Overturned car (Up.Z < 0.55) IS recovery-eligible"),
            RollRes.bEligible && RollRes.Reason == EReason::Overturned);

        // Stuck against barrier: near-zero speed + high heading misalignment OR pinned against wall.
        FEligibilityInput StuckHeading = OnAsphalt;
        StuckHeading.SpeedMps = 0.3;
        StuckHeading.HeadingErrorDeg = 92.0;
        const FEligibilityResult StuckRes = EvaluateEligibility(StuckHeading);
        TestTrue(TEXT("Stopped with >75 deg heading error IS recovery-eligible"),
            StuckRes.bEligible && StuckRes.Reason == EReason::StuckBarrier);

        // AI-avoiding spot selector: solo picks exact centerline (S, 0), occupied nudges cleanly.
        TArray<FCarTrackSpot> NoAi;
        const FCarTrackSpot SoloSpot = SelectSafeRecoverySpot(42000.0, 589100.0, 750.0, NoAi);
        TestTrue(TEXT("Solo recovery targets exact centerline at current S"),
            FMath::IsNearlyEqual(SoloSpot.StationCm, 42000.0, 0.01) && FMath::IsNearlyZero(SoloSpot.LateralCm, 0.01));

        TArray<FCarTrackSpot> CenterOccupied;
        CenterOccupied.Add(FCarTrackSpot{42000.0, 0.0});
        const FCarTrackSpot NudgedLat = SelectSafeRecoverySpot(42000.0, 589100.0, 750.0, CenterOccupied);
        TestTrue(TEXT("Occupied centerline nudges laterally safely inside asphalt"),
            FMath::Abs(NudgedLat.LateralCm) >= 340.0 && FMath::Abs(NudgedLat.LateralCm) < 750.0 - 200.0);

        TArray<FCarTrackSpot> FullRowBlocked;
        FullRowBlocked.Add(FCarTrackSpot{42000.0, 0.0});
        FullRowBlocked.Add(FCarTrackSpot{42000.0, 340.0});
        FullRowBlocked.Add(FCarTrackSpot{42000.0, -340.0});
        const FCarTrackSpot NudgedBack = SelectSafeRecoverySpot(42000.0, 589100.0, 750.0, FullRowBlocked);
        TestTrue(TEXT("Fully blocked row nudges longitudinally behind current S"),
            FMath::Abs(NudgedBack.StationCm - 42000.0) >= 750.0);
    }

    // 5. Simplified Chinese Pause Menu localization & live hot-swap integrity (Item 213).
    {
        struct FScopedLangGuard
        {
            ETourLanguage Saved;
            ETourInputDevice SavedDevice;
            FScopedLangGuard()
                : Saved(TourLoc::GetLanguage())
                , SavedDevice(TourInput::GetActiveDevice())
            {
            }
            ~FScopedLangGuard()
            {
                TourLoc::SetLanguage(Saved);
                TourInput::SetActiveDevice(SavedDevice);
            }
        } LangGuard;

        auto MatchesUtf16 = [](const FString& Str, std::initializer_list<uint16> Expected) -> bool
        {
            if (Str.Len() != int32(Expected.size())) return false;
            int32 Idx = 0;
            for (uint16 Cp : Expected)
            {
                if (static_cast<uint16>(Str[Idx++]) != Cp) return false;
            }
            return true;
        };

        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN Pause Header"), FString(HeaderLabel()), FString(TEXT("PAUSED")));
        TestEqual(TEXT("EN Pause Qualifying badge"), FString(ModeBadgeLabel(TourMenu::ERaceMode::Qualifying)), FString(TEXT("QUALI")));
        TestEqual(TEXT("EN Pause Race badge"), FString(ModeBadgeLabel(TourMenu::ERaceMode::Race)), FString(TEXT("RACE")));
        TestEqual(TEXT("EN Pause Spectate badge"), FString(ModeBadgeLabel(TourMenu::ERaceMode::Spectate)), FString(TEXT("SPECTATE")));

        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestTrue(TEXT("ZH Pause Header is 已暂停"),
            MatchesUtf16(HeaderLabel(), {0x5DF2, 0x6682, 0x505C}));
        TestTrue(TEXT("ZH Option 0 is 继续游戏"),
            MatchesUtf16(OptionLabel(EOption::Resume), {0x7EE7, 0x7EED, 0x6E38, 0x620F}));
        TestTrue(TEXT("ZH Option 1 is 重新开始"),
            MatchesUtf16(OptionLabel(EOption::Restart), {0x91CD, 0x65B0, 0x5F00, 0x59CB}));
        TestTrue(TEXT("ZH Option 2 is 设置"),
            MatchesUtf16(OptionLabel(EOption::Settings), {0x8BBE, 0x7F6E}));
        TestTrue(TEXT("ZH Option 3 is 返回菜单"),
            MatchesUtf16(OptionLabel(EOption::ReturnToMenu), {0x8FD4, 0x56DE, 0x83DC, 0x5355}));
        TestTrue(TEXT("ZH Option 4 is 退出游戏"),
            MatchesUtf16(OptionLabel(EOption::ExitGame), {0x9000, 0x51FA, 0x6E38, 0x620F}));
        TestTrue(TEXT("ZH Mode badge Qualifying is 排位赛"),
            MatchesUtf16(ModeBadgeLabel(TourMenu::ERaceMode::Qualifying), {0x6392, 0x4F4D, 0x8D5B}));
        TestTrue(TEXT("ZH Mode badge Race is 正赛"),
            MatchesUtf16(ModeBadgeLabel(TourMenu::ERaceMode::Race), {0x6B63, 0x8D5B}));
        TestTrue(TEXT("ZH Mode badge Spectate is 观战"),
            MatchesUtf16(ModeBadgeLabel(TourMenu::ERaceMode::Spectate), {0x89C2, 0x6218}));
        TourInput::SetActiveDevice(ETourInputDevice::KeyboardMouse);
        TestTrue(TEXT("ZH KBM Footer hint shows ONLY ESC/ENTER with 继续 & 确认"),
            FString(FooterHintLabel()).Contains(TEXT("ESC")) &&
            FString(FooterHintLabel()).Contains(TEXT("ENTER")) &&
            !FString(FooterHintLabel()).Contains(TEXT("ESC / B")) &&
            FString(FooterHintLabel()).Contains(TEXT("\u7EE7\u7EED")) &&
            FString(FooterHintLabel()).Contains(TEXT("\u786E\u8BA4")));
        TourInput::SetActiveDevice(ETourInputDevice::Gamepad);
        TestTrue(TEXT("ZH Gamepad Footer hint shows ONLY B/A with 继续 & 确认"),
            FString(FooterHintLabel()).Contains(TEXT("B  ")) &&
            FString(FooterHintLabel()).Contains(TEXT("A  ")) &&
            !FString(FooterHintLabel()).Contains(TEXT("ESC")) &&
            !FString(FooterHintLabel()).Contains(TEXT("ENTER")) &&
            FString(FooterHintLabel()).Contains(TEXT("\u7EE7\u7EED")) &&
            FString(FooterHintLabel()).Contains(TEXT("\u786E\u8BA4")));

        const TourVehicleRegistry::FVehicleEntry& Porsche = TourVehicleRegistry::ByKind(ETourVehicleId::Porsche992Gt3R);
        const TourVehicleRegistry::FVehicleEntry& Su7 = TourVehicleRegistry::ByKind(ETourVehicleId::Su7Ultra);
        const FString SpaSub = FormatSubtitle(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, Porsche);
        const FString SilverSub = FormatSubtitle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Su7);
        const FString SuzukaSub = FormatSubtitle(TourTrackRegistry::ETourCircuitId::SuzukaGP, Porsche);
        TestTrue(TEXT("ZH Spa + Porsche subtitle preserves Porsche 911 GT3 R and uses 斯帕赛道"),
            SpaSub.Contains(TEXT("Porsche 911 GT3 R")) && SpaSub.Contains(TEXT("\u65AF\u5E15\u8D5B\u9053")));
        TestTrue(TEXT("ZH Silverstone + SU7 subtitle preserves SU7 Ultra and uses 银石 GP"),
            SilverSub.Contains(TEXT("SU7 Ultra")) && SilverSub.Contains(TEXT("\u94F6\u77F3 GP")));
        TestTrue(TEXT("ZH Suzuka + Porsche subtitle preserves Porsche 911 GT3 R and uses 铃鹿赛道"),
            SuzukaSub.Contains(TEXT("Porsche 911 GT3 R")) && SuzukaSub.Contains(TEXT("\u94C3\u9E7F\u8D5B\u9053")));

        // Hot-swap back to English restores Pause Menu immediately.
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("Restored EN Pause Header"), FString(HeaderLabel()), FString(TEXT("PAUSED")));
        TestEqual(TEXT("Restored EN Option 0"), FString(OptionLabel(EOption::Resume)), FString(TEXT("RESUME")));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRaceResultsModelTest, "UnrealTour.Menu.RaceResultsModel",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourRaceResultsModelTest::RunTest(const FString&)
{
    using namespace TourRaceResults;

    struct FScopedRestore
    {
        ETourLanguage SavedLang;
        ETourInputDevice SavedDev;
        FScopedRestore() : SavedLang(TourLoc::GetLanguage()), SavedDev(TourInput::GetActiveDevice()) {}
        ~FScopedRestore()
        {
            TourLoc::SetLanguage(SavedLang);
            TourInput::SetActiveDevice(SavedDev);
        }
    } Guard;

    // 1. Card geometry, centering, strict zero-overlap column bands, and 1080p/4K physical scaling.
    const FTourHudRect CardD = ComputeCardRectDesign();
    const FTourHudRect CardS = ComputeCardRectSlate();
    TestTrue(TEXT("Card matches RFC 1040x688 at (440, 196)"),
        FMath::IsNearlyEqual(CardD.X, 440.f) && FMath::IsNearlyEqual(CardD.Y, 196.f) &&
        FMath::IsNearlyEqual(CardD.W, 1040.f) && FMath::IsNearlyEqual(CardD.H, 688.f));
    TestTrue(TEXT("Card horizontally centered at 1080p"),
        FMath::IsNearlyEqual(CardD.X + CardD.W * 0.5f, TourHudLayout::DesignRefW * 0.5f, 0.01f));
    TestTrue(TEXT("Card vertically centered at 1080p"),
        FMath::IsNearlyEqual(CardD.Y + CardD.H * 0.5f, TourHudLayout::DesignRefH * 0.5f, 0.01f));
    TestTrue(TEXT("Card internal bands sum to exact CardDesignH"),
        FMath::IsNearlyEqual(HeaderDesignH + ColHeaderDesignH + TableDesignH + ActionsDesignH + FooterDesignH, CardDesignH, 0.01f));

    // Strictly ordered, non-overlapping columns inside CardDesignX .. CardDesignX + CardDesignW.
    TestTrue(TEXT("POS column inside card and left of DRIVER"), ColPosX > CardDesignX && ColPosX + ColPosW < ColDriverX);
    TestTrue(TEXT("DRIVER column left of TIME/GAP"), ColDriverX + ColDriverW < ColTimeX);
    TestTrue(TEXT("TIME/GAP column left of PENALTY"), ColTimeX + ColTimeW < ColPenaltyX);
    TestTrue(TEXT("PENALTY column left of BEST LAP"), ColPenaltyX + ColPenaltyW < ColBestLapX);
    TestTrue(TEXT("BEST LAP column strictly inside card right edge"), ColBestLapX + ColBestLapW < CardDesignX + CardDesignW);

    // 8 classification rows fit strictly inside Table band without overlap.
    FTourHudRect PrevRow{};
    for (int32 I = 0; I < MaxVisibleRows; ++I)
    {
        const FTourHudRect R = ComputeRowRectDesign(I);
        TestTrue(*FString::Printf(TEXT("Row %d strictly inside table band"), I),
            R.bVisible && R.Y >= TableDesignY && R.Y + R.H <= ActionsDesignY + 0.01f);
        if (I > 0)
        {
            TestTrue(*FString::Printf(TEXT("Row %d does not overlap row %d"), I, I - 1),
                R.Y >= PrevRow.Y + PrevRow.H - 0.01f);
        }
        PrevRow = R;
    }

    // 2 primary action buttons are symmetric, non-overlapping, inside Actions band, and hit-test accurately.
    const FTourHudRect Btn0D = ComputeButtonRectDesign(EButton::RaceAgain);
    const FTourHudRect Btn1D = ComputeButtonRectDesign(EButton::ReturnToMenu);
    const FTourHudRect Btn0S = ComputeButtonRectSlate(EButton::RaceAgain);
    const FTourHudRect Btn1S = ComputeButtonRectSlate(EButton::ReturnToMenu);
    TestTrue(TEXT("RaceAgain button strictly inside Actions band"),
        Btn0D.bVisible && Btn0D.X > CardDesignX && Btn0D.Y > ActionsDesignY && Btn0D.Y + Btn0D.H < FooterDesignY);
    TestTrue(TEXT("ReturnToMenu button strictly inside Actions band and right of RaceAgain"),
        Btn1D.bVisible && Btn1D.X >= Btn0D.X + Btn0D.W + 20.f && Btn1D.X + Btn1D.W < CardDesignX + CardDesignW &&
        Btn1D.Y > ActionsDesignY && Btn1D.Y + Btn1D.H < FooterDesignY);
    TestTrue(TEXT("Two action buttons are horizontally centered around 960 px"),
        FMath::IsNearlyEqual((Btn0D.X + (Btn1D.X + Btn1D.W)) * 0.5f, TourHudLayout::DesignRefW * 0.5f, 0.01f));

    TestEqual(TEXT("HitTestButtonSlate hits RaceAgain center"),
        HitTestButtonSlate(Btn0S.X + Btn0S.W * 0.5f, Btn0S.Y + Btn0S.H * 0.5f), int32(EButton::RaceAgain));
    TestEqual(TEXT("HitTestButtonSlate hits ReturnToMenu center"),
        HitTestButtonSlate(Btn1S.X + Btn1S.W * 0.5f, Btn1S.Y + Btn1S.H * 0.5f), int32(EButton::ReturnToMenu));
    TestEqual(TEXT("HitTestButtonSlate gap between buttons returns INDEX_NONE"),
        HitTestButtonSlate((Btn0S.X + Btn0S.W + Btn1S.X) * 0.5f, Btn0S.Y + Btn0S.H * 0.5f), INDEX_NONE);
    TestEqual(TEXT("HitTestButtonSlate outside card returns INDEX_NONE"),
        HitTestButtonSlate(12.f, 12.f), INDEX_NONE);

    // Hitbox name round-trip and wrap-around navigation.
    for (int32 I = 0; I < ButtonCount; ++I)
    {
        EButton Parsed = EButton::Count;
        TestTrue(*FString::Printf(TEXT("Button %d hitbox name round-trips"), I),
            ParseButtonHitBoxName(ButtonHitBoxName(EButton(I)), Parsed) && Parsed == EButton(I));
    }
    EButton InvalidBtn = EButton::Count;
    TestFalse(TEXT("Unknown hitbox rejected"), ParseButtonHitBoxName(FName(TEXT("PauseResume")), InvalidBtn));
    TestEqual(TEXT("Left wrap 0 -> 1"), TourMenu::WrapIndex(0 - 1, ButtonCount), 1);
    TestEqual(TEXT("Right wrap 1 -> 0"), TourMenu::WrapIndex(1 + 1, ButtonCount), 0);

    // Physical pixel scaling verification at 1080p (1x) and 4K (2x).
    for (const float Scale : {1.0f, 2.0f})
    {
        const float ResW = TourHudLayout::DesignRefW * Scale;
        const float ResH = TourHudLayout::DesignRefH * Scale;
        const float SlateScale = FMath::Min(ResW / TourHudLayout::SafeFrameW, ResH / TourHudLayout::SafeFrameH);
        TestTrue(*FString::Printf(TEXT("Results card scales cleanly at %.0fx"), Scale),
            FMath::IsNearlyEqual(CardS.W * SlateScale, CardD.W * Scale, 0.5f) &&
            FMath::IsNearlyEqual(CardS.H * SlateScale, CardD.H * Scale, 0.5f));
    }

    // 2. Preview fixture classification, penalty re-sorting, Fastest Lap, and vehicle tags.
    const TArray<TourRace::FCarRaceResult> Fixture = BuildPreviewFixtureResults();
    TestEqual(TEXT("Preview fixture has 8 classified cars"), Fixture.Num(), 8);
    if (Fixture.Num() == 8)
    {
        TestEqual(TEXT("P1 is #27 H. Sato"), Fixture[0].Identity.DisplayName, FString(TEXT("#27 H. Sato")));
        TestTrue(TEXT("P1 holds overall Fastest Clean Lap"), Fixture[0].bHasFastestLap);
        TestEqual(TEXT("P1 vehicle short tag is 992"), Fixture[0].HudShortTag, FString(TEXT("992")));
        TestTrue(TEXT("P2 is Player (clean race, promoted ahead of +3.0s penalized #83 L. Conti)"),
            Fixture[1].bIsPlayer && Fixture[1].FinalPosition == 2 && Fixture[1].bCleanRace && Fixture[1].TotalPenaltyS <= 0.01);
        TestEqual(TEXT("P3 is penalized #83 L. Conti (+3.0s)"), Fixture[2].Identity.DisplayName, FString(TEXT("#83 L. Conti")));
        TestTrue(TEXT("P3 carries +3.0s penalty"), FMath::IsNearlyEqual(Fixture[2].TotalPenaltyS, 3.0, 0.01));
        TestEqual(TEXT("P5 is SU7 Ultra #99 D. Vance"), Fixture[4].HudShortTag, FString(TEXT("SU7")));
        TestEqual(TEXT("P7 carries +5.0s penalty"), FormatPenalty(Fixture[6].TotalPenaltyS), FString(TEXT("+5.0s")));
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN Results P1 driver name"), FormatDriverDisplayName(Fixture[0]), FString(TEXT("#27 H. Sato")));
        TestEqual(TEXT("EN Results P3 driver name"), FormatDriverDisplayName(Fixture[2]), FString(TEXT("#83 L. Conti")));
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("ZH Results P1 driver name"), FormatDriverDisplayName(Fixture[0]), FString(TEXT("#27 \u4F50\u85E4")));
        TestEqual(TEXT("ZH Results P2 player name"), FormatDriverDisplayName(Fixture[1]), FString(TEXT("\u73A9\u5BB6\uFF08\u4F60\uFF09")));
        TestEqual(TEXT("ZH Results P3 driver name"), FormatDriverDisplayName(Fixture[2]), FString(TEXT("#83 \u5B54\u8482")));
    }

    // 3. EN + zh-CN formatting parity.
    const TourVehicleRegistry::FVehicleEntry& Huracan = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
    TourLoc::SetLanguage(ETourLanguage::English);
    TestEqual(TEXT("EN P1 Victory headline"), FormatHeadline(false, 1), FString(TEXT("P1  \u00B7  VICTORY")));
    TestEqual(TEXT("EN P2 Podium headline"), FormatHeadline(false, 2), FString(TEXT("P2  \u00B7  PODIUM")));
    TestEqual(TEXT("EN P5 Finished headline"), FormatHeadline(false, 5), FString(TEXT("P5  \u00B7  FINISHED")));
    TestEqual(TEXT("EN Spectate headline"), FormatHeadline(true, 1), FString(TEXT("RACE COMPLETE")));
    TestTrue(TEXT("EN Subtitle includes SILVERSTONE GP & 3 LAPS"),
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, 3, Huracan, false).Contains(TEXT("SILVERSTONE GP")) &&
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, 3, Huracan, false).Contains(TEXT("3 LAPS")));
    TestTrue(TEXT("EN Suzuka Subtitle includes SUZUKA CIRCUIT & 2 LAPS"),
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SuzukaGP, 2, Huracan, false).Contains(TEXT("SUZUKA CIRCUIT")) &&
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SuzukaGP, 2, Huracan, false).Contains(TEXT("2 LAPS")));
    TestTrue(TEXT("EN Singular 1 LAP"),
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, 1, Huracan, false).Contains(TEXT("1 LAP")));
    TestEqual(TEXT("EN Button RaceAgain"), FString(ButtonLabel(EButton::RaceAgain)), FString(TEXT("RACE AGAIN")));
    TestEqual(TEXT("EN Button ReturnToMenu"), FString(ButtonLabel(EButton::ReturnToMenu)), FString(TEXT("RETURN TO MENU")));
    TestEqual(TEXT("Total time format"), FormatTotalTime(374.283), FString(TEXT("6:14.283")));
    TestEqual(TEXT("Penalty format +3.0s"), FormatPenalty(3.0), FString(TEXT("+3.0s")));
    TestEqual(TEXT("Clean penalty format em-dash"), FormatPenalty(0.0), FString(TEXT("\u2014")));
    TestEqual(TEXT("Best lap format"), FormatBestLap(122.418), FString(TEXT("2:02.418")));

    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH P1 Victory headline"), FormatHeadline(false, 1), FString(TEXT("\u7B2C 1 \u540D  \u00B7  \u593A\u51A0")));
    TestEqual(TEXT("ZH P2 Podium headline"), FormatHeadline(false, 2), FString(TEXT("\u7B2C 2 \u540D  \u00B7  \u9886\u5956\u53F0")));
    TestEqual(TEXT("ZH P5 Finished headline"), FormatHeadline(false, 5), FString(TEXT("\u7B2C 5 \u540D  \u00B7  \u5B8C\u8D5B")));
    TestEqual(TEXT("ZH Spectate headline"), FormatHeadline(true, 1), FString(TEXT("\u6BD4\u8D5B\u7ED3\u675F")));
    TestEqual(TEXT("ZH Button RaceAgain"), FString(ButtonLabel(EButton::RaceAgain)), FString(TEXT("\u518D\u6765\u4E00\u5C40")));
    TestEqual(TEXT("ZH Button ReturnToMenu"), FString(ButtonLabel(EButton::ReturnToMenu)), FString(TEXT("\u8FD4\u56DE\u83DC\u5355")));
    TestTrue(TEXT("ZH Subtitle includes 银石 GP and 3 圈"),
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, 3, Huracan, false).Contains(TEXT("\u94F6\u77F3 GP")) &&
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, 3, Huracan, false).Contains(TEXT("3 \u5708")));
    TestTrue(TEXT("ZH Suzuka Subtitle includes 铃鹿赛道 and 2 圈"),
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SuzukaGP, 2, Huracan, false).Contains(TEXT("\u94C3\u9E7F\u8D5B\u9053")) &&
        FormatSubtitle(TourTrackRegistry::ETourCircuitId::SuzukaGP, 2, Huracan, false).Contains(TEXT("2 \u5708")));

    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAILineupTest, "UnrealTour.Menu.AILineup",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourAILineupTest::RunTest(const FString&)
{
    using namespace TourMenu;

    struct FScopedRestore
    {
        ETourLanguage SavedLang;
        ETourInputDevice SavedDev;
        FScopedRestore() : SavedLang(TourLoc::GetLanguage()), SavedDev(TourInput::GetActiveDevice()) {}
        ~FScopedRestore()
        {
            TourLoc::SetLanguage(SavedLang);
            TourInput::SetActiveDevice(SavedDev);
        }
    } Guard;

    const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
    TestTrue(TEXT("At least 3 vehicles registered in TourVehicleRegistry"), AllVeh.Num() >= 3);

    // 1. Default state preserves authentic behavior and AUTO summary.
    FMenuState State;
    TestFalse(TEXT("Default bUseCustomAILineup is false"), State.bUseCustomAILineup);
    TestEqual(TEXT("Default AIVehiclePoolMask is 0"), State.AIVehiclePoolMask, 0u);
    TourLoc::SetLanguage(ETourLanguage::English);
    TestEqual(TEXT("EN default summary is AUTO"), FormatAILineupSummary(State), FString(TEXT("AUTO")));
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH default summary is 自动"), FormatAILineupSummary(State), FString(TEXT("\u81EA\u52A8")));
    TourLoc::SetLanguage(ETourLanguage::English);

    // 2. Pool mask invariant: cannot uncheck the last checked vehicle.
    // Default vehicle is SU7 (index 0) -> default effective pool is {SU7} (1 car).
    const int32 Su7Idx = VehicleRegistryIndex(ETourVehicleId::Su7Ultra);
    const int32 HurIdx = VehicleRegistryIndex(ETourVehicleId::HuracanGt3);
    const int32 P992Idx = VehicleRegistryIndex(ETourVehicleId::Porsche992Gt3R);
    TestTrue(TEXT("Valid registry indices for SU7/HUR/992"), Su7Idx != INDEX_NONE && HurIdx != INDEX_NONE && P992Idx != INDEX_NONE);

    TestFalse(TEXT("Cannot uncheck last checked model (SU7)"), ToggleAIVehiclePool(State, ETourVehicleId::Su7Ultra));
    TestFalse(TEXT("Rejected last-uncheck leaves default intact"), State.bUseCustomAILineup);

    // Toggle HUR ON -> pool becomes {SU7, HUR}, auto-fills immediately with both models present.
    TestTrue(TEXT("Toggle HUR ON succeeds"), ToggleAIVehiclePool(State, ETourVehicleId::HuracanGt3));
    TestTrue(TEXT("bUseCustomAILineup enabled after pool toggle"), State.bUseCustomAILineup);
    TestEqual(TEXT("Pool has 2 checked models"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), 2);
    TestEqual(TEXT("AIVehicleSlots sized to MaxGridCars (8)"), State.AIVehicleSlots.Num(), MaxGridCars);
    {
        int32 Su7Count = 0, HurCount = 0, P992Count = 0;
        for (int32 I = 0; I < EffectiveAICount(State); ++I)
        {
            const ETourVehicleId V = ResolveAIVehicleSlot(State, I);
            if (V == ETourVehicleId::Su7Ultra) ++Su7Count;
            else if (V == ETourVehicleId::HuracanGt3) ++HurCount;
            else if (V == ETourVehicleId::Porsche992Gt3R) ++P992Count;
        }
        TestTrue(TEXT("2-car pool {SU7, HUR} guarantees both SU7 and HUR appear at least once"), Su7Count >= 1 && HurCount >= 1 && P992Count == 0);
        TestEqual(TEXT("2-car pool summary shows SU7 · HUR"), FormatAILineupSummary(State), FString(TEXT("SU7 \u00B7 HUR")));
    }

    // Toggle 992 ON -> 3-car pool {SU7, HUR, 992}; all 3 guaranteed present in 7 active AI slots.
    TestTrue(TEXT("Toggle 992 ON succeeds"), ToggleAIVehiclePool(State, ETourVehicleId::Porsche992Gt3R));
    TestEqual(TEXT("Pool has 3 checked models"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), 3);
    {
        int32 Su7Count = 0, HurCount = 0, P992Count = 0;
        for (int32 I = 0; I < EffectiveAICount(State); ++I)
        {
            const ETourVehicleId V = ResolveAIVehicleSlot(State, I);
            if (V == ETourVehicleId::Su7Ultra) ++Su7Count;
            else if (V == ETourVehicleId::HuracanGt3) ++HurCount;
            else if (V == ETourVehicleId::Porsche992Gt3R) ++P992Count;
        }
        TestTrue(TEXT("3-car pool guarantees all 3 models appear in active grid"), Su7Count >= 1 && HurCount >= 1 && P992Count >= 1);
    }

    // Toggle AMG + M4 + 720 ON -> full 6-car pool; all 6 models guaranteed present in 7 active AI slots -> ALL 6 / 全部车型!
    TestTrue(TEXT("Toggle AMG ON succeeds"), ToggleAIVehiclePool(State, ETourVehicleId::MercedesAmgGt3Evo));
    TestTrue(TEXT("Toggle BMW M4 ON succeeds"), ToggleAIVehiclePool(State, ETourVehicleId::BmwM4Gt3));
    TestTrue(TEXT("Toggle McLaren 720S ON succeeds"), ToggleAIVehiclePool(State, ETourVehicleId::McLaren720SGt3));
    TestEqual(TEXT("Pool has all 6 checked models"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), AllVeh.Num());
    {
        TSet<ETourVehicleId> SeenModels;
        for (int32 I = 0; I < EffectiveAICount(State); ++I)
        {
            SeenModels.Add(ResolveAIVehicleSlot(State, I));
        }
        TestEqual(TEXT("Full 6-car pool guarantees all 6 models appear in 7-car active AI grid"), SeenModels.Num(), AllVeh.Num());
        TestEqual(TEXT("EN full 6-car pool summary shows ALL 6"), FormatAILineupSummary(State), FString::Printf(TEXT("ALL %d"), AllVeh.Num()));
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("ZH full 6-car pool summary shows 全部车型"), FormatAILineupSummary(State), FString(TEXT("\u5168\u90E8\u8F66\u578B")));
        TourLoc::SetLanguage(ETourLanguage::English);
    }

    // Turn off the 3 new GT3s to continue deterministic 3->2->1 transition checks below.
    TestTrue(TEXT("Toggle AMG OFF"), ToggleAIVehiclePool(State, ETourVehicleId::MercedesAmgGt3Evo));
    TestTrue(TEXT("Toggle BMW M4 OFF"), ToggleAIVehiclePool(State, ETourVehicleId::BmwM4Gt3));
    TestTrue(TEXT("Toggle McLaren 720S OFF"), ToggleAIVehiclePool(State, ETourVehicleId::McLaren720SGt3));
    TestEqual(TEXT("Pool back to 3 models {SU7, HUR, 992}"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), 3);

    // Seed determinism & fresh re-roll on Random Fill.
    const uint32 SeedBefore = State.AILineupSeed;
    const TArray<ETourVehicleId> SlotsBefore = State.AIVehicleSlots;
    AutoFillAIVehiclesFromPool(State, true);
    TestTrue(TEXT("AutoFill advances seed"), State.AILineupSeed != SeedBefore);
    bool bAnySlotChanged = false;
    for (int32 I = 0; I < EffectiveAICount(State); ++I)
    {
        if (State.AIVehicleSlots[I] != SlotsBefore[I]) { bAnySlotChanged = true; break; }
    }
    TestTrue(TEXT("Random Fill produces a visibly fresh permutation"), bAnySlotChanged);

    // Deterministic replay with same seed reproduces exact slots.
    FMenuState ReplayState = State;
    ReplayState.AIVehicleSlots.Reset();
    AutoFillAIVehiclesFromPool(ReplayState, false);
    TestEqual(TEXT("Deterministic AutoFill with same seed reproduces identical lineup"), ReplayState.AIVehicleSlots, State.AIVehicleSlots);

    // Toggle SU7 OFF -> 2-car pool {HUR, 992}, summary = "HUR · 992".
    TestTrue(TEXT("Toggle SU7 OFF leaves {HUR, 992}"), ToggleAIVehiclePool(State, ETourVehicleId::Su7Ultra));
    TestEqual(TEXT("Pool has 2 models {HUR, 992}"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), 2);
    TestEqual(TEXT("Summary is HUR · 992"), FormatAILineupSummary(State), FString(TEXT("HUR \u00B7 992")));

    // Toggle HUR OFF -> 1-car pool {992}; then unchecking 992 must be blocked!
    TestTrue(TEXT("Toggle HUR OFF leaves {992}"), ToggleAIVehiclePool(State, ETourVehicleId::HuracanGt3));
    TestEqual(TEXT("Pool has 1 model {992}"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), 1);
    for (int32 I = 0; I < MaxGridCars; ++I)
    {
        TestEqual(TEXT("1-car pool fills every slot with 992"), ResolveAIVehicleSlot(State, I), ETourVehicleId::Porsche992Gt3R);
    }
    TestEqual(TEXT("1-car pool summary is 992"), FormatAILineupSummary(State), FString(TEXT("992")));
    TestFalse(TEXT("Unchecking last remaining vehicle 992 is blocked"), ToggleAIVehiclePool(State, ETourVehicleId::Porsche992Gt3R));
    TestEqual(TEXT("Pool still has 1 model after blocked uncheck"), CountAIVehiclePoolModels(State.AIVehiclePoolMask), 1);

    // 3. Per-slot manual override (including all 3 new GT3s!) -> summary switches to CUSTOM / 自定义.
    SetAIVehicleSlot(State, 0, ETourVehicleId::Su7Ultra);
    SetAIVehicleSlot(State, 1, ETourVehicleId::HuracanGt3);
    SetAIVehicleSlot(State, 2, ETourVehicleId::Porsche992Gt3R);
    SetAIVehicleSlot(State, 3, ETourVehicleId::MercedesAmgGt3Evo);
    SetAIVehicleSlot(State, 4, ETourVehicleId::BmwM4Gt3);
    SetAIVehicleSlot(State, 5, ETourVehicleId::McLaren720SGt3);
    TestEqual(TEXT("Manual override outside pool shows CUSTOM"), FormatAILineupSummary(State), FString(TEXT("CUSTOM")));
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH manual override shows 自定义"), FormatAILineupSummary(State), FString(TEXT("\u81EA\u5B9A\u4E49")));
    TourLoc::SetLanguage(ETourLanguage::English);

    const ETourVehicleId Slot0BeforeStep = ResolveAIVehicleSlot(State, 0);
    StepAIVehicleSlot(State, 0, 1);
    TestNotEqual(TEXT("StepAIVehicleSlot +1 changes slot vehicle"), ResolveAIVehicleSlot(State, 0), Slot0BeforeStep);
    StepAIVehicleSlot(State, 0, -1);
    TestEqual(TEXT("StepAIVehicleSlot -1 restores previous vehicle"), ResolveAIVehicleSlot(State, 0), Slot0BeforeStep);

    // 4. MainMenu.ini round-trip persistence.
    const FString Dir = MenuTestDir() / TEXT("AILineup");
    const FString IniPath = Dir / TEXT("MainMenu.ini");
    IFileManager::Get().DeleteDirectory(*Dir, false, true);
    TestTrue(TEXT("WriteUserConfig persists custom AI lineup"), WriteUserConfig(IniPath, State, TEXT("")));
    const FConfigValues Reloaded = ReadConfigFile(IniPath);
    TestEqual(TEXT("Reloaded CustomAILineup is true"), Reloaded.CustomAILineup, FString(TEXT("true")));
    TestFalse(TEXT("Reloaded AIVehiclePool non-empty"), Reloaded.AIVehiclePool.IsEmpty());
    TestFalse(TEXT("Reloaded AIVehicleSlots non-empty"), Reloaded.AIVehicleSlots.IsEmpty());

    FMenuState Restored;
    ResolveConfig(Restored, ReadConfigFile(DefaultMenuConfigPath()), Reloaded, FConfigValues());
    TestTrue(TEXT("Restored bUseCustomAILineup is true"), Restored.bUseCustomAILineup);
    TestEqual(TEXT("Restored AIVehiclePoolMask matches"), Restored.AIVehiclePoolMask, State.AIVehiclePoolMask);
    TestEqual(TEXT("Restored slot 0 is SU7"), ResolveAIVehicleSlot(Restored, 0), ETourVehicleId::Su7Ultra);
    TestEqual(TEXT("Restored slot 1 is HUR"), ResolveAIVehicleSlot(Restored, 1), ETourVehicleId::HuracanGt3);
    TestEqual(TEXT("Restored slot 2 is 992"), ResolveAIVehicleSlot(Restored, 2), ETourVehicleId::Porsche992Gt3R);
    TestEqual(TEXT("Restored slot 3 is AMG"), ResolveAIVehicleSlot(Restored, 3), ETourVehicleId::MercedesAmgGt3Evo);
    TestEqual(TEXT("Restored slot 4 is M4"), ResolveAIVehicleSlot(Restored, 4), ETourVehicleId::BmwM4Gt3);
    TestEqual(TEXT("Restored slot 5 is 720"), ResolveAIVehicleSlot(Restored, 5), ETourVehicleId::McLaren720SGt3);
    IFileManager::Get().DeleteDirectory(*Dir, false, true);

    // 5. TourRace::BuildGrid spawns custom mixed 6-model grids cleanly across Race, Qualifying, Spectate.
    {
        const TArray<TourRace::FGridSlotSpec> RaceGrid = TourRace::BuildGrid(Restored);
        TestEqual(TEXT("Custom Race grid has 8 cars (Player + 7 AI)"), RaceGrid.Num(), 8);
        if (RaceGrid.Num() == 8)
        {
            TestEqual(TEXT("Race AI slot 0 spawned SU7"), RaceGrid[1].Identity.VehicleId, FString(TEXT("su7-ultra")));
            TestEqual(TEXT("Race AI slot 1 spawned HUR"), RaceGrid[2].Identity.VehicleId, FString(TEXT("huracan-gt3")));
            TestEqual(TEXT("Race AI slot 2 spawned 992"), RaceGrid[3].Identity.VehicleId, FString(TEXT("porsche-992-gt3-r")));
            TestEqual(TEXT("Race AI slot 3 spawned AMG"), RaceGrid[4].Identity.VehicleId, FString(TEXT("mercedes-amg-gt3-evo")));
            TestEqual(TEXT("Race AI slot 4 spawned M4"), RaceGrid[5].Identity.VehicleId, FString(TEXT("bmw-m4-gt3")));
            TestEqual(TEXT("Race AI slot 5 spawned 720S"), RaceGrid[6].Identity.VehicleId, FString(TEXT("mclaren-720s-gt3")));
            // AI slot 6 is also 992 -> verify distinct paints across multiple 992s!
            TestNotEqual(TEXT("Multiple custom 992s receive distinct paints"),
                RaceGrid[3].Identity.PaintId, RaceGrid[7].Identity.PaintId);
        }

        // Spectate 8 AI uses slots 0..7 directly.
        FMenuState SpecState = Restored;
        SetRaceMode(SpecState, ERaceMode::Spectate);
        SetAICount(SpecState, 8);
        const TArray<TourRace::FGridSlotSpec> SpecGrid = TourRace::BuildGrid(SpecState);
        TestEqual(TEXT("Custom Spectate grid has 8 AI cars"), SpecGrid.Num(), 8);
        if (SpecGrid.Num() == 8)
        {
            TestEqual(TEXT("Spectate car 0 spawned SU7"), SpecGrid[0].Identity.VehicleId, FString(TEXT("su7-ultra")));
            TestEqual(TEXT("Spectate car 1 spawned HUR"), SpecGrid[1].Identity.VehicleId, FString(TEXT("huracan-gt3")));
            TestEqual(TEXT("Spectate car 2 spawned 992"), SpecGrid[2].Identity.VehicleId, FString(TEXT("porsche-992-gt3-r")));
        }

        // Qualifying 1 AI uses slot 0.
        FMenuState QualiState = Restored;
        SetRaceMode(QualiState, ERaceMode::Qualifying);
        SetAICount(QualiState, 1);
        SetAIVehicleSlot(QualiState, 0, ETourVehicleId::Porsche992Gt3R);
        const TArray<TourRace::FGridSlotSpec> QualiGrid = TourRace::BuildGrid(QualiState);
        TestEqual(TEXT("Qualifying 1-AI grid has 2 cars"), QualiGrid.Num(), 2);
        if (QualiGrid.Num() == 2)
        {
            TestEqual(TEXT("Qualifying 1-AI spawned custom 992"), QualiGrid[1].Identity.VehicleId, FString(TEXT("porsche-992-gt3-r")));
        }

        // CLI GridSpec override takes precedence over custom AI lineup (protects CI automation!).
        const TArray<TourRace::FGridSlotSpec> CliGrid = TourRace::BuildGrid(SpecState, TEXT("GT3:arancio-borealis:ApexHunter,GT3:blu-cepheus:PrecisionPace"));
        TestEqual(TEXT("CLI GridSpec override still spawns exact 2 GT3s"), CliGrid.Num(), 2);
        if (CliGrid.Num() == 2)
        {
            TestEqual(TEXT("CLI GridSpec overrides slot 0 to huracan-gt3"), CliGrid[0].Identity.VehicleId, FString(TEXT("huracan-gt3")));
        }
    }

    // 6. ResetAILineupToDefault restores clean default behavior.
    ResetAILineupToDefault(State);
    TestFalse(TEXT("Reset clears bUseCustomAILineup"), State.bUseCustomAILineup);
    TestEqual(TEXT("Reset clears AIVehiclePoolMask"), State.AIVehiclePoolMask, 0u);
    TestEqual(TEXT("Reset restores AUTO summary"), FormatAILineupSummary(State), FString(TEXT("AUTO")));
    {
        const TArray<TourRace::FGridSlotSpec> DefaultSu7Grid = TourRace::BuildGrid(State);
        TestEqual(TEXT("Default SU7 Race grid spawns 8 cars"), DefaultSu7Grid.Num(), 8);
        for (int32 I = 1; I < DefaultSu7Grid.Num(); ++I)
        {
            TestEqual(TEXT("Default SU7 AI stays su7-ultra"), DefaultSu7Grid[I].Identity.VehicleId, FString(TEXT("su7-ultra")));
        }
    }

    // 7. Scheme A2 Top-Level TourAIGrid Workspace geometry, non-overlap across 2..6 vehicles, hit-testing & navigation.
    {
        using namespace TourAIGrid;
        const FTourHudRect CardD = ComputeCardRectDesign();
        TestTrue(TEXT("AI Lineup workspace positioned strictly right of Left Slim Rail (131 design px)"),
            CardD.X > TourMenuSafeFrame::LeftNavRail.Right() * (1.f / TourHudLayout::DesignToSlate) &&
            CardD.X + CardD.W <= TourHudLayout::DesignRefW);

        // Data-driven pool chips fit inside single-row pool strip without 2D overlap for 2..6 vehicles.
        auto RectsOverlap = [](const FTourHudRect& A, const FTourHudRect& B) -> bool
        {
            return A.X < B.X + B.W && A.X + A.W > B.X && A.Y < B.Y + B.H && A.Y + A.H > B.Y;
        };
        for (const int32 VehN : {2, 3, 4, 5, 6})
        {
            TArray<FTourHudRect> ChipRects;
            ChipRects.Reserve(VehN);
            for (int32 I = 0; I < VehN; ++I)
            {
                const FTourHudRect C = ComputePoolChipRectDesign(I, VehN);
                TestTrue(*FString::Printf(TEXT("Pool chip %d/%d inside workspace & above Slots with >= 240 px width"), I, VehN),
                    C.bVisible && C.W >= 240.f &&
                    C.X >= CardDesignX - 0.1f && C.X + C.W <= CardDesignX + CardDesignW + 0.5f &&
                    C.Y >= PoolChipsDesignY - 0.1f && C.Y + C.H <= SlotsSecDesignY - 4.f);
                for (int32 Prev = 0; Prev < ChipRects.Num(); ++Prev)
                {
                    TestFalse(*FString::Printf(TEXT("Pool chip %d/%d does not overlap chip %d"), I, VehN, Prev),
                        RectsOverlap(C, ChipRects[Prev]));
                }
                ChipRects.Add(C);
            }
        }

        // All 8 AI slot rows & steppers fit strictly above footer without overlapping each other.
        for (int32 I = 0; I < MaxGridCars; ++I)
        {
            const FTourHudRect Row = ComputeSlotRowRectDesign(I);
            const FTourHudRect Prev = ComputeSlotPrevRectDesign(I);
            const FTourHudRect Cent = ComputeSlotCenterRectDesign(I);
            const FTourHudRect Next = ComputeSlotNextRectDesign(I);
            TestTrue(*FString::Printf(TEXT("Slot row %d strictly above footer"), I),
                Row.bVisible && Row.Y + Row.H < FooterDesignY);
            TestTrue(*FString::Printf(TEXT("Slot %d stepper controls strictly ordered"), I),
                Prev.X + Prev.W < Cent.X && Cent.X + Cent.W < Next.X && Next.X + Next.W < CardDesignX + CardDesignW);
        }

        // Hit-testing in Slate coordinates.
        const FTourHudRect Chip1S = ComputePoolChipRectSlate(1, AllVeh.Num());
        const FAIGridHit HitChip = HitTestSlate(Chip1S.X + Chip1S.W * 0.5f, Chip1S.Y + Chip1S.H * 0.5f, AllVeh.Num(), 7);
        TestTrue(TEXT("HitTestSlate detects PoolChip 1"), HitChip.Kind == EHitKind::PoolChip && HitChip.Index == 1);

        const FTourHudRect RandS = ComputeActionButtonRectSlate(EAction::RandomFill);
        const FAIGridHit HitRand = HitTestSlate(RandS.X + RandS.W * 0.5f, RandS.Y + RandS.H * 0.5f, AllVeh.Num(), 7);
        TestTrue(TEXT("HitTestSlate detects RandomFill button"), HitRand.Kind == EHitKind::ActionButton && HitRand.Index == int32(EAction::RandomFill));

        const FTourHudRect Slot3NextS = ComputeSlotNextRectSlate(3);
        const FAIGridHit HitNext = HitTestSlate(Slot3NextS.X + Slot3NextS.W * 0.5f, Slot3NextS.Y + Slot3NextS.H * 0.5f, AllVeh.Num(), 7);
        TestTrue(TEXT("HitTestSlate detects SlotNext 3"), HitNext.Kind == EHitKind::SlotNext && HitNext.Index == 3);

        const FAIGridHit HitOut = HitTestSlate(10.f, 10.f, AllVeh.Num(), 7);
        TestTrue(TEXT("HitTestSlate detects OutsideScrim"), HitOut.Kind == EHitKind::OutsideScrim);

        // Hitbox name round-trip.
        FAIGridHit Parsed;
        TestTrue(TEXT("PoolChip hitbox round-trip"), ParseHitBoxName(PoolChipHitBoxName(2), Parsed) && Parsed.Kind == EHitKind::PoolChip && Parsed.Index == 2);
        TestTrue(TEXT("Action hitbox round-trip"), ParseHitBoxName(ActionHitBoxName(EAction::ResetDefault), Parsed) && Parsed.Kind == EHitKind::ActionButton && Parsed.Index == int32(EAction::ResetDefault));
        TestTrue(TEXT("SlotPrev hitbox round-trip"), ParseHitBoxName(SlotPrevHitBoxName(5), Parsed) && Parsed.Kind == EHitKind::SlotPrev && Parsed.Index == 5);
        TestTrue(TEXT("SlotNext hitbox round-trip"), ParseHitBoxName(SlotNextHitBoxName(6), Parsed) && Parsed.Kind == EHitKind::SlotNext && Parsed.Index == 6);

        // Scheme A2: Integrated Home session link row; NO protruding ear tab on Circuit or Garage!
        TestTrue(TEXT("Integrated AI Lineup row visible on Home"), ComputeTriggerChipRectSlate(EPage::Home).bVisible);
        TestFalse(TEXT("No protruding AI ear chip on Circuit"), ComputeTriggerChipRectSlate(EPage::Track).bVisible);
        TestFalse(TEXT("No protruding AI ear chip on Garage"), ComputeTriggerChipRectSlate(EPage::Vehicle).bVisible);

        // Keyboard/Gamepad focus navigation state machine.
        FOverlayState Nav;
        FMenuState NavMenu;
        Nav.Open(AllVeh.Num(), 7);
        TestTrue(TEXT("Overlay starts open on PoolChips[0]"), Nav.bOpen && Nav.Zone == EZone::PoolChips && Nav.PoolIndex == 0);
        Nav.MoveHorizontal(1, NavMenu, AllVeh.Num(), 7);
        TestEqual(TEXT("Right moves to PoolChips[1]"), Nav.PoolIndex, 1);
        bool bChanged = false, bClose = false;
        Nav.Activate(NavMenu, AllVeh.Num(), 7, bChanged, bClose);
        TestTrue(TEXT("Activate on PoolChips[1] toggles HUR and auto-fills"), bChanged && !bClose && NavMenu.bUseCustomAILineup);

        Nav.MoveVertical(1, AllVeh.Num(), 7);
        TestTrue(TEXT("Down moves to Actions"), Nav.Zone == EZone::Actions);
        Nav.MoveVertical(1, AllVeh.Num(), 7);
        TestTrue(TEXT("Down moves to Slots[0]"), Nav.Zone == EZone::Slots && Nav.SlotIndex == 0);
        const ETourVehicleId Slot0Pre = ResolveAIVehicleSlot(NavMenu, 0);
        TestTrue(TEXT("Right on Slots[0] steps AI vehicle"), Nav.MoveHorizontal(1, NavMenu, AllVeh.Num(), 7));
        TestNotEqual(TEXT("Slot 0 vehicle changed on Right"), ResolveAIVehicleSlot(NavMenu, 0), Slot0Pre);

        // Up from PoolChips wraps to last active slot (6).
        Nav.Zone = EZone::PoolChips;
        Nav.MoveVertical(-1, AllVeh.Num(), 7);
        TestTrue(TEXT("Up from PoolChips wraps to Slots[6]"), Nav.Zone == EZone::Slots && Nav.SlotIndex == 6);

        // Activate Done closes cleanly.
        Nav.Zone = EZone::Actions;
        Nav.ActionIndex = int32(EAction::Done);
        Nav.Activate(NavMenu, AllVeh.Num(), 7, bChanged, bClose);
        TestTrue(TEXT("Activate on Done requests close"), bClose);

        // EN + zh-CN localization parity (explicit UTF-16 codepoints).
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN Trigger label"), FString(TriggerActionLabel()), FString(TEXT("AI CARS")));
        TestEqual(TEXT("EN Modal title"), FString(ModalTitleLabel()), FString(TEXT("AI OPPONENT LINEUP")));
        TestEqual(TEXT("EN Random Fill"), FString(ActionButtonLabel(EAction::RandomFill)), FString(TEXT("RANDOM FILL")));
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("ZH Trigger label"), FString(TriggerActionLabel()), FString(TEXT("AI \u9635\u5BB9")));
        TestEqual(TEXT("ZH Modal title"), FString(ModalTitleLabel()), FString(TEXT("\u81EA\u5B9A\u4E49 AI \u9635\u5BB9")));
        TestEqual(TEXT("ZH Random Fill"), FString(ActionButtonLabel(EAction::RandomFill)), FString(TEXT("\u968F\u673A\u91CD\u586B")));
        TestEqual(TEXT("ZH Reset All button"), FString(ActionButtonLabel(EAction::ResetDefault)), FString(TEXT("\u5168\u90E8\u91CD\u7F6E")));
    }

    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuShowcaseCamerasTest, "UnrealTour.Menu.ShowcaseCameras",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuShowcaseCamerasTest::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourTrackRegistry;
    using namespace TourMenuSafeFrame;

    // 1. Verify Scheme A2 single-source-of-truth UI Safe Polygon contract (Hero strict vs unobstructed Overview).
    TestFalse(TEXT("Left Slim Rail excluded in Hero safe region"), IsPointInCircuitHeroSafeRegion(50.f, 450.f, 16.f));
    TestFalse(TEXT("Left Slim Rail excluded in Overview safe region"), IsPointInCircuitOverviewSafeRegion(50.f, 450.f, 16.f));
    TestFalse(TEXT("Header bar excluded in Hero safe region"), IsPointInCircuitHeroSafeRegion(800.f, 50.f, 16.f));
    TestFalse(TEXT("Header bar excluded in Overview safe region"), IsPointInCircuitOverviewSafeRegion(800.f, 50.f, 16.f));
    TestFalse(TEXT("Top-Right 2D Map excluded in Hero safe region"), IsPointInCircuitHeroSafeRegion(1400.f, 220.f, 16.f));
    TestTrue(TEXT("Top-Right region open on Overview (2D minimap auto-hidden!)"), IsPointInCircuitOverviewSafeRegion(1400.f, 220.f, 16.f));
    TestTrue(TEXT("Mid-Right region open on Overview (no bulky right config panel!)"), IsPointInCircuitOverviewSafeRegion(1400.f, 490.f, 16.f));
    TestFalse(TEXT("Bottom Camera Bar excluded in Overview safe region"), IsPointInCircuitOverviewSafeRegion(600.f, 770.f, 16.f));
    TestFalse(TEXT("Top-Left Track Tabs excluded in Hero safe region"), IsPointInCircuitHeroSafeRegion(350.f, 155.f, 16.f));
    TestTrue(TEXT("Top-Left Track Tabs permitted for outer overview pass-through"), IsPointInCircuitOverviewSafeRegion(350.f, 155.f, 16.f));
    TestTrue(TEXT("Center-right hero canvas safe in both Hero and Overview"),
        IsPointInCircuitHeroSafeRegion(850.f, 450.f, 16.f) && IsPointInCircuitOverviewSafeRegion(850.f, 450.f, 16.f));

    auto SampleLocalGroundZCm = [](const TourCircuit::FTourCircuitSurvey& Survey, double WorldXCm, double WorldYCm) -> double
    {
        bool bCovered = false;
        const double FallbackM = Survey.FallbackHeightM(WorldXCm, WorldYCm, bCovered);
        if (bCovered && FMath::IsFinite(FallbackM))
        {
            return FallbackM * 100.0;
        }
        double BestDistSq = TNumericLimits<double>::Max();
        double BestZ = Survey.MinZCm;
        const int32 Step = FMath::Max(1, Survey.Line.Num() / 360);
        for (int32 I = 0; I < Survey.Line.Num(); I += Step)
        {
            const FVector& P = Survey.Line[I];
            const double D2 = FMath::Square(P.X - WorldXCm) + FMath::Square(P.Y - WorldYCm);
            if (D2 < BestDistSq)
            {
                BestDistSq = D2;
                BestZ = P.Z;
            }
        }
        return BestZ;
    };

    struct FRoadsideStructureOBB
    {
        FVector Center = FVector::ZeroVector;
        FVector Along = FVector::ForwardVector;
        FVector Right = FVector::RightVector;
        FBox LocalBox = FBox(ForceInit);

        bool IntersectsSegment(const FVector& Start, const FVector& End) const
        {
            auto ToLocal = [this](const FVector& P) -> FVector
            {
                const FVector D = P - Center;
                return FVector(FVector::DotProduct(D, Along), FVector::DotProduct(D, Right), D.Z);
            };
            const FVector LS = ToLocal(Start);
            const FVector LE = ToLocal(End);
            return FMath::LineBoxIntersection(LocalBox, LS, LE, LE - LS);
        }
    };

    auto BuildMajorStructureOBBs = [](ETourCircuitId CircuitId, const TourCircuit::FTourCircuitSurvey& Survey) -> TArray<FRoadsideStructureOBB>
    {
        TArray<FRoadsideStructureOBB> Boxes;
        auto AddRoadsideBox = [&](double StationM, int32 Side, double BackFromWallCm,
                                  double HalfLenCm, double HalfDepthCm, double HeightCm)
        {
            const int32 Row = Survey.SampleIndex(Survey.WrapStationCm(StationM * 100.0));
            const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
            const FVector Center = Survey.Offset(Row, double(Side) * (Wall + BackFromWallCm), 0.0);
            FRoadsideStructureOBB Obb;
            Obb.Center = Center;
            Obb.Along = Survey.Along2D(Row);
            Obb.Right = Survey.Right(Row);
            Obb.LocalBox = FBox(
                FVector(-HalfLenCm, -HalfDepthCm, -200.0),
                FVector(+HalfLenCm, +HalfDepthCm, HeightCm));
            Boxes.Add(Obb);
        };

        if (CircuitId == ETourCircuitId::SilverstoneGP)
        {
            // Silverstone Main Grandstand (south of Hamilton Straight) & Wing (north of Hamilton Straight).
            AddRoadsideBox(0.0, +1, 2200.0, 14000.0, 1400.0, 2200.0);
            AddRoadsideBox(60.0, -1, 2400.0, 16000.0, 1600.0, 2200.0);
        }
        else if (CircuitId == ETourCircuitId::SpaFrancorchamps)
        {
            // Eau Rouge hillside stand, F1 Pit Complex & Historic Endurance Pits (matching SpaScenery.cpp).
            AddRoadsideBox(925.0, -1, 1850.0, 4200.0, 1300.0, 2400.0);
            AddRoadsideBox(6895.0, +1, 2250.0, 4800.0, 1400.0, 2200.0);
            AddRoadsideBox(6992.0, +1, 2250.0, 4800.0, 1400.0, 2200.0);
            AddRoadsideBox(488.0, +1, 2080.0, 4500.0, 1200.0, 1800.0);
            AddRoadsideBox(602.0, +1, 2080.0, 4500.0, 1200.0, 1800.0);
        }
        else if (CircuitId == ETourCircuitId::SuzukaGP)
        {
            // Suzuka FIA Pit Buildings & Main Grandstands (matching SuzukaScenery.cpp:360-371).
            AddRoadsideBox(5618.0, +1, 2050.0, 5000.0, 1400.0, 2200.0);
            AddRoadsideBox(5722.0, +1, 2050.0, 5000.0, 1400.0, 2200.0);
            AddRoadsideBox(128.0,  +1, 2050.0, 5000.0, 1400.0, 2200.0);
            AddRoadsideBox(5612.0, -1, 1540.0, 4800.0, 1300.0, 2400.0);
            AddRoadsideBox(5708.0, -1, 1540.0, 4800.0, 1300.0, 2400.0);
            AddRoadsideBox(14.0,   -1, 1540.0, 4800.0, 1300.0, 2400.0);
        }
        else if (CircuitId == ETourCircuitId::MonzaGP)
        {
            // Monza major roadside venue structures (Main Grandstand, Pit Building, Ascari, Parabolica).
            // Exclude SopraelevataBridge itself since it is the focal overhead landmark of Trackside Sweep (matching Suzuka).
            for (const TourCircuit::MonzaMeta::FMonzaStructureObb& S : TourCircuit::MonzaMeta::MajorStructures)
            {
                if (S.Id && FCString::Strstr(S.Id, TEXT("Bridge")) != nullptr)
                {
                    continue;
                }
                const double YawRad = FMath::DegreesToRadians(S.YawDeg);
                FRoadsideStructureOBB Obb;
                Obb.Center = FVector(S.CenterXCm, S.CenterYCm, S.CenterZCm);
                Obb.Along = FVector(FMath::Cos(YawRad), FMath::Sin(YawRad), 0.0);
                Obb.Right = FVector(-FMath::Sin(YawRad), FMath::Cos(YawRad), 0.0);
                Obb.LocalBox = FBox(
                    FVector(-S.HalfXCm, -S.HalfYCm, -S.HalfZCm),
                    FVector(+S.HalfXCm, +S.HalfYCm, +S.HalfZCm));
                Boxes.Add(Obb);
            }
        }
        return Boxes;
    };

    static constexpr EMapView Views[] = {
        EMapView::Orbit,
        EMapView::TopDown,
        EMapView::Cinematic
    };
    static constexpr float Aspects[] = {16.f / 9.f, 16.f / 10.f};
    static constexpr double SwaySamples[] = {-1.0, -0.5, 0.0, 0.5, 1.0};

    TestTrue(TEXT("Showcase camera test covers >= 4 circuits"), TourTrackRegistry::All().Num() >= 4);
    for (const FTourTrackDescriptor& RegistryDesc : TourTrackRegistry::All())
    {
        const ETourCircuitId CircuitId = RegistryDesc.CircuitId;
        const FTourTrackDescriptor& Desc = TourTrackRegistry::ById(CircuitId);
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        const FBox2D TerrainBoundsCm = TourTrackRegistry::GetRenderedTerrainBoundsCm(CircuitId);
        const int32 N = Survey->Line.Num();
        TestTrue(*FString::Printf(TEXT("%s survey populated"), Desc.ShortName), N >= 1000);
        TestTrue(*FString::Printf(TEXT("%s rendered terrain bounds valid"), Desc.ShortName),
            TerrainBoundsCm.bIsValid && TerrainBoundsCm.GetSize().X > 100000.0 && TerrainBoundsCm.GetSize().Y > 100000.0);
        if (N < 1000) continue;

        const TArray<FRoadsideStructureOBB> StructureBoxes = BuildMajorStructureOBBs(CircuitId, *Survey);
        const int32 SampleStep = FMath::Max(1, N / 740);

        for (const EMapView View : Views)
        {
            const FString ViewTag = FString::Printf(TEXT("%s/%s"), Desc.ShortName, *MapViewId(View));

            for (const float Aspect : Aspects)
            {
                const FString CaseTag = FString::Printf(TEXT("%s@%.3f"), *ViewTag, Aspect);
                const FShowcaseCameraPreset Cam = ATourMenuStage::ResolveShowcaseCameraPreset(CircuitId, View, Aspect);

                // Hero views: validate target anchor lies on/near surveyed track surface.
                if (View != EMapView::TopDown)
                {
                    double BestDist2D = TNumericLimits<double>::Max();
                    double NearestRoadZ = 0.0;
                    for (int32 I = 0; I < N; ++I)
                    {
                        const double D2D = FVector::Dist2D(Cam.TargetCm, Survey->Line[I]);
                        if (D2D < BestDist2D)
                        {
                            BestDist2D = D2D;
                            NearestRoadZ = Survey->Line[I].Z;
                        }
                    }
                    const double DeltaZ = FMath::Abs(Cam.TargetCm.Z - NearestRoadZ);
                    TestTrue(*FString::Printf(TEXT("%s TargetCm horizontal dist <= 35 m (got %.1f m)"), *CaseTag, BestDist2D * 0.01),
                        BestDist2D <= 3500.0);
                    TestTrue(*FString::Printf(TEXT("%s TargetCm |dZ| <= 15 m (got %.1f m)"), *CaseTag, DeltaZ * 0.01),
                        DeltaZ <= 1500.0);
                    TestTrue(*FString::Printf(TEXT("%s declares FocusStationsM"), *CaseTag), Cam.FocusStationCount >= 2);
                }

                for (const double Sway : SwaySamples)
                {
                    const FString SwayTag = FString::Printf(TEXT("%s[sway=%.1f]"), *CaseTag, Sway);
                    FVector Eye = FVector::ZeroVector;
                    FRotator Rot = FRotator::ZeroRotator;
                    float Fov = Cam.FovDeg;
                    ATourMenuStage::EvaluateShowcaseCameraPoseAtSway(Cam, Sway, 0.0, Eye, Rot, Fov);

                    // 3D terrain & major building AABB line-of-sight clearance gate (all 9 views).
                    const double EyeGroundZ = SampleLocalGroundZCm(*Survey, Eye.X, Eye.Y);
                    TestTrue(*FString::Printf(TEXT("%s Eye Z >= local terrain + 40 m (EyeZ=%.1fm GroundZ=%.1fm)"),
                        *SwayTag, Eye.Z * 0.01, EyeGroundZ * 0.01),
                        Eye.Z >= EyeGroundZ + 4000.0);

                    // March 32 samples along Eye -> Target ray for terrain & structure clearance.
                    bool bTerrainClear = true;
                    for (int32 StepIdx = 1; StepIdx <= 32; ++StepIdx)
                    {
                        const double T = double(StepIdx) / 33.0;
                        if (T > 0.85) break; // Allow final approach into road surface target
                        const FVector SamplePt = FMath::Lerp(Eye, Cam.TargetCm, T);
                        const double GroundZ = SampleLocalGroundZCm(*Survey, SamplePt.X, SamplePt.Y);
                        if (SamplePt.Z < GroundZ + 800.0)
                        {
                            bTerrainClear = false;
                            break;
                        }
                    }
                    TestTrue(*FString::Printf(TEXT("%s Eye->Target ray clears terrain by >= 8 m"), *SwayTag), bTerrainClear);

                    bool bStructuresClear = true;
                    for (const FRoadsideStructureOBB& Box : StructureBoxes)
                    {
                        if (Box.IntersectsSegment(Eye, Cam.TargetCm))
                        {
                            bStructuresClear = false;
                            break;
                        }
                    }
                    TestTrue(*FString::Printf(TEXT("%s Eye->Target ray unobstructed by major structures"), *SwayTag), bStructuresClear);

                    if (View == EMapView::TopDown)
                    {
                        // Item 280 Hard Constraint #1 (NEVER VIOLATED):
                        // Every viewport corner & perimeter ray (with 1% overscan) must hit rendered terrain
                        // strictly inside TerrainBoundsCm with >= 40 m safety inset across ALL sway extrema!
                        double MinEdgeMarginCm = -1.0;
                        const bool bFrustumInTerrain = ATourMenuStage::IsCameraFrustumInsideTerrainBounds(
                            Eye, Rot, Fov, Aspect, TerrainBoundsCm, *Survey, 4000.0, &MinEdgeMarginCm, 1.01f);
                        TestTrue(*FString::Printf(TEXT("%s frustum strictly inside rendered terrain box (margin=%.1fm >= 40m)"),
                            *SwayTag, MinEdgeMarginCm * 0.01),
                            bFrustumInTerrain && MinEdgeMarginCm >= 4000.0);

                        // Goal #2: Subject to zero visible map edges, maximize circuit visibility.
                        // Silverstone (10.4 km countryside) keeps 100% UI-safe containment; tighter
                        // terrain boxes (Spa, Suzuka) sacrifice outer track edges cleanly while keeping
                        // >= 75% circuit on screen, >= 50% in UI-safe region, >= 55% horizontal fill,
                        // and exact 2D diagram L->R polarity.
                        int32 TotalPts = 0;
                        int32 OnScreenPts = 0;
                        int32 SafePts = 0;
                        float MinSX = TNumericLimits<float>::Max(), MaxSX = -TNumericLimits<float>::Max();
                        float MinSY = TNumericLimits<float>::Max(), MaxSY = -TNumericLimits<float>::Max();
                        for (int32 I = 0; I < N; I += SampleStep)
                        {
                            const FVector C = Survey->Line[I];
                            const FVector R = Survey->Right(I);
                            const double HW = Survey->Width(I);
                            const FVector Pts[3] = {C, C - R * HW, C + R * HW};
                            for (const FVector& P : Pts)
                            {
                                ++TotalPts;
                                float SX = 0.f, SY = 0.f, NdcX = 0.f, NdcY = 0.f;
                                double Depth = 0.0;
                                if (ProjectWorldToCircuitSlate(Eye, Rot, Fov, Aspect, P, SX, SY, Depth, &NdcX, &NdcY) &&
                                    Depth > 100.0 && FMath::Abs(NdcX) <= 0.99f && FMath::Abs(NdcY) <= 0.99f)
                                {
                                    ++OnScreenPts;
                                    if (IsPointInCircuitOverviewSafeRegion(SX, SY, 12.0f))
                                    {
                                        ++SafePts;
                                        MinSX = FMath::Min(MinSX, SX);
                                        MaxSX = FMath::Max(MaxSX, SX);
                                        MinSY = FMath::Min(MinSY, SY);
                                        MaxSY = FMath::Max(MaxSY, SY);
                                    }
                                }
                            }
                        }

                        const float OnScreenRatio = TotalPts > 0 ? float(OnScreenPts) / float(TotalPts) : 0.f;
                        const float SafeRatio = TotalPts > 0 ? float(SafePts) / float(TotalPts) : 0.f;
                        if (CircuitId == ETourCircuitId::SilverstoneGP)
                        {
                            TestEqual(*FString::Printf(TEXT("%s 100%% road-edge containment in Overview safe region"), *SwayTag),
                                SafePts, TotalPts);
                        }
                        else
                        {
                            const float MinScreenReq = (CircuitId == ETourCircuitId::SuzukaGP) ? 0.95f : 0.75f;
                            const float MinSafeReq = (CircuitId == ETourCircuitId::SuzukaGP) ? 0.80f : 0.50f;
                            TestTrue(*FString::Printf(TEXT("%s on-screen track coverage >= %.0f%% (got %.1f%%)"),
                                *SwayTag, MinScreenReq * 100.f, OnScreenRatio * 100.f),
                                OnScreenRatio >= MinScreenReq);
                            TestTrue(*FString::Printf(TEXT("%s UI-safe track coverage >= %.0f%% (got %.1f%%)"),
                                *SwayTag, MinSafeReq * 100.f, SafeRatio * 100.f),
                                SafeRatio >= MinSafeReq);
                        }

                        const float SpanX = (SafePts > 0) ? (MaxSX - MinSX) : 0.f;
                        const float FillRatio = SpanX / OverviewCanvasWidthPx;
                        TestTrue(*FString::Printf(TEXT("%s horizontal fill >= 55%% (got %.1f%% = %.0f px)"),
                            *SwayTag, FillRatio * 100.f, SpanX),
                            FillRatio >= 0.55f);

                        // 2D diagram L->R polarity match.
                        const FVector LeftPt = Survey->At(Survey->SampleIndex(Cam.OverviewLeftStationM * 100.0));
                        const FVector RightPt = Survey->At(Survey->SampleIndex(Cam.OverviewRightStationM * 100.0));
                        float LeftSX = 0.f, LeftSY = 0.f, RightSX = 0.f, RightSY = 0.f;
                        double LeftDepth = 0.0, RightDepth = 0.0;
                        const bool bLeftOk = ProjectWorldToCircuitSlate(Eye, Rot, Fov, Aspect, LeftPt, LeftSX, LeftSY, LeftDepth);
                        const bool bRightOk = ProjectWorldToCircuitSlate(Eye, Rot, Fov, Aspect, RightPt, RightSX, RightSY, RightDepth);
                        TestTrue(*FString::Printf(TEXT("%s overview matches 2D diagram L->R polarity (L=%.0f < R=%.0f)"),
                            *SwayTag, LeftSX, RightSX),
                            bLeftOk && bRightOk && LeftDepth > 100.0 && RightDepth > 100.0 && LeftSX < RightSX);

                        if (FMath::IsNearlyZero(Sway))
                        {
                            UE_LOG(LogTemp, Display,
                                TEXT("TOUR SHOWCASE OVERVIEW %s slant=%.0fm az=%.1f fov=%.0f onScreen=%.1f%% uiSafe=%.1f%% edgeMargin=%.0fm X=[%.0f..%.0f](%.0fpx=%.1f%%) Y=[%.0f..%.0f] L=%.0f R=%.0f"),
                                *CaseTag, FMath::Sqrt(FMath::Square(Cam.DistanceCm) + FMath::Square(Cam.AltitudeCm)) * 0.01,
                                Cam.AzimuthBaseDeg, Cam.FovDeg, OnScreenRatio * 100.f, SafeRatio * 100.f,
                                MinEdgeMarginCm * 0.01, MinSX, MaxSX, SpanX, FillRatio * 100.f, MinSY, MaxSY, LeftSX, RightSX);
                        }
                    }
                    else
                    {
                        // Hero View Terrain-Box Gate: zero naked outer map/terrain cut-off edges on AERIAL/TRACKSIDE too!
                        double HeroEdgeMarginCm = -1.0;
                        const bool bHeroInTerrain = ATourMenuStage::IsCameraFrustumInsideTerrainBounds(
                            Eye, Rot, Fov, Aspect, TerrainBoundsCm, *Survey, 2000.0, &HeroEdgeMarginCm, 1.0f);
                        TestTrue(*FString::Printf(TEXT("%s hero frustum inside rendered terrain box (margin=%.1fm >= 20m)"),
                            *SwayTag, HeroEdgeMarginCm * 0.01),
                            bHeroInTerrain && HeroEdgeMarginCm >= 2000.0);

                        // Hero View Gate: 100% of FocusStationsM & landmark inside strict Hero safe region,
                        // and >= 5% of total circuit spline visible inside strict Hero safe region.
                        for (int32 FIdx = 0; FIdx < Cam.FocusStationCount; ++FIdx)
                        {
                            const FVector FocusPt = Survey->At(Survey->SampleIndex(Survey->WrapStationCm(Cam.FocusStationsM[FIdx] * 100.0)));
                            float SX = 0.f, SY = 0.f, NdcX = 0.f, NdcY = 0.f;
                            double Depth = 0.0;
                            const bool bProj = ProjectWorldToCircuitSlate(Eye, Rot, Fov, Aspect, FocusPt, SX, SY, Depth, &NdcX, &NdcY);
                            const bool bInSafe = bProj && Depth > 100.0 && FMath::Abs(NdcX) <= 0.99f && FMath::Abs(NdcY) <= 0.99f
                                && IsPointInCircuitHeroSafeRegion(SX, SY, 8.0f);
                            TestTrue(*FString::Printf(TEXT("%s FocusStation[%d]=%.0fm inside Hero safe region (SX=%.0f SY=%.0f)"),
                                *SwayTag, FIdx, Cam.FocusStationsM[FIdx], SX, SY), bInSafe);
                        }

                        if (Cam.bHasFocusLandmark)
                        {
                            float SX = 0.f, SY = 0.f, NdcX = 0.f, NdcY = 0.f;
                            double Depth = 0.0;
                            const bool bProj = ProjectWorldToCircuitSlate(Eye, Rot, Fov, Aspect, Cam.FocusLandmarkCm, SX, SY, Depth, &NdcX, &NdcY);
                            const bool bInSafe = bProj && Depth > 100.0 && FMath::Abs(NdcX) <= 0.99f && FMath::Abs(NdcY) <= 0.99f
                                && IsPointInCircuitHeroSafeRegion(SX, SY, 8.0f);
                            TestTrue(*FString::Printf(TEXT("%s FocusLandmark inside Hero safe region (SX=%.0f SY=%.0f)"),
                                *SwayTag, SX, SY), bInSafe);
                        }

                        int32 TotalSpline = 0;
                        int32 VisibleSafe = 0;
                        for (int32 I = 0; I < N; I += SampleStep)
                        {
                            ++TotalSpline;
                            float SX = 0.f, SY = 0.f, NdcX = 0.f, NdcY = 0.f;
                            double Depth = 0.0;
                            if (ProjectWorldToCircuitSlate(Eye, Rot, Fov, Aspect, Survey->Line[I], SX, SY, Depth, &NdcX, &NdcY) &&
                                Depth > 100.0 && FMath::Abs(NdcX) <= 0.99f && FMath::Abs(NdcY) <= 0.99f &&
                                IsPointInCircuitHeroSafeRegion(SX, SY, 8.0f))
                            {
                                ++VisibleSafe;
                            }
                        }
                        const float VisPct = TotalSpline > 0 ? (100.f * float(VisibleSafe) / float(TotalSpline)) : 0.f;
                        TestTrue(*FString::Printf(TEXT("%s >= 5%% track spline visible in Hero safe region (got %.1f%%)"),
                            *SwayTag, VisPct), VisPct >= 5.0f);

                        if (FMath::IsNearlyZero(Sway))
                        {
                            UE_LOG(LogTemp, Display, TEXT("TOUR SHOWCASE HERO %s safeSpline=%.1f%% eyeZ=%.0fm"),
                                *CaseTag, VisPct, Eye.Z * 0.01);
                        }
                    }
                }
            }
        }
    }

    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuSchemeA2Test, "UnrealTour.Menu.SchemeA2",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuSchemeA2Test::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourUI;
    using namespace TourSettings;

    // 1. 5-tab top-level vertical rail geometry + separated bottom System Quit trigger (zero overlap).
    TestEqual(TEXT("Scheme A2 has 5 top-level nav tabs"), MenuA2::TopTabCount, 5);
    float PrevBottom = 0.f;
    for (int32 T = 0; T < MenuA2::TopTabCount; ++T)
    {
        const FArea R = LeftRailTabArea(T);
        TestTrue(*FString::Printf(TEXT("Rail tab %d strictly inside LeftNavRail width (109 px)"), T),
            R.X >= 0.f && R.X + R.W <= MenuA2::RailW + 0.1f && R.H >= 60.f);
        if (T > 0)
        {
            TestTrue(*FString::Printf(TEXT("Rail tab %d strictly below tab %d"), T, T - 1), R.Y >= PrevBottom);
        }
        PrevBottom = R.Y + R.H;
    }
    const FArea QuitR = LeftRailQuitArea();
    TestTrue(TEXT("Bottom System Quit trigger cleanly separated below 5th nav tab"),
        QuitR.Y > PrevBottom + 200.f && QuitR.Y + QuitR.H <= 900.f);

    // 2. Garage 0.87x gallery framing via 1.15f camera boom multiplier (never scales vehicle Actor).
    TestTrue(TEXT("GarageBoomMultiplier is 1.15f (~0.87x framing)"),
        FMath::IsNearlyEqual(ATourMenuStage::GarageBoomMultiplier, 1.15f, 1.e-4f) &&
        ATourMenuStage::GarageBoomMultiplier > ATourMenuStage::HomeBoomMultiplier);

    // 3. Top-Down (Overview) 2D minimap auto-hide contract + live frustum world->norm projection for ALL registered circuits.
    TestTrue(TEXT("Circuit 2D diagram visible on Orbit when Guide closed"), MenuA2::ShouldShowCircuitDiagram(EMapView::Orbit, false));
    TestTrue(TEXT("Circuit 2D diagram visible on Trackside when Guide closed"), MenuA2::ShouldShowCircuitDiagram(EMapView::Cinematic, false));
    TestFalse(TEXT("Circuit 2D diagram auto-hidden on TopDown (Overview)"), MenuA2::ShouldShowCircuitDiagram(EMapView::TopDown, false));
    TestFalse(TEXT("Circuit 2D diagram hidden while Guide drawer open"), MenuA2::ShouldShowCircuitDiagram(EMapView::Orbit, true));

    for (const TourTrackRegistry::FTourTrackDescriptor& Desc : TourTrackRegistry::All())
    {
        const TourTrackRegistry::ETourCircuitId Cid = Desc.CircuitId;
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
        FVector2D Norm0 = FVector2D::ZeroVector;
        TestTrue(*FString::Printf(TEXT("%s DiagramWorldToNorm maps S/F line inside [-0.6, 0.6]"), Desc.ShortName),
            DiagramWorldToNorm(Cid, FVector2D(Survey->Line[0].X, Survey->Line[0].Y), Norm0) &&
            FMath::Abs(Norm0.X) <= 0.65 && FMath::Abs(Norm0.Y) <= 0.65);

        const TArray<FVector2D>& Pts = DiagramPoints(Cid);
        TestTrue(*FString::Printf(TEXT("%s DiagramWorldToNorm matches DiagramPoints[0]"), Desc.ShortName),
            !Pts.IsEmpty() && FVector2D::Distance(Norm0, Pts[0]) < 1.e-4);
    }

    // 3b. Scalable CIRCUIT Track Tab Bar strictly bounded inside HeroTitleCard (X = 147..720) for N = 3, 4, 5, 6, 8.
    {
        TestEqual(TEXT("HeroTitleCard X == 147"), TourMenuSafeFrame::HeroTitleCard.X, 147.f);
        TestEqual(TEXT("HeroTitleCard W == 573"), TourMenuSafeFrame::HeroTitleCard.W, 573.f);
        TestEqual(TEXT("HeroTitleCard Right == 720"), TourMenuSafeFrame::HeroTitleCard.Right(), 720.f);

        for (const int32 N : {3, 4, 5, 6, 8})
        {
            TourMenuSafeFrame::FRect PrevArr, NextArr;
            const bool bHasArrows = TourMenuSafeFrame::ComputeCircuitTabArrowRects(N, PrevArr, NextArr);
            TestEqual(*FString::Printf(TEXT("N=%d arrows enabled iff N>=6"), N), bHasArrows, N >= 6);
            if (bHasArrows)
            {
                TestTrue(*FString::Printf(TEXT("N=%d PrevArrow inside HeroTitleCard"), N),
                    PrevArr.X >= TourMenuSafeFrame::HeroTitleCard.X - 0.01f &&
                    PrevArr.Right() <= TourMenuSafeFrame::HeroTitleCard.Right() + 0.01f);
                TestTrue(*FString::Printf(TEXT("N=%d NextArrow inside HeroTitleCard"), N),
                    NextArr.X >= TourMenuSafeFrame::HeroTitleCard.X - 0.01f &&
                    NextArr.Right() <= TourMenuSafeFrame::HeroTitleCard.Right() + 0.01f);
            }

            for (int32 Sel = 0; Sel < N; ++Sel)
            {
                int32 VisibleCount = 0;
                bool bSelectedVisible = false;
                float PrevRight = bHasArrows ? PrevArr.Right() : (TourMenuSafeFrame::HeroTitleCard.X - 1.f);
                for (int32 Idx = 0; Idx < N; ++Idx)
                {
                    const TourMenuSafeFrame::FCircuitTabRect R = TourMenuSafeFrame::ComputeCircuitTabRect(N, Sel, Idx);
                    if (!R.bVisible) continue;
                    ++VisibleCount;
                    if (Idx == Sel) bSelectedVisible = true;
                    TestTrue(*FString::Printf(TEXT("N=%d Sel=%d Tab %d inside HeroTitleCard [147..720]"), N, Sel, Idx),
                        R.X >= TourMenuSafeFrame::HeroTitleCard.X - 0.01f &&
                        R.Right() <= TourMenuSafeFrame::HeroTitleCard.Right() + 0.01f &&
                        R.Y >= TourMenuSafeFrame::HeroTitleCard.Y &&
                        R.Bottom() <= TourMenuSafeFrame::HeroTitleCard.Bottom());
                    TestTrue(*FString::Printf(TEXT("N=%d Sel=%d Tab %d does not overlap previous element"), N, Sel, Idx),
                        R.X > PrevRight);
                    if (bHasArrows)
                    {
                        TestTrue(*FString::Printf(TEXT("N=%d Sel=%d Tab %d strictly left of NextArrow"), N, Sel, Idx),
                            R.Right() < NextArr.X);
                    }
                    if (N == 4)
                    {
                        TestEqual(TEXT("N=4 equal tab width is 138 px"), R.W, 138.f);
                    }
                    PrevRight = R.Right();
                }
                TestEqual(*FString::Printf(TEXT("N=%d Sel=%d visible tab count"), N, Sel),
                    VisibleCount, (N <= 5) ? N : TourMenuSafeFrame::CircuitTabWindowSlots);
                TestTrue(*FString::Printf(TEXT("N=%d Sel=%d active track tab is always visible"), N, Sel), bSelectedVisible);
            }
        }
    }

    // 3c. Monza -90 deg unified 2D rotation, HOME silhouette vertical fit, 2D/3D L->R polarity & ray-preserving frustum clip.
    {
        const auto MonzaId = TourTrackRegistry::ETourCircuitId::MonzaGP;
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey = TourTrackRegistry::GetSurvey(MonzaId);
        const TArray<FVector2D>& MonzaPts = DiagramPoints(MonzaId);
        FVector2D MinP(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
        FVector2D MaxP(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
        for (const FVector2D& Pt : MonzaPts)
        {
            MinP = FVector2D::Min(MinP, Pt);
            MaxP = FVector2D::Max(MaxP, Pt);
        }
        const double SpanX = MaxP.X - MinP.X;
        const double SpanY = MaxP.Y - MinP.Y;
        TestTrue(TEXT("Monza -90 deg 2D diagram is horizontal (SpanX > SpanY * 1.5)"), SpanX > SpanY * 1.5);

        // Verify Parabolica (left) < Lesmo 2 (right) matches 3D Helicopter Overview L->R polarity.
        const FVector ParaWorld = MonzaSurvey->At(MonzaSurvey->SampleIndex(4860.0 * 100.0));
        const FVector Lesmo2World = MonzaSurvey->At(MonzaSurvey->SampleIndex(2456.0 * 100.0));
        FVector2D ParaNorm = FVector2D::ZeroVector, Lesmo2Norm = FVector2D::ZeroVector;
        TestTrue(TEXT("Monza Parabolica & Lesmo 2 DiagramWorldToNorm succeed"),
            DiagramWorldToNorm(MonzaId, FVector2D(ParaWorld.X, ParaWorld.Y), ParaNorm) &&
            DiagramWorldToNorm(MonzaId, FVector2D(Lesmo2World.X, Lesmo2World.Y), Lesmo2Norm));
        TestTrue(TEXT("Monza 2D diagram places Parabolica left of Lesmo 2 (matches 3D Overview polarity)"),
            ParaNorm.X < Lesmo2Norm.X - 0.5);

        // HOME silhouette (W = 150, center Y = 238) must sit cleanly inside Y = 176..294.
        const double HomeTopY = 238.0 + MinP.Y * 150.0;
        const double HomeBotY = 238.0 + MaxP.Y * 150.0;
        TestTrue(TEXT("Monza HOME 2D silhouette fits strictly inside Y = 176..294"),
            HomeTopY >= 176.0 && HomeBotY <= 294.0);

        // Ray-preserving frustum clip keeps clipped Eye inside box AND preserves viewing direction vector.
        const FVector2D Tgt(1417.5, 214.0);
        const FVector2D FarEye(1610.0, 42.0);
        const double BoxMinX = 1417.5 - 206.0 * 0.46;
        const double BoxMaxX = 1417.5 + 206.0 * 0.46;
        const double BoxMinY = 214.0 - 206.0 * 0.38;
        const double BoxMaxY = 214.0 + 206.0 * 0.38;
        const FVector2D ClippedEye = TourMenuSafeFrame::ClipSegmentToBox2D(Tgt, FarEye, BoxMinX, BoxMaxX, BoxMinY, BoxMaxY);
        TestTrue(TEXT("Ray-clipped Eye stays strictly inside card inner box"),
            ClippedEye.X >= BoxMinX - 1.e-4 && ClippedEye.X <= BoxMaxX + 1.e-4 &&
            ClippedEye.Y >= BoxMinY - 1.e-4 && ClippedEye.Y <= BoxMaxY + 1.e-4);
        const FVector2D OrigDir = (Tgt - FarEye).GetSafeNormal();
        const FVector2D ClippedDir = (Tgt - ClippedEye).GetSafeNormal();
        TestTrue(TEXT("Ray-clipped Eye preserves exact Target->Eye viewing ray direction"),
            FVector2D::DotProduct(OrigDir, ClippedDir) > 0.9999);
    }

    // 4. Credits has all 6 TourCredits.inl rows and Settings hides Reset/Apply actions on Credits tab.
    {
#include "TourCredits.inl"
        TestEqual(TEXT("TourCredits.inl exposes all 6 attribution rows"), int32(UE_ARRAY_COUNT(Entries)), 6);
        FTourSettings Defaults;
        ResetToDefaults(Defaults);
        FTourSettingsMenu MenuState;
        MenuState.Open(Defaults);
        TestEqual(TEXT("Settings exposes 7 categories (Bindings=5, Credits=6)"), CategoryCount, 7);
        TestEqual(TEXT("ECategory::Bindings == 5"), int32(ECategory::Bindings), 5);
        TestEqual(TEXT("ECategory::Credits == 6"), int32(ECategory::Credits), 6);
        TestTrue(TEXT("IsReadOnlyCategory(Bindings) == true"), IsReadOnlyCategory(ECategory::Bindings));
        TestTrue(TEXT("IsReadOnlyCategory(Credits) == true"), IsReadOnlyCategory(ECategory::Credits));

        MenuState.bDirty = true;
        MenuState.MoveCategory(int32(ECategory::Bindings) - MenuState.Category);
        TestEqual(TEXT("Bindings category has 0 editable setting rows"), MenuState.RowCount(), 0);
        TestFalse(TEXT("Bindings hides Reset Defaults action"), MenuState.IsActionEnabled(ESettingsActionButton::ResetDefaults));
        TestFalse(TEXT("Bindings hides Apply & Save action"), MenuState.IsActionEnabled(ESettingsActionButton::ApplyAndSave));
        TestTrue(TEXT("Bindings keeps Back action enabled"), MenuState.IsActionEnabled(ESettingsActionButton::Back));

        MenuState.MoveCategory(int32(ECategory::Credits) - MenuState.Category);
        TestEqual(TEXT("Credits category has 0 editable setting rows"), MenuState.RowCount(), 0);
        TestFalse(TEXT("Credits hides Reset Defaults action"), MenuState.IsActionEnabled(ESettingsActionButton::ResetDefaults));
        TestFalse(TEXT("Credits hides Apply & Save action"), MenuState.IsActionEnabled(ESettingsActionButton::ApplyAndSave));
    }

    // 5. 100% Feature Parity: all 47 Settings descriptors (including HUD 2.3B StandingsGapMode & SpectateBroadcastHud) preserved!
    TestEqual(TEXT("All 47 Settings descriptors intact"), TourSettings::Options().Num(), 47);
    const FOptionDef* CooldownDef = FindOption(ESettingId::ManualCooldownLap);
    TestNotNull(TEXT("ManualCooldownLap setting descriptor exists"), CooldownDef);
    if (CooldownDef)
    {
        TestEqual(TEXT("ManualCooldownLap belongs to Driving category"), CooldownDef->Category, ECategory::Driving);
        TestEqual(TEXT("ManualCooldownLap is Toggle"), CooldownDef->Kind, EOptionKind::Toggle);
    }

    // 6. All 7 horizontal Settings category tabs fit strictly inside Settings workspace without overlap.
    for (const bool bInMenu : {true, false})
    {
        const FArea W = SettingsWorkspaceArea(bInMenu);
        float PrevRight = -1.f;
        for (int32 C = 0; C < CategoryCount; ++C)
        {
            const FArea Tab = SettingsCategoryTabArea(C, bInMenu);
            TestTrue(*FString::Printf(TEXT("Settings cat %d (inMenu=%d) inside workspace"), C, bInMenu ? 1 : 0),
                Tab.X > W.X && Tab.X + Tab.W < W.X + W.W && Tab.W >= 150.f);
            if (PrevRight > 0.f)
            {
                TestTrue(TEXT("Settings category tabs do not overlap"), Tab.X >= PrevRight);
            }
            PrevRight = Tab.X + Tab.W;
        }
    }

    // 7. Bot Item 364: Verify TourInputBindingsData completeness, valid [0..1] pad anchors,
    //    zero invented Handbrake/Boost entries, and zero callout overlap/leader crossing in 1600x900!
    {
        using namespace TourBindings;
        const TArrayView<const FTourBindingEntry> Entries = GetAllBindings();
        TestTrue(TEXT("TourInputBindingsData exposes >= 20 real verified entries"), Entries.Num() >= 20);
        for (int32 I = 0; I < Entries.Num(); ++I)
        {
            const FTourBindingEntry& E = Entries[I];
            TestTrue(*FString::Printf(TEXT("Binding[%d] ActionEn non-empty"), I), E.ActionEn && *E.ActionEn);
            TestTrue(*FString::Printf(TEXT("Binding[%d] ActionZh non-empty"), I), E.ActionZh && *E.ActionZh);
            TestTrue(*FString::Printf(TEXT("Binding[%d] NoteEn non-empty"), I), E.NoteEn && *E.NoteEn);
            TestTrue(*FString::Printf(TEXT("Binding[%d] NoteZh non-empty"), I), E.NoteZh && *E.NoteZh);
            TestTrue(*FString::Printf(TEXT("Binding[%d] PadAnchorNorm within [0..1]"), I),
                E.PadAnchorNorm.X >= 0.f && E.PadAnchorNorm.X <= 1.f &&
                E.PadAnchorNorm.Y >= 0.f && E.PadAnchorNorm.Y <= 1.f);
            const FString EnLower = FString(E.ActionEn).ToLower();
            TestFalse(*FString::Printf(TEXT("Binding[%d] does not invent Handbrake"), I), EnLower.Contains(TEXT("handbrake")));
            TestFalse(*FString::Printf(TEXT("Binding[%d] does not invent Boost/Nitro"), I),
                EnLower.Contains(TEXT("boost")) || EnLower.Contains(TEXT("nitro")));
        }

        const TArrayView<const FGamepadCalloutSpec> Callouts = GetGamepadCallouts();
        TestEqual(TEXT("Gamepad schematic defines all 12 verified callouts"), Callouts.Num(), 12);
        const TArrayView<const FKeyboardMatrixRow> KbRows = GetKeyboardMatrixRows();
        TestTrue(TEXT("Keyboard matrix defines all 26 verified rows"), KbRows.Num() == 26);
        for (int32 I = 0; I < KbRows.Num(); ++I)
        {
            const FKeyboardMatrixRow& R = KbRows[I];
            TestTrue(*FString::Printf(TEXT("KeyboardRow[%d] EN/ZH non-empty"), I),
                R.ActionEn && *R.ActionEn && R.ActionZh && *R.ActionZh &&
                R.NoteEn && *R.NoteEn && R.NoteZh && *R.NoteZh &&
                R.KeysEn[0] && *R.KeysEn[0]);
        }

        auto SegmentsStrictlyCross = [](const FVector2D& A, const FVector2D& B, const FVector2D& C, const FVector2D& D) -> bool
        {
            auto Cross = [](const FVector2D& U, const FVector2D& V) { return U.X * V.Y - U.Y * V.X; };
            const FVector2D AB = B - A;
            const FVector2D CD = D - C;
            const double Denom = Cross(AB, CD);
            if (FMath::Abs(Denom) < 1e-6) return false;
            const double T = Cross(C - A, CD) / Denom;
            const double U = Cross(C - A, AB) / Denom;
            return T > 0.01 && T < 0.99 && U > 0.01 && U < 0.99;
        };

        for (const bool bInMenu : {true, false})
        {
            const FArea W = SettingsWorkspaceArea(bInMenu);
            const FCalloutRect PadR = ComputePadDiagramRect(W.X, W.W);
            TestTrue(TEXT("PadDiagramRect fits inside Bindings stage"),
                PadR.Inside(W.X, 222.f, W.W, 614.f));
            TestTrue(TEXT("PadDiagramRect preserves exact 1024x640 (1.6) aspect ratio"),
                FMath::IsNearlyEqual(PadR.W / PadR.H, 1024.f / 640.f, 0.001f));

            TArray<FCalloutRect> CardRects;
            TArray<TArray<FVector2D>> Leaders;
            for (int32 I = 0; I < Callouts.Num(); ++I)
            {
                const FGamepadCalloutSpec& CSpec = Callouts[I];
                TestTrue(*FString::Printf(TEXT("Callout[%d] anchor norm in [0..1]"), I),
                    CSpec.AnchorNorm.X >= 0.f && CSpec.AnchorNorm.X <= 1.f &&
                    CSpec.AnchorNorm.Y >= 0.f && CSpec.AnchorNorm.Y <= 1.f);
                TestTrue(*FString::Printf(TEXT("Callout[%d] Driving & Spectate EN/ZH non-empty"), I),
                    CSpec.DriveActionEn && *CSpec.DriveActionEn && CSpec.DriveActionZh && *CSpec.DriveActionZh &&
                    CSpec.SpecActionEn && *CSpec.SpecActionEn && CSpec.SpecActionZh && *CSpec.SpecActionZh);

                const FCalloutRect CR = ComputeCalloutCardRect(CSpec, W.X, W.W);
                TestTrue(*FString::Printf(TEXT("Callout[%d] card inside 1600x900 safe frame & stage"), I),
                    CR.Inside(0.f, 0.f, 1600.f, 900.f) && CR.Inside(W.X, 222.f, W.W, 578.f));
                TestFalse(*FString::Printf(TEXT("Callout[%d] card does not overlap controller diagram"), I),
                    CR.Intersects(PadR));
                for (int32 J = 0; J < CardRects.Num(); ++J)
                {
                    TestFalse(*FString::Printf(TEXT("Callout cards %d and %d do not overlap"), J, I),
                        CR.Intersects(CardRects[J]));
                }
                CardRects.Add(CR);

                TArray<FVector2D> Pts = ComputeCalloutLeaderPoints(CSpec, W.X, W.W);
                TestTrue(*FString::Printf(TEXT("Callout[%d] has valid leader polyline"), I), Pts.Num() >= 2);
                for (int32 J = 0; J < Leaders.Num(); ++J)
                {
                    const TArray<FVector2D>& PrevPts = Leaders[J];
                    for (int32 A = 0; A < Pts.Num() - 1; ++A)
                    {
                        for (int32 B = 0; B < PrevPts.Num() - 1; ++B)
                        {
                            TestFalse(*FString::Printf(TEXT("Leader lines %d and %d do not cross"), J, I),
                                SegmentsStrictlyCross(Pts[A], Pts[A + 1], PrevPts[B], PrevPts[B + 1]));
                        }
                    }
                }
                Leaders.Add(MoveTemp(Pts));
            }

            // Segmented switchers fit cleanly inside sub-bar without overlap
            const FArea Sub = SettingsBindingsSubBarArea(bInMenu);
            const FArea V0 = SettingsBindingsViewSegArea(0, bInMenu);
            const FArea V1 = SettingsBindingsViewSegArea(1, bInMenu);
            const FArea C0 = SettingsBindingsContextSegArea(0, bInMenu);
            const FArea C1 = SettingsBindingsContextSegArea(1, bInMenu);
            TestTrue(TEXT("Bindings segmented switchers fit inside sub-bar without overlap"),
                C0.X > Sub.X && C0.X + C0.W <= C1.X && C1.X + C1.W < V0.X &&
                V0.X + V0.W <= V1.X && V1.X + V1.W <= Sub.X + Sub.W);
        }
    }

    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuAtmosphereTest, "UnrealTour.Menu.Atmosphere",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourMenuAtmosphereTest::RunTest(const FString&)
{
    using namespace TourMenu;
    using namespace TourAtmosphere;
    using namespace TourMenuSafeFrame;

    const FString Dir = MenuTestDir() / TEXT("Atmosphere");
    const FString UserPath = Dir / TEXT("MainMenu.ini");
    IFileManager::Get().DeleteDirectory(*Dir, false, true);

    const ETourLanguage SavedLang = TourLoc::GetLanguage();

    // 1. Exhaustive 24-hour local clock mapping + out-of-range fallback + CI determinism guard.
    for (int32 Hour = 0; Hour <= 23; ++Hour)
    {
        const ETourResolvedTimeOfDay Expected = (Hour >= 5 && Hour <= 10)
            ? ETourResolvedTimeOfDay::Morning
            : (Hour >= 11 && Hour <= 15)
                ? ETourResolvedTimeOfDay::Noon
                : ETourResolvedTimeOfDay::Dusk;
        TestEqual(*FString::Printf(TEXT("Local hour %d maps deterministically"), Hour),
            ResolveLocalHourToTimeOfDay(Hour), Expected);
    }
    TestEqual(TEXT("Out-of-range hour -1 falls back to Noon"), ResolveLocalHourToTimeOfDay(-1), ETourResolvedTimeOfDay::Noon);
    TestEqual(TEXT("Out-of-range hour 24 falls back to Noon"), ResolveLocalHourToTimeOfDay(24), ETourResolvedTimeOfDay::Noon);

    {
        const FTourResolvedAtmosphere DetAuto = ResolveAtmosphere(
            { ETourTimeOfDaySetting::Auto, ETourWeather::Clear }, /*LocalHour24=*/3, /*bDeterministicAuto=*/true);
        TestTrue(TEXT("Deterministic Auto guard forces Noon even at 03:00"),
            DetAuto.TimeOfDay == ETourResolvedTimeOfDay::Noon && DetAuto.bDeterministicFallback && DetAuto.bResolvedFromAuto);

        const FTourResolvedAtmosphere MockAuto = ResolveAtmosphereNow(
            { ETourTimeOfDaySetting::Auto, ETourWeather::Cloudy },
            TEXT("-RenderOffscreen -unattended -TourMenuShot=shot.png -TourMockLocalHour=8"));
        TestTrue(TEXT("-TourMockLocalHour=8 overrides deterministic Auto fallback to Morning"),
            MockAuto.TimeOfDay == ETourResolvedTimeOfDay::Morning && MockAuto.Weather == ETourWeather::Cloudy &&
            MockAuto.bResolvedFromAuto && !MockAuto.bDeterministicFallback && MockAuto.LocalHourUsed == 8);

        const FTourResolvedAtmosphere ManualDusk = ResolveAtmosphereNow(
            { ETourTimeOfDaySetting::Dusk, ETourWeather::Overcast },
            TEXT("-RenderOffscreen -unattended -TourSmoke"));
        TestTrue(TEXT("Explicit Manual Dusk + Overcast bypasses Auto fallback"),
            ManualDusk.TimeOfDay == ETourResolvedTimeOfDay::Dusk && ManualDusk.Weather == ETourWeather::Overcast &&
            !ManualDusk.bResolvedFromAuto && !ManualDusk.bDeterministicFallback);
    }

    // 2. MainMenu.ini round-trip persistence across ALL 8x3 = 24 ETourWeather x ETourTireCompoundSetting
    //    combinations plus all 4 ETourTimeOfDaySetting values.
    const FConfigValues ShippedDefaults = ReadConfigFile(DefaultMenuConfigPath());
    TestEqual(TEXT("Shipped DefaultMenu.ini TimeOfDay=auto"), ShippedDefaults.TimeOfDay, FString(TEXT("auto")));
    TestEqual(TEXT("Shipped DefaultMenu.ini Weather=clear"), ShippedDefaults.Weather, FString(TEXT("clear")));
    TestEqual(TEXT("Shipped DefaultMenu.ini TireCompound=auto"), ShippedDefaults.TireCompound, FString(TEXT("auto")));

    // CI Noon + Clear + Slick determinism gate under DefaultMenu.ini + deterministic auto fallback.
    {
        FMenuState DetDefault;
        ResolveConfig(DetDefault, ShippedDefaults, FConfigValues(), FConfigValues(), nullptr,
            TEXT("-NullRHI -unattended -nosplash -TourSmoke"));
        TestEqual(TEXT("CI default TimeOfDaySetting=Auto"), DetDefault.TimeOfDaySetting, ETourTimeOfDaySetting::Auto);
        TestEqual(TEXT("CI default resolved TimeOfDay=Noon"), EffectiveResolvedTimeOfDay(DetDefault), ETourResolvedTimeOfDay::Noon);
        TestEqual(TEXT("CI default Weather=Clear"), DetDefault.Weather, ETourWeather::Clear);
        TestEqual(TEXT("CI default TireCompound=Auto"), DetDefault.TireCompound, ETourTireCompoundSetting::Auto);
        TestEqual(TEXT("CI default starting compound=Slick"), EffectiveStartingTireCompound(DetDefault), ETourTireCompound::Slick);
        TestEqual(TEXT("CI default WeatherSeed=1"), DetDefault.WeatherSeed, TourAtmosphere::DefaultWeatherSeed);
        TestFalse(TEXT("CI default Clear + Auto has no tire mismatch"), IsTireCompoundMismatch(DetDefault));

        // Dynamic weather initial state is bit-deterministic for the same seed.
        FMenuState DynA, DynB;
        SetWeather(DynA, ETourWeather::Dynamic);
        SetWeather(DynB, ETourWeather::Dynamic);
        SetWeatherSeed(DynA, 1u);
        SetWeatherSeed(DynB, 1u);
        TestEqual(TEXT("Dynamic seed=1 initial weather deterministic"),
            EffectiveResolvedWeatherState(DynA), EffectiveResolvedWeatherState(DynB));
        TestEqual(TEXT("Dynamic seed=1 starting tire deterministic"),
            EffectiveStartingTireCompound(DynA), EffectiveStartingTireCompound(DynB));
    }

    for (int32 W = 0; W < int32(ETourWeather::Count); ++W)
    {
        for (int32 C = 0; C < int32(ETourTireCompoundSetting::Count); ++C)
        {
            const ETourTimeOfDaySetting Tod = ETourTimeOfDaySetting((W + C) % int32(ETourTimeOfDaySetting::Count));
            FMenuState Saved;
            SetTimeOfDay(Saved, Tod, TEXT("-TourMockLocalHour=8"));
            SetWeather(Saved, ETourWeather(W));
            SetTireCompound(Saved, ETourTireCompoundSetting(C));
            TestTrue(TEXT("WriteUserConfig succeeds for 8x3 weather x tire combo"), WriteUserConfig(UserPath, Saved, TEXT("")));
            const FConfigValues Reloaded = ReadConfigFile(UserPath);
            TestEqual(TEXT("Reloaded TimeOfDay id matches"), Reloaded.TimeOfDay, FString(TourAtmosphere::TimeOfDaySettingId(Tod)));
            TestEqual(TEXT("Reloaded Weather id matches"), Reloaded.Weather, FString(TourAtmosphere::WeatherId(ETourWeather(W))));
            TestEqual(TEXT("Reloaded TireCompound id matches"), Reloaded.TireCompound, FString(TourAtmosphere::TireCompoundSettingId(ETourTireCompoundSetting(C))));

            FMenuState Restored;
            ResolveConfig(Restored, ShippedDefaults, Reloaded, FConfigValues(), nullptr, TEXT("-TourMockLocalHour=8"));
            TestEqual(TEXT("Restored TimeOfDaySetting matches"), Restored.TimeOfDaySetting, Tod);
            TestEqual(TEXT("Restored Weather matches"), Restored.Weather, ETourWeather(W));
            TestEqual(TEXT("Restored TireCompound matches"), Restored.TireCompound, ETourTireCompoundSetting(C));
        }
    }

    // 3. Legacy INI fallback: v2 & v1 files omitting TimeOfDay/Weather/TireCompound safely default to auto/clear/auto.
    {
        FConfigValues LegacyV2;
        LegacyV2.ConfigVersion = TEXT("2");
        LegacyV2.Vehicle = TEXT("huracan-gt3");
        LegacyV2.Track = TEXT("spa-francorchamps-gp");
        FMenuState ResolvedV2;
        ResolveConfig(ResolvedV2, ShippedDefaults, LegacyV2, FConfigValues(), nullptr, TEXT("-TourMockLocalHour=8"));
        TestEqual(TEXT("Legacy v2 INI without TimeOfDay defaults to Auto"), ResolvedV2.TimeOfDaySetting, ETourTimeOfDaySetting::Auto);
        TestEqual(TEXT("Legacy v2 INI without Weather defaults to Clear"), ResolvedV2.Weather, ETourWeather::Clear);
        TestEqual(TEXT("Legacy v2 INI without TireCompound defaults to Auto"), ResolvedV2.TireCompound, ETourTireCompoundSetting::Auto);
        TestEqual(TEXT("Legacy v2 INI with -TourMockLocalHour=8 resolves Auto to Morning"), ResolvedV2.ResolvedAutoTimeOfDay, ETourResolvedTimeOfDay::Morning);

        FConfigValues LegacyV1;
        LegacyV1.ConfigVersion = TEXT("1");
        LegacyV1.RaceMode = TEXT("solo");
        FMenuState ResolvedV1;
        ResolveConfig(ResolvedV1, ShippedDefaults, LegacyV1, FConfigValues(), nullptr, TEXT("-TourMockLocalHour=19"));
        TestEqual(TEXT("Legacy v1 INI without TimeOfDay defaults to Auto"), ResolvedV1.TimeOfDaySetting, ETourTimeOfDaySetting::Auto);
        TestEqual(TEXT("Legacy v1 INI without Weather defaults to Clear"), ResolvedV1.Weather, ETourWeather::Clear);
        TestEqual(TEXT("Legacy v1 INI without TireCompound defaults to Auto"), ResolvedV1.TireCompound, ETourTireCompoundSetting::Auto);
        TestEqual(TEXT("Legacy v1 INI with -TourMockLocalHour=19 resolves Auto to Dusk"), ResolvedV1.ResolvedAutoTimeOfDay, ETourResolvedTimeOfDay::Dusk);
    }

    // 4. Precedence: Default < User < CLI (including TireCompound, WeatherRate, WeatherSeed) + -TourMockLocalHour=8.
    {
        FConfigValues UserLayer;
        UserLayer.ConfigVersion = TEXT("2");
        UserLayer.TimeOfDay = TEXT("dusk");
        UserLayer.Weather = TEXT("cloudy");
        UserLayer.TireCompound = TEXT("wet");

        // User beats Default when CLI is empty.
        FMenuState UserWins;
        ResolveConfig(UserWins, ShippedDefaults, UserLayer, FConfigValues());
        TestEqual(TEXT("User TimeOfDay overrides Default"), UserWins.TimeOfDaySetting, ETourTimeOfDaySetting::Dusk);
        TestEqual(TEXT("User Weather overrides Default"), UserWins.Weather, ETourWeather::Cloudy);
        TestEqual(TEXT("User TireCompound overrides Default"), UserWins.TireCompound, ETourTireCompoundSetting::Wet);

        // CLI beats User across all new rain/tire/rate/seed flags.
        const FConfigValues CliLayer = CliConfigFrom(
            TEXT("-TourTimeOfDay=morning -TourWeather=dry-to-rain -TourTireCompound=slick -TourWeatherRate=2x -TourWeatherSeed=42"));
        FMenuState CliWins;
        ResolveConfig(CliWins, ShippedDefaults, UserLayer, CliLayer);
        TestEqual(TEXT("CLI TimeOfDay overrides User"), CliWins.TimeOfDaySetting, ETourTimeOfDaySetting::Morning);
        TestEqual(TEXT("CLI Weather overrides User (dry-to-rain)"), CliWins.Weather, ETourWeather::DryToRain);
        TestEqual(TEXT("CLI TireCompound overrides User (slick)"), CliWins.TireCompound, ETourTireCompoundSetting::Slick);
        TestEqual(TEXT("CLI WeatherRate parsed (2x)"), CliWins.WeatherRate, ETourWeatherRate::Rate2x);
        TestEqual(TEXT("CLI WeatherSeed parsed (42)"), CliWins.WeatherSeed, 42u);

        // CLI -TourTimeOfDay=auto -TourMockLocalHour=8 overrides User dusk -> Auto · Morning.
        const TCHAR* MockAutoCmd = TEXT("-TourTimeOfDay=auto -TourWeather=heavy-rain -TourTireCompound=auto -TourMockLocalHour=8");
        const FConfigValues CliMockAuto = CliConfigFrom(MockAutoCmd);
        FMenuState MockAutoState;
        ResolveConfig(MockAutoState, ShippedDefaults, UserLayer, CliMockAuto, nullptr, MockAutoCmd);
        TestEqual(TEXT("CLI auto overrides User dusk"), MockAutoState.TimeOfDaySetting, ETourTimeOfDaySetting::Auto);
        TestEqual(TEXT("CLI -TourMockLocalHour=8 resolves Auto to Morning"), MockAutoState.ResolvedAutoTimeOfDay, ETourResolvedTimeOfDay::Morning);
        TestEqual(TEXT("EffectiveResolvedTimeOfDay returns Morning"), EffectiveResolvedTimeOfDay(MockAutoState), ETourResolvedTimeOfDay::Morning);
        TestEqual(TEXT("CLI HeavyRain + Auto resolves starting tire to Wet"), EffectiveStartingTireCompound(MockAutoState), ETourTireCompound::Wet);

        // Invalid CLI values are safely ignored without clobbering valid User config.
        const FConfigValues BadCli = CliConfigFrom(
            TEXT("-TourTimeOfDay=midnight -TourWeather=blizzard -TourTireCompound=ultrasoft -TourWeatherRate=99x"));
        FMenuState SafeFromBadCli;
        ResolveConfig(SafeFromBadCli, ShippedDefaults, UserLayer, BadCli);
        TestEqual(TEXT("Invalid CLI TimeOfDay preserves User value"), SafeFromBadCli.TimeOfDaySetting, ETourTimeOfDaySetting::Dusk);
        TestEqual(TEXT("Invalid CLI Weather preserves User value"), SafeFromBadCli.Weather, ETourWeather::Cloudy);
        TestEqual(TEXT("Invalid CLI TireCompound preserves User value"), SafeFromBadCli.TireCompound, ETourTireCompoundSetting::Wet);
    }

    // 5. Bilingual EN & zh-CN labels: all 8 weather states, all tire compounds & mismatch hints.
    auto CheckCleanString = [this](const TCHAR* Name, const FString& S)
    {
        TestFalse(*FString::Printf(TEXT("%s non-empty"), Name), S.IsEmpty());
        TestFalse(*FString::Printf(TEXT("%s contains no replacement '?' garble"), Name), S.Contains(TEXT("?")));
        TestFalse(*FString::Printf(TEXT("%s contains no U+FFFD replacement char"), Name), S.Contains(TEXT("\uFFFD")));
    };

    TourLoc::SetLanguage(ETourLanguage::English);
    TestEqual(TEXT("EN TimeOfDay row label"), TimeOfDayRowLabel(), FString(TEXT("Time of Day")));
    TestEqual(TEXT("EN Weather row label"), WeatherRowLabel(), FString(TEXT("Weather")));
    TestEqual(TEXT("EN TireCompound row label"), TireCompoundRowLabel(), FString(TEXT("Tire Compound")));
    TestEqual(TEXT("EN TimeOfDay compact prefix"), TimeOfDayCompactPrefix(), FString(TEXT("TIME")));
    TestEqual(TEXT("EN Weather compact prefix"), WeatherCompactPrefix(), FString(TEXT("WX")));
    TestEqual(TEXT("EN Auto static label"), TimeOfDayStaticLabel(ETourTimeOfDaySetting::Auto), FString(TEXT("Auto (Local)")));
    TestEqual(TEXT("EN Auto · Morning"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Auto, ETourResolvedTimeOfDay::Morning), FString(TEXT("Auto \u00B7 Morning")));
    TestEqual(TEXT("EN Auto · Noon"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Auto, ETourResolvedTimeOfDay::Noon), FString(TEXT("Auto \u00B7 Noon")));
    TestEqual(TEXT("EN Auto · Dusk"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Auto, ETourResolvedTimeOfDay::Dusk), FString(TEXT("Auto \u00B7 Dusk")));
    TestEqual(TEXT("EN Morning"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Morning, ETourResolvedTimeOfDay::Noon), FString(TEXT("Morning")));
    TestEqual(TEXT("EN Noon"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Noon, ETourResolvedTimeOfDay::Morning), FString(TEXT("Noon")));
    TestEqual(TEXT("EN Dusk"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Dusk, ETourResolvedTimeOfDay::Morning), FString(TEXT("Dusk")));
    TestEqual(TEXT("EN Clear"), WeatherLabel(ETourWeather::Clear), FString(TEXT("Clear")));
    TestEqual(TEXT("EN Cloudy"), WeatherLabel(ETourWeather::Cloudy), FString(TEXT("Cloudy")));
    TestEqual(TEXT("EN Overcast"), WeatherLabel(ETourWeather::Overcast), FString(TEXT("Overcast")));
    TestEqual(TEXT("EN LightRain"), WeatherLabel(ETourWeather::LightRain), FString(TEXT("Light Rain")));
    TestEqual(TEXT("EN HeavyRain"), WeatherLabel(ETourWeather::HeavyRain), FString(TEXT("Heavy Rain")));
    TestEqual(TEXT("EN DryToRain"), WeatherLabel(ETourWeather::DryToRain), FString(TEXT("Dry \u2192 Rain")));
    TestEqual(TEXT("EN RainToDry"), WeatherLabel(ETourWeather::RainToDry), FString(TEXT("Rain \u2192 Dry")));
    TestEqual(TEXT("EN Dynamic"), WeatherLabel(ETourWeather::Dynamic), FString(TEXT("Dynamic")));
    TestEqual(TEXT("EN Auto · Slick"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Auto, ETourWeather::Clear), FString(TEXT("Auto \u00B7 Slick")));
    TestEqual(TEXT("EN Auto · Wet"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Auto, ETourWeather::HeavyRain), FString(TEXT("Auto \u00B7 Wet")));
    TestEqual(TEXT("EN Slick"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Slick, ETourWeather::Clear), FString(TEXT("Slick")));
    TestEqual(TEXT("EN Wet"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Wet, ETourWeather::Clear), FString(TEXT("Wet")));
    TestEqual(TEXT("EN Slick on Wet hint"), TireCompoundMismatchHint(ETourTireCompoundSetting::Slick, ETourWeather::HeavyRain), FString(TEXT("Slick on Wet")));
    TestEqual(TEXT("EN Wet on Dry hint"), TireCompoundMismatchHint(ETourTireCompoundSetting::Wet, ETourWeather::Clear), FString(TEXT("Wet on Dry")));
    TestTrue(TEXT("EN Auto on HeavyRain has no mismatch hint"), TireCompoundMismatchHint(ETourTireCompoundSetting::Auto, ETourWeather::HeavyRain).IsEmpty());
    TestEqual(TEXT("EN FocusLabel(TimeOfDay)"), FocusLabel(EFocus::TimeOfDay), FString(TEXT("Time of Day")));
    TestEqual(TEXT("EN FocusLabel(Weather)"), FocusLabel(EFocus::Weather), FString(TEXT("Weather")));
    TestEqual(TEXT("EN FocusLabel(TireCompound)"), FocusLabel(EFocus::TireCompound), FString(TEXT("Tire Compound")));

    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    TestEqual(TEXT("ZH TimeOfDay row label"), TimeOfDayRowLabel(), FString(TEXT("\u65F6\u6BB5")));
    TestEqual(TEXT("ZH Weather row label"), WeatherRowLabel(), FString(TEXT("\u5929\u6C14")));
    TestEqual(TEXT("ZH TireCompound row label"), TireCompoundRowLabel(), FString(TEXT("\u8F6E\u80CE\u914D\u65B9")));
    TestEqual(TEXT("ZH TimeOfDay compact prefix"), TimeOfDayCompactPrefix(), FString(TEXT("\u65F6\u6BB5")));
    TestEqual(TEXT("ZH Weather compact prefix"), WeatherCompactPrefix(), FString(TEXT("\u5929\u6C14")));
    TestEqual(TEXT("ZH Auto static label"), TimeOfDayStaticLabel(ETourTimeOfDaySetting::Auto), FString(TEXT("\u81EA\u52A8 (\u672C\u5730\u65F6\u95F4)")));
    TestEqual(TEXT("ZH Auto · Morning"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Auto, ETourResolvedTimeOfDay::Morning), FString(TEXT("\u81EA\u52A8 \u00B7 \u65E9\u6668")));
    TestEqual(TEXT("ZH Auto · Noon"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Auto, ETourResolvedTimeOfDay::Noon), FString(TEXT("\u81EA\u52A8 \u00B7 \u4E2D\u5348")));
    TestEqual(TEXT("ZH Auto · Dusk"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Auto, ETourResolvedTimeOfDay::Dusk), FString(TEXT("\u81EA\u52A8 \u00B7 \u9EC4\u660F")));
    TestEqual(TEXT("ZH Morning"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Morning, ETourResolvedTimeOfDay::Noon), FString(TEXT("\u65E9\u6668")));
    TestEqual(TEXT("ZH Noon"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Noon, ETourResolvedTimeOfDay::Morning), FString(TEXT("\u4E2D\u5348")));
    TestEqual(TEXT("ZH Dusk"), TimeOfDayDisplayLabel(ETourTimeOfDaySetting::Dusk, ETourResolvedTimeOfDay::Morning), FString(TEXT("\u9EC4\u660F")));
    TestEqual(TEXT("ZH Clear"), WeatherLabel(ETourWeather::Clear), FString(TEXT("\u6674\u5929")));
    TestEqual(TEXT("ZH Cloudy"), WeatherLabel(ETourWeather::Cloudy), FString(TEXT("\u591A\u4E91")));
    TestEqual(TEXT("ZH Overcast"), WeatherLabel(ETourWeather::Overcast), FString(TEXT("\u9634\u5929")));
    TestEqual(TEXT("ZH LightRain"), WeatherLabel(ETourWeather::LightRain), FString(TEXT("\u5C0F\u96E8")));
    TestEqual(TEXT("ZH HeavyRain"), WeatherLabel(ETourWeather::HeavyRain), FString(TEXT("\u66B4\u96E8")));
    TestEqual(TEXT("ZH DryToRain"), WeatherLabel(ETourWeather::DryToRain), FString(TEXT("\u6674\u8F6C\u96E8")));
    TestEqual(TEXT("ZH RainToDry"), WeatherLabel(ETourWeather::RainToDry), FString(TEXT("\u96E8\u8F6C\u6674")));
    TestEqual(TEXT("ZH Dynamic"), WeatherLabel(ETourWeather::Dynamic), FString(TEXT("\u52A8\u6001\u5929\u6C14")));
    TestEqual(TEXT("ZH Auto · Slick"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Auto, ETourWeather::Clear), FString(TEXT("\u81EA\u52A8 \u00B7 \u5E72\u80CE")));
    TestEqual(TEXT("ZH Auto · Wet"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Auto, ETourWeather::HeavyRain), FString(TEXT("\u81EA\u52A8 \u00B7 \u96E8\u80CE")));
    TestEqual(TEXT("ZH Slick"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Slick, ETourWeather::Clear), FString(TEXT("\u70ED\u7194\u5E72\u80CE")));
    TestEqual(TEXT("ZH Wet"), TireCompoundDisplayLabel(ETourTireCompoundSetting::Wet, ETourWeather::Clear), FString(TEXT("\u96E8\u80CE")));
    TestEqual(TEXT("ZH Slick on Wet hint"), TireCompoundMismatchHint(ETourTireCompoundSetting::Slick, ETourWeather::HeavyRain), FString(TEXT("\u5E72\u80CE\u914D\u6E7F\u5730")));
    TestEqual(TEXT("ZH Wet on Dry hint"), TireCompoundMismatchHint(ETourTireCompoundSetting::Wet, ETourWeather::Clear), FString(TEXT("\u96E8\u80CE\u914D\u5E72\u5730")));
    TestEqual(TEXT("ZH FocusLabel(TimeOfDay)"), FocusLabel(EFocus::TimeOfDay), FString(TEXT("\u65F6\u6BB5")));
    TestEqual(TEXT("ZH FocusLabel(Weather)"), FocusLabel(EFocus::Weather), FString(TEXT("\u5929\u6C14")));
    TestEqual(TEXT("ZH FocusLabel(TireCompound)"), FocusLabel(EFocus::TireCompound), FString(TEXT("\u8F6E\u80CE\u914D\u65B9")));

    // 5b. Font-width overflow gate: 0 shrink & 0 ellipsis across EN and zh-CN on
    //     CircuitWeatherStepper (MaxW=150 px), CircuitTimeOfDayStepper (MaxW=142 px),
    //     HomeRowWeather (MaxW=152 px), and HomeRowTireCompound (MaxW=152 px).
    {
        constexpr float CircuitPrefixW = 50.f;
        constexpr float CircuitPadW = 44.f;
        constexpr float CircuitWxMaxW = CircuitWeatherStepper.W - CircuitPrefixW - CircuitPadW;     // 150.f
        constexpr float CircuitTodMaxW = CircuitTimeOfDayStepper.W - CircuitPrefixW - CircuitPadW;  // 142.f
        constexpr float HomeStepperMaxW = HomeStepperW - 52.f;                                      // 152.f
        TestTrue(TEXT("CircuitWeatherStepper text MaxW == 150 px"), FMath::IsNearlyEqual(CircuitWxMaxW, 150.f, 0.01f));
        TestTrue(TEXT("CircuitTimeOfDayStepper text MaxW == 142 px"), FMath::IsNearlyEqual(CircuitTodMaxW, 142.f, 0.01f));
        TestTrue(TEXT("Home stepper text MaxW == 152 px"), FMath::IsNearlyEqual(HomeStepperMaxW, 152.f, 0.01f));

        auto EstimateProportionalWidthPx = [](const FString& Str, float PtSize) -> float
        {
            const float PxEm = PtSize * (96.f / 72.f);
            float Total = 0.f;
            for (const TCHAR Ch : Str)
            {
                const uint32 Cp = static_cast<uint32>(Ch);
                if ((Cp >= 0x2E80u && Cp <= 0x9FFFu) || (Cp >= 0xF900u && Cp <= 0xFAFFu) || (Cp >= 0xFF00u && Cp <= 0xFFEFu))
                {
                    Total += PxEm * 1.05f;
                }
                else if (Ch == TEXT(' ') || Ch == TEXT('\u00B7') || Ch == TEXT('i') || Ch == TEXT('l') || Ch == TEXT('t') || Ch == TEXT('r'))
                {
                    Total += PxEm * 0.38f;
                }
                else
                {
                    Total += PxEm * 0.64f;
                }
            }
            return Total;
        };

        auto VerifyFitsWithoutShrink = [&](const TCHAR* Context, const FString& Text, float PtSize, float MaxW)
        {
            const float EstW = EstimateProportionalWidthPx(Text, PtSize);
            TestTrue(*FString::Printf(TEXT("%s '%s' estWidth %.1f <= MaxW %.1f (0 shrink / 0 ellipsis)"),
                Context, *Text, EstW, MaxW), EstW <= MaxW);
            if (FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer())
            {
                const TSharedRef<FSlateFontMeasure> Measure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
                const FSlateFontInfo Font = TourLoc::MakeSlateFont(PtSize, FName(TEXT("Bold")));
                const float MeasuredW = float(Measure->Measure(Text, Font).X);
                TestTrue(*FString::Printf(TEXT("%s '%s' FSlateFontMeasure %.1f <= MaxW %.1f (0 shrink / 0 ellipsis)"),
                    Context, *Text, MeasuredW, MaxW), MeasuredW <= MaxW);
            }
        };

        for (const ETourLanguage Lang : { ETourLanguage::English, ETourLanguage::SimplifiedChinese })
        {
            TourLoc::SetLanguage(Lang);
            for (int32 W = 0; W < int32(ETourWeather::Count); ++W)
            {
                const FString WxStr = WeatherLabel(ETourWeather(W));
                CheckCleanString(TEXT("WeatherLabel"), WxStr);
                if (Lang == ETourLanguage::English)
                {
                    TestTrue(*FString::Printf(TEXT("EN WeatherLabel '%s' <= 10 chars"), *WxStr), WxStr.Len() <= 10);
                }
                else
                {
                    TestTrue(*FString::Printf(TEXT("ZH WeatherLabel '%s' <= 4 chars"), *WxStr), WxStr.Len() <= 4);
                }
                VerifyFitsWithoutShrink(TEXT("CircuitWeatherStepper"), WxStr, 12.f, CircuitWxMaxW);
                VerifyFitsWithoutShrink(TEXT("HomeRowWeather"), WxStr, 13.f, HomeStepperMaxW);
            }
            for (int32 T = 0; T < int32(ETourTimeOfDaySetting::Count); ++T)
            {
                for (int32 R = 0; R < int32(ETourResolvedTimeOfDay::Count); ++R)
                {
                    const FString TodStr = TimeOfDayDisplayLabel(ETourTimeOfDaySetting(T), ETourResolvedTimeOfDay(R));
                    CheckCleanString(TEXT("TimeOfDayDisplayLabel"), TodStr);
                    VerifyFitsWithoutShrink(TEXT("CircuitTimeOfDayStepper"), TodStr, 12.f, CircuitTodMaxW);
                    VerifyFitsWithoutShrink(TEXT("HomeRowTimeOfDay"), TodStr, 13.f, HomeStepperMaxW);
                }
            }
            for (int32 C = 0; C < int32(ETourTireCompoundSetting::Count); ++C)
            {
                for (const ETourWeather SampleWx : { ETourWeather::Clear, ETourWeather::HeavyRain })
                {
                    const FString TireStr = TireCompoundDisplayLabel(ETourTireCompoundSetting(C), SampleWx);
                    CheckCleanString(TEXT("TireCompoundDisplayLabel"), TireStr);
                    VerifyFitsWithoutShrink(TEXT("HomeRowTireCompound"), TireStr, 13.f, HomeStepperMaxW);
                }
            }
            for (int32 T = 0; T < int32(ETourTimeOfDaySetting::Count); ++T)
            {
                for (int32 W = 0; W < int32(ETourWeather::Count); ++W)
                {
                    FMenuState S;
                    S.TimeOfDaySetting = ETourTimeOfDaySetting(T);
                    S.ResolvedAutoTimeOfDay = ETourResolvedTimeOfDay::Morning;
                    S.Weather = ETourWeather(W);
                    CheckCleanString(TEXT("AtmosphereSummaryTag"), AtmosphereSummaryTag(S));
                }
            }
        }
    }
    TourLoc::SetLanguage(SavedLang);

    // 6. State focus cycling via AdjustFocus / ActivateFocus (wrap-around forward & backward).
    {
        FMenuState State;
        SetFocus(State, EFocus::TimeOfDay);
        TestEqual(TEXT("Default TimeOfDaySetting is Auto"), State.TimeOfDaySetting, ETourTimeOfDaySetting::Auto);
        TestTrue(TEXT("AdjustFocus +1 cycles Auto -> Morning"), AdjustFocus(State, 1) && State.TimeOfDaySetting == ETourTimeOfDaySetting::Morning);
        TestTrue(TEXT("AdjustFocus +1 cycles Morning -> Noon"), AdjustFocus(State, 1) && State.TimeOfDaySetting == ETourTimeOfDaySetting::Noon);
        TestTrue(TEXT("AdjustFocus +1 cycles Noon -> Dusk"), AdjustFocus(State, 1) && State.TimeOfDaySetting == ETourTimeOfDaySetting::Dusk);
        TestEqual(TEXT("ActivateFocus cycles Dusk -> Auto"), ActivateFocus(State), EMenuCommand::Changed);
        TestEqual(TEXT("Wrapped back to Auto"), State.TimeOfDaySetting, ETourTimeOfDaySetting::Auto);
        TestTrue(TEXT("AdjustFocus -1 wraps Auto -> Dusk"), AdjustFocus(State, -1) && State.TimeOfDaySetting == ETourTimeOfDaySetting::Dusk);

        SetFocus(State, EFocus::Weather);
        TestEqual(TEXT("Default Weather is Clear"), State.Weather, ETourWeather::Clear);
        TestTrue(TEXT("AdjustFocus +1 cycles Clear -> Cloudy"), AdjustFocus(State, 1) && State.Weather == ETourWeather::Cloudy);
        TestTrue(TEXT("AdjustFocus +1 cycles Cloudy -> Overcast"), AdjustFocus(State, 1) && State.Weather == ETourWeather::Overcast);
        TestTrue(TEXT("AdjustFocus +1 cycles Overcast -> LightRain"), AdjustFocus(State, 1) && State.Weather == ETourWeather::LightRain);
        TestTrue(TEXT("AdjustFocus +1 cycles LightRain -> HeavyRain"), AdjustFocus(State, 1) && State.Weather == ETourWeather::HeavyRain);
        TestTrue(TEXT("AdjustFocus +1 cycles HeavyRain -> DryToRain"), AdjustFocus(State, 1) && State.Weather == ETourWeather::DryToRain);
        TestTrue(TEXT("AdjustFocus +1 cycles DryToRain -> RainToDry"), AdjustFocus(State, 1) && State.Weather == ETourWeather::RainToDry);
        TestTrue(TEXT("AdjustFocus +1 cycles RainToDry -> Dynamic"), AdjustFocus(State, 1) && State.Weather == ETourWeather::Dynamic);
        TestEqual(TEXT("ActivateFocus wraps Dynamic -> Clear"), ActivateFocus(State), EMenuCommand::Changed);
        TestEqual(TEXT("Wrapped back to Clear"), State.Weather, ETourWeather::Clear);
        TestTrue(TEXT("AdjustFocus -1 wraps Clear -> Dynamic"), AdjustFocus(State, -1) && State.Weather == ETourWeather::Dynamic);

        SetFocus(State, EFocus::TireCompound);
        TestEqual(TEXT("Default TireCompound is Auto"), State.TireCompound, ETourTireCompoundSetting::Auto);
        TestTrue(TEXT("AdjustFocus +1 cycles Auto -> Slick"), AdjustFocus(State, 1) && State.TireCompound == ETourTireCompoundSetting::Slick);
        TestTrue(TEXT("AdjustFocus +1 cycles Slick -> Wet"), AdjustFocus(State, 1) && State.TireCompound == ETourTireCompoundSetting::Wet);
        TestEqual(TEXT("ActivateFocus wraps Wet -> Auto"), ActivateFocus(State), EMenuCommand::Changed);
        TestEqual(TEXT("Wrapped back to Auto"), State.TireCompound, ETourTireCompoundSetting::Auto);
        TestTrue(TEXT("AdjustFocus -1 wraps Auto -> Wet"), AdjustFocus(State, -1) && State.TireCompound == ETourTireCompoundSetting::Wet);
    }

    // 7. Scheme A2 HOME 7-row + Summary + CTA zero-overlap geometry & Toast horizontal isolation.
    {
        auto RectsOverlap = [](const FRect& A, const FRect& B) -> bool
        {
            return A.X < B.Right() && A.Right() > B.X && A.Y < B.Bottom() && A.Bottom() > B.Y;
        };
        auto RectInside = [](const FRect& Inner, const FRect& Outer) -> bool
        {
            return Inner.X >= Outer.X - 0.01f && Inner.Y >= Outer.Y - 0.01f &&
                   Inner.Right() <= Outer.Right() + 0.01f && Inner.Bottom() <= Outer.Bottom() + 0.01f;
        };

        TestTrue(TEXT("HomeRowH == 44 px"), FMath::IsNearlyEqual(HomeRowH, 44.f, 0.01f));
        TestTrue(TEXT("HomeRowTireCompound spans Y=628..672"),
            FMath::IsNearlyEqual(HomeRowTireCompound.Y, 628.f, 0.01f) &&
            FMath::IsNearlyEqual(HomeRowTireCompound.Bottom(), 672.f, 0.01f));
        TestTrue(TEXT("HomeSummaryLine spans Y=688..710 (36 px clear above CTA)"),
            FMath::IsNearlyEqual(HomeSummaryLine.Y, 688.f, 0.01f) &&
            FMath::IsNearlyEqual(HomeSummaryLine.Bottom(), 710.f, 0.01f) &&
            FMath::IsNearlyEqual(HomeStartCta.Y - HomeSummaryLine.Bottom(), 36.f, 0.01f));

        const FRect HomeColumn{ HomeColX, 102.f, HomeColW, 718.f }; // X=1158..1555, Y=102..820
        const FRect HomeBlocks[] = {
            HomeCircuitPreview,
            HomeRaceModeBar,
            HomeRowLaps,
            HomeRowAICount,
            HomeRowDifficulty,
            HomeRowAILineup,
            HomeRowTimeOfDay,
            HomeRowWeather,
            HomeRowTireCompound,
            HomeSummaryLine,
            HomeStartCta
        };
        for (int32 I = 0; I < UE_ARRAY_COUNT(HomeBlocks); ++I)
        {
            TestTrue(*FString::Printf(TEXT("HOME block[%d] inside [1158..1555, 102..820]"), I),
                RectInside(HomeBlocks[I], HomeColumn));
            if (I > 0)
            {
                TestTrue(*FString::Printf(TEXT("HOME block[%d] strictly at or below block[%d]"), I, I - 1),
                    HomeBlocks[I].Y >= HomeBlocks[I - 1].Bottom());
                TestFalse(*FString::Printf(TEXT("HOME block[%d] does not overlap block[%d]"), I, I - 1),
                    RectsOverlap(HomeBlocks[I], HomeBlocks[I - 1]));
            }
        }
        TestTrue(TEXT("AiTriggerChip matches HomeRowAILineup 1:1 (Y=496..540)"),
            AiTriggerChip.X == HomeRowAILineup.X && AiTriggerChip.Y == HomeRowAILineup.Y &&
            AiTriggerChip.W == HomeRowAILineup.W && AiTriggerChip.H == HomeRowAILineup.H &&
            FMath::IsNearlyEqual(AiTriggerChip.Y, 496.f, 0.01f) &&
            FMath::IsNearlyEqual(AiTriggerChip.Bottom(), 540.f, 0.01f));
        const FRect StatusToast{ 540.f, 690.f, 520.f, 34.f };
        TestTrue(TEXT("Status Toast horizontally isolated from HOME right column (>= 98 px)"),
            HomeColX - StatusToast.Right() >= 98.f);

        // 8. Scheme A2 CIRCUIT BottomSessionDock steppers: exact 236 + 10 + 244 geometry,
        //    100% inside BottomSessionDock, zero overlap with camera bar / confirm CTA / Guide drawer.
        TestTrue(TEXT("CircuitTimeOfDayStepper == {1065, 732, 236, 34}"),
            CircuitTimeOfDayStepper.X == 1065.f && CircuitTimeOfDayStepper.Y == 732.f &&
            CircuitTimeOfDayStepper.W == 236.f && CircuitTimeOfDayStepper.H == 34.f);
        TestTrue(TEXT("CircuitWeatherStepper == {1311, 732, 244, 34}"),
            CircuitWeatherStepper.X == 1311.f && CircuitWeatherStepper.Y == 732.f &&
            CircuitWeatherStepper.W == 244.f && CircuitWeatherStepper.H == 34.f);
        TestTrue(TEXT("CircuitTimeOfDayStepper 100% inside BottomSessionDock"),
            RectInside(CircuitTimeOfDayStepper, BottomSessionDock));
        TestTrue(TEXT("CircuitWeatherStepper 100% inside BottomSessionDock"),
            RectInside(CircuitWeatherStepper, BottomSessionDock));
        TestFalse(TEXT("Circuit TimeOfDay & Weather steppers do not overlap"),
            RectsOverlap(CircuitTimeOfDayStepper, CircuitWeatherStepper));
        TestTrue(TEXT("Circuit TimeOfDay & Weather steppers have 10 px gap"),
            FMath::IsNearlyEqual(CircuitWeatherStepper.X - CircuitTimeOfDayStepper.Right(), 10.f, 0.1f));
        TestFalse(TEXT("Circuit steppers do not overlap BottomConfirmCta"),
            RectsOverlap(CircuitTimeOfDayStepper, BottomConfirmCta) || RectsOverlap(CircuitWeatherStepper, BottomConfirmCta));
        TestFalse(TEXT("Circuit steppers do not overlap RightCameraCard"),
            RectsOverlap(CircuitTimeOfDayStepper, RightCameraCard) || RectsOverlap(CircuitWeatherStepper, RightCameraCard));
        TestFalse(TEXT("Circuit Guide drawer does not overlap bottom atmosphere steppers"),
            RectsOverlap(CircuitGuideDrawer, CircuitTimeOfDayStepper) || RectsOverlap(CircuitGuideDrawer, CircuitWeatherStepper));
        TestTrue(TEXT("Circuit Guide drawer leaves crisp 10 px gap above bottom dock steppers"),
            FMath::IsNearlyEqual(CircuitTimeOfDayStepper.Y - CircuitGuideDrawer.Bottom(), 10.f, 0.1f));

        // Pillar 1 Top-Down safe region strictly intact (Y < 732 - 16 = 716 remains 100% open across right side).
        TestTrue(TEXT("Pillar 1 Overview safe region open above bottom dock (X=1350, Y=700)"),
            IsPointInCircuitOverviewSafeRegion(1350.f, 700.f, 16.f));
        TestFalse(TEXT("BottomSessionDock atmosphere row stays excluded from Overview safe region (X=1350, Y=748)"),
            IsPointInCircuitOverviewSafeRegion(1350.f, 748.f, 16.f));
    }

    IFileManager::Get().DeleteDirectory(*Dir, false, true);
    return !HasAnyErrors();
}

#endif
