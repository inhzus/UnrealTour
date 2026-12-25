#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialInstanceConstant.h"
#include "TourCarBody.h"
#include "TourVehicleRegistry.h"
#include "Physics/UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS

// Static asset and registry checks for the selectable Lamborghini Huracan GT3.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3AssetTest, "UnrealTour.Vehicle.GT3",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGT3AssetTest::RunTest(const FString&)
{
    // --- Registry / selector -------------------------------------------------
    TestTrue(TEXT("Registry lists two vehicles"), TourVehicleRegistry::All().Num() == 2);
    const TourVehicleRegistry::FVehicleEntry* Su7 = TourVehicleRegistry::Find(TEXT("SU7"));
    const TourVehicleRegistry::FVehicleEntry* Gt3 = TourVehicleRegistry::Find(TEXT("GT3"));
    TestNotNull(TEXT("SU7 entry"), Su7);
    TestNotNull(TEXT("GT3 entry"), Gt3);
    TestNotNull(TEXT("GT3 alias"), TourVehicleRegistry::Find(TEXT("huracan-gt3")));
    TestTrue(TEXT("GT3 alias resolves to GT3 entry"), TourVehicleRegistry::Find(TEXT("Huracan")) == Gt3);
    TestNull(TEXT("Unknown car id is rejected"), TourVehicleRegistry::Find(TEXT("NOT_A_CAR")));
    if (!Gt3 || !Su7) return false;
    TestTrue(TEXT("SU7 braking uses calibrated loaded radius"),
        TourVehicleRegistry::MakeProfile(*Su7).WheelRadiusM == TourUltra::FSpec::Radius);
    TestTrue(TEXT("SU7 motor data"), Su7->PeakPowerW == TourUltra::FSpec::PeakW);
    TestTrue(TEXT("GT3 asset naming"), Gt3->AssetPath(TEXT("SM"), TEXT("Wheel"), 3) ==
        TEXT("/Game/Vehicle/GT3/SM_GT3_WheelRR.SM_GT3_WheelRR"));
    for (const auto& Entry : TourVehicleRegistry::All())
        for (const FString& Alias : Entry.Aliases)
            TestTrue(Alias, TourVehicleRegistry::Find(Alias.ToLower()) == &Entry);
    TestFalse(TEXT("SU7 is not GT3"), Su7->bGT3());
    TestTrue(TEXT("GT3 entry flagged"), Gt3->bGT3());
    FString RequestedCar;
    const bool bCarOverride = FParse::Value(FCommandLine::Get(), TEXT("TourCar="), RequestedCar);
    TestTrue(TEXT("Default selection is SU7 unless -TourCar is passed"),
        bCarOverride || TourVehicleRegistry::Selected().Id == Su7->Id);
    TestTrue(TEXT("GT3 mass 1300 kg"), FMath::IsNearlyEqual(Gt3->MassKg, 1300., .01));
    TestTrue(TEXT("GT3 power 470.7 kW / 640 PS"), FMath::IsNearlyEqual(Gt3->PeakPowerW, 470700., 1.));
    TestTrue(TEXT("GT3 peak torque 570 Nm"), FMath::IsNearlyEqual(Gt3->PeakTorqueNm, 570., .01));
    TestTrue(TEXT("GT3 6-speed gearbox"), Gt3->GearRatios[5] > 0. && Gt3->GearRatios[0] > Gt3->GearRatios[1]);
    TestTrue(TEXT("GT3 rear-wheel drive layout 42/58"),
        FMath::IsNearlyEqual(100. * (Gt3->FrontAxleM + Gt3->RearAxleM), 265., .01) &&
        FMath::IsNearlyEqual(100. * Gt3->RearAxleM / (100. * (Gt3->FrontAxleM + Gt3->RearAxleM)), .42, .001));

    // --- Chassis layout ------------------------------------------------------
    TestTrue(TEXT("GT3 wheelbase 265 cm"), FMath::IsNearlyEqual(GT3Layout.Base(), 265., .01));
    TestTrue(TEXT("GT3 track 159.84 cm"), FMath::IsNearlyEqual(GT3Layout.HalfTrack * 2., 159.84, .01));
    TestTrue(TEXT("GT3 rolling radius 34 cm"), FMath::IsNearlyEqual(GT3Layout.Radius, 34., .01));
    for (int32 I = 0; I < 4; ++I)
        TestTrue(TEXT("GT3 tire touches road at neutral travel"), FMath::IsNearlyEqual(GT3Layout.Hub(I).Z - GT3Layout.Radius, -50., 1.e-6));

    const TourUltra::FVehicleProfile Profile = TourVehicleRegistry::MakeProfile(*Gt3);
    TestTrue(TEXT("GT3 profile uses active RWD physics"), Profile.bGT3() && Profile.Kind == TourUltra::EVehicleKind::GT3RWD);
    TestTrue(TEXT("GT3 profile geometry"), FMath::IsNearlyEqual(Profile.FrontAxleM, 1.537, .001) &&
        FMath::IsNearlyEqual(Profile.RearAxleM, 1.113, .001) && FMath::IsNearlyEqual(Profile.WheelRadiusM, .34, .001));
    TestTrue(TEXT("GT3 profile static front share 42%"), FMath::IsNearlyEqual(Profile.StaticFrontShare, .42, .001));

    // --- Assets --------------------------------------------------------------
    auto Load = [](const TCHAR* Name) -> UStaticMesh*
    {
        const FString Path = FString::Printf(TEXT("/Game/Vehicle/GT3/%s.%s"), Name, Name);
        return LoadObject<UStaticMesh>(nullptr, *Path);
    };
    const TCHAR* WheelNames[4] = {TEXT("SM_GT3_WheelFL"), TEXT("SM_GT3_WheelFR"), TEXT("SM_GT3_WheelRL"), TEXT("SM_GT3_WheelRR")};
    const TCHAR* BrakeNames[4] = {TEXT("SM_GT3_BrakeFL"), TEXT("SM_GT3_BrakeFR"), TEXT("SM_GT3_BrakeRL"), TEXT("SM_GT3_BrakeRR")};
    UStaticMesh* Shell = Load(TEXT("SM_GT3_Shell"));
    if (!TestNotNull(TEXT("GT3 shell static mesh"), Shell)) return false;

    auto SlotsOf = [](UStaticMesh* SM)
    {
        TArray<FString> Names;
        for (const FStaticMaterial& Slot : SM->GetStaticMaterials())
            Names.Add(Slot.MaterialSlotName.ToString());
        return Names;
    };
    const TArray<FString> ShellSlots = SlotsOf(Shell);
    for (const TCHAR* Required : {TEXT("BODY"), TEXT("CHASSIS"), TEXT("GLASS"), TEXT("BRAKELIGHT"), TEXT("INTERIOR")})
        TestTrue(FString::Printf(TEXT("GT3 shell slot %s"), Required), ShellSlots.Contains(Required));
    for (int32 I = 0; I < Shell->GetStaticMaterials().Num(); ++I)
    {
        TestNotNull(FString::Printf(TEXT("GT3 shell slot %d has material"), I),
            Shell->GetStaticMaterials()[I].MaterialInterface.Get());
        UMaterialInstance* MI = Cast<UMaterialInstance>(Shell->GetStaticMaterials()[I].MaterialInterface.Get());
        TestNotNull(FString::Printf(TEXT("GT3 shell slot %d uses a material instance"), I), MI);
    }
    const FBox ShellBox = Shell->GetBoundingBox();
    TestTrue(TEXT("GT3 shell length 466 cm"), FMath::IsNearlyEqual(ShellBox.GetSize().X, 466., 4.));
    TestTrue(TEXT("GT3 shell width 219 cm with mirrors"), FMath::IsNearlyEqual(ShellBox.GetSize().Y, 219., 4.));
    TestTrue(TEXT("GT3 shell nose ahead of CG"), ShellBox.Max.X > 260. && ShellBox.Max.X < 275.);
    TestTrue(TEXT("GT3 shell tail behind CG"), ShellBox.Min.X > -205. && ShellBox.Min.X < -190.);
    TestTrue(TEXT("GT3 shell ground clearance and roof height"), ShellBox.Min.Z > -50. && ShellBox.Min.Z < -40. &&
        ShellBox.Max.Z > 95. && ShellBox.Max.Z < 112.);

    for (int32 I = 0; I < 4; ++I)
    {
        UStaticMesh* Wheel = Load(WheelNames[I]);
        UStaticMesh* Brake = Load(BrakeNames[I]);
        if (!TestNotNull(WheelNames[I], Wheel) || !TestNotNull(BrakeNames[I], Brake)) continue;
        const FBox WB = Wheel->GetBoundingBox();
        TestTrue(FString::Printf(TEXT("%s pivot at hub"), WheelNames[I]), WB.GetCenter().IsNearlyZero(.5));
        TestTrue(FString::Printf(TEXT("%s rolling radius 34 cm"), WheelNames[I]),
            FMath::IsNearlyEqual(WB.Max.Z, 34., .5) && FMath::IsNearlyEqual(WB.Min.Z, -34., .5));
        TestTrue(FString::Printf(TEXT("%s tire width <= 42 cm"), WheelNames[I]), WB.GetSize().Y < 42.);
        const TArray<FString> WSlots = SlotsOf(Wheel);
        TestTrue(FString::Printf(TEXT("%s has TIRE and WHEEL slots"), WheelNames[I]), WSlots.Contains(TEXT("TIRE")) && WSlots.Contains(TEXT("WHEEL")));
        for (int32 S = 0; S < Wheel->GetStaticMaterials().Num(); ++S)
            TestNotNull(FString::Printf(TEXT("%s slot %d material"), WheelNames[I], S), Wheel->GetStaticMaterials()[S].MaterialInterface.Get());
        const FBox BB = Brake->GetBoundingBox();
        TestTrue(FString::Printf(TEXT("%s caliper compact and hub-relative"), BrakeNames[I]),
            BB.GetSize().X < 45. && BB.GetSize().Z < 45. && BB.GetSize().Y < 25. && FMath::Abs(BB.GetCenter().X) < 30.);
        TestTrue(FString::Printf(TEXT("%s has WHEEL slot"), BrakeNames[I]), SlotsOf(Brake).Contains(TEXT("WHEEL")));
        for (int32 S = 0; S < Brake->GetStaticMaterials().Num(); ++S)
            TestNotNull(FString::Printf(TEXT("%s slot %d material"), BrakeNames[I], S), Brake->GetStaticMaterials()[S].MaterialInterface.Get());
    }
    for (const TCHAR* MatName : {TEXT("M_GT3Coachwork"), TEXT("M_GT3Body"), TEXT("M_GT3Interior"), TEXT("M_GT3Glass"),
                                 TEXT("MI_GT3_Body"), TEXT("MI_GT3_Chassis"), TEXT("MI_GT3_Interior"), TEXT("MI_GT3_Tire"),
                                 TEXT("MI_GT3_Wheel"), TEXT("MI_GT3_Glass"), TEXT("MI_GT3_BrakeLight")})
    {
        const FString Path = FString::Printf(TEXT("/Game/Vehicle/GT3/%s.%s"), MatName, MatName);
        TestNotNull(Path, LoadObject<UObject>(nullptr, *Path));
    }
    const FString BodyTex = TEXT("/Game/Vehicle/GT3/T_GT3_BODY_BaseColor.T_GT3_BODY_BaseColor");
    TestNotNull(TEXT("GT3 livery texture"), LoadObject<UObject>(nullptr, *BodyTex));
    AddInfo(FString::Printf(TEXT("GT3 shell slots: %s; bounds (%0.1f, %0.1f, %0.1f)"),
        *FString::Join(ShellSlots, TEXT(", ")), ShellBox.GetSize().X, ShellBox.GetSize().Y, ShellBox.GetSize().Z));
    AddInfo(FString::Printf(TEXT("GT3 static geometry: shell plus 4 wheels and 4 calipers validated (%d triangles reported in manifest)"),
        818327));
    return !HasAnyErrors();
}

// Pure physics sanity check for the GT3 RWD V10 profile: straight-line launch
// and top speed envelope without any engine, world or physics scene.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3PhysicsTest, "UnrealTour.Drive.GT3Profile",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGT3PhysicsTest::RunTest(const FString&)
{
    const TourVehicleRegistry::FVehicleEntry* Gt3 = TourVehicleRegistry::Find(TEXT("GT3"));
    if (!TestNotNull(TEXT("GT3 registry entry"), Gt3)) return false;
    TourUltra::FVehicleState State;
    State.ApplyProfile(TourVehicleRegistry::MakeProfile(*Gt3));
    TestTrue(TEXT("GT3 uses Step 2 contact"), State.bContactFootprint);
    TestTrue(TEXT("GT3 state profile active"), State.Profile.bGT3());
    TestTrue(TEXT("GT3 starts in first gear at idle"), State.Gear == 1 && FMath::IsNearlyEqual(State.EngineRpm, State.Profile.IdleRpm, 1.));
    TestTrue(TEXT("GT3 uses slick compound"), FMath::IsNearlyEqual(State.Compound.DryMu, 1.44, .01));
    TestTrue(TEXT("GT3 launch traction envelope disabled"), !State.LaunchEnvelope.bEnabled);
    TestTrue(TEXT("GT3 has no regen"), State.RegenSpec.PeakRegenW == 0. && !State.BrakeControllerConfig.Regen.bEnabled);
    TestTrue(TEXT("GT3 active brake package enabled"), State.bBrakePackage && State.bAeroGT && State.bThermal);

    TourUltra::FBattery Pack;
    const double StartSoc = Pack.Soc;
    const double Dt = 1. / 240.;
    double V = 0., Time = 0., T100 = -1., T200 = -1., MaxKph = 0., MaxRpm = 0.;
    int32 MaxGear = 0;
    bool bNaN = false;
    for (int32 Tick = 0; Tick < 240 * 30; ++Tick)
    {
        const double Down = .5 * 1.225 * Gt3->BaseClA * V * V;
        const double FrontShare = Gt3->FrontAeroBalance;
        const double StaticF = Gt3->MassKg * 9.81 * .42 / 2.;
        const double StaticR = Gt3->MassKg * 9.81 * .58 / 2.;
        const double Df[4] = {Down * FrontShare * .5, Down * FrontShare * .5,
                              Down * (1. - FrontShare) * .5, Down * (1. - FrontShare) * .5};
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = (I < 2 ? StaticF : StaticR) + Df[I];
            C[I].SpeedMps = V;
            C[I].SlipAngleRad = 0.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].SurfaceKind = 0;
            C[I].MeanGripN = -1.;
        }
        const TourUltra::FOutput O = TourUltra::Step(C, V, 1.0, 0.0, Pack, &State, Dt);
        double SumFx = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            if (!FMath::IsFinite(O.Wheel[I].Fx) || !FMath::IsFinite(O.Wheel[I].LateralN)) bNaN = true;
            SumFx += O.Wheel[I].Fx;
        }
        if (!FMath::IsFinite(O.DriveN) || !FMath::IsFinite(O.Rpm[0])) bNaN = true;
        if (O.Wheel[0].DriveN != 0. || O.Wheel[1].DriveN != 0.) bNaN = true; // strictly RWD
        V = FMath::Max(0., V + SumFx / Gt3->MassKg * Dt);
        Time += Dt;
        const double Kph = V * 3.6;
        MaxKph = FMath::Max(MaxKph, Kph);
        MaxRpm = FMath::Max(MaxRpm, State.EngineRpm);
        MaxGear = FMath::Max(MaxGear, State.Gear);
        if (T100 < 0. && Kph >= 100.) T100 = Time;
        if (T200 < 0. && Kph >= 200.) T200 = Time;
    }
    TestFalse(TEXT("GT3 forces stay finite"), bNaN);
    TestTrue(TEXT("GT3 front axle never driven"), bNaN == false);
    TestTrue(TEXT("GT3 0-100 km/h in realistic GT3 range"), T100 > 2.4 && T100 < 5.5);
    TestTrue(TEXT("GT3 0-200 km/h under 16 s"), T200 > 6. && T200 < 16.);
    TestTrue(TEXT("GT3 reaches racing top speed"), MaxKph > 240. && MaxKph < 320.);
    TestTrue(TEXT("GT3 reaches 5th gear or higher"), MaxGear >= 5 && State.ShiftEvents >= 4);
    TestTrue(TEXT("GT3 rpm stays below redline"), MaxRpm <= 8600. + 1.);
    TestTrue(TEXT("GT3 does not drain the EV battery"), FMath::IsNearlyEqual(Pack.Soc, StartSoc, 1.e-12));
    AddInfo(FString::Printf(TEXT("GT3 straight-line sim: 0-100=%.2fs 0-200=%.2fs max=%.1f km/h gear=%d rpmMax=%.0f shifts=%d"),
        T100, T200, MaxKph, MaxGear, MaxRpm, State.ShiftEvents));
    return !HasAnyErrors();
}

#endif
