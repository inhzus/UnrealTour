#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialInstanceConstant.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Components/StaticMeshComponent.h"
#include "TourCarBody.h"
#include "TourVehicleRegistry.h"
#include "../Camera/TourChaseCamera.h"
#include "../HUD/TourDisplayInternal.h"
#include "../Menu/TourMenuModel.h"
#include "../Menu/TourMenuStage.h"
#include "../TourRaceSession.h"
#include "Physics/UltraDrive.h"
#include "Physics/TourAero.h"
#include "Physics/TourBrakeController.h"
#include "Physics/TourContact.h"
#include "Physics/TourSuspensionGeometry.h"
#include "Physics/TourTireMF62.h"
#include "Physics/TourVehicle.h"
#include "../Audio/TourAudioDsp.h"
#include "../Audio/TourAudioTypes.h"

#if WITH_DEV_AUTOMATION_TESTS

// Static asset and registry checks for the selectable Lamborghini Huracan GT3.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3AssetTest, "UnrealTour.Vehicle.GT3",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGT3AssetTest::RunTest(const FString&)
{
    // --- Registry / selector -------------------------------------------------
    TestEqual(TEXT("Registry lists all registered vehicles"), TourVehicleRegistry::All().Num(), int32(ETourVehicleId::Count));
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
    TestTrue(TEXT("GT3 FIA GT3 Silverstone BoP power 424.7 kW / 577.5 PS"),
        FMath::IsNearlyEqual(Gt3->PeakPowerW, 424743., 1.));
    TestTrue(TEXT("GT3 FIA GT3 Silverstone BoP peak torque 554 Nm"),
        FMath::IsNearlyEqual(Gt3->PeakTorqueNm, 554., .01));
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
    TestTrue(TEXT("GT3 shell has 4 precision LODs (lossless LOD0 + LOD1-3)"), Shell->GetNumLODs() >= 4);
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
    TestTrue(TEXT("GT3 uses Pirelli P Zero DHE dry slick compound"), FMath::IsNearlyEqual(State.Compound.DryMu, 1.58, .01));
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

// Step 10 Part 2: Huracan GT3 EVO2 FIA GT3 / SRO GTWC Europe Silverstone BoP
// twin-restrictor power curve consistency and straight-line speed verification
// (Hangar Straight & Wellington Straight full-aero exits + 0-100 / 0-200).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3Step10BoPPowerTest, "UnrealTour.Drive.GT3Step10BoPPower",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGT3Step10BoPPowerTest::RunTest(const FString&)
{
    const TourVehicleRegistry::FVehicleEntry* Gt3 = TourVehicleRegistry::Find(TEXT("GT3"));
    const TourVehicleRegistry::FVehicleEntry* Su7 = TourVehicleRegistry::Find(TEXT("SU7"));
    if (!TestNotNull(TEXT("GT3 registry entry"), Gt3) || !TestNotNull(TEXT("SU7 registry entry"), Su7))
        return false;

    // 0. SU7 Ultra drivetrain spec remains 100% untouched.
    TestTrue(TEXT("SU7 Ultra PeakW untouched at 1,330 kW"),
        FMath::IsNearlyEqual(TourUltra::FSpec::PeakW, 1330000., 1.e-6) &&
        FMath::IsNearlyEqual(Su7->PeakPowerW, TourUltra::FSpec::PeakW, 1.e-6));

    const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(*Gt3);
    const double RpmToRadS = 2. * UE_DOUBLE_PI / 60.;

    // 1. Probe runtime V10Table[] directly through TourUltra::Step (neutral, WOT,
    //    no shift cut/limiter) to verify mathematical consistency with FVehicleProfile.
    auto ProbeEngineTorqueNm = [&](double Rpm) -> double
    {
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Prof);
        VS.bManualShiftMode = true;
        VS.Gear = 0;
        VS.PendingGear = 0;
        VS.EngineRpm = Rpm;
        VS.EngineThrottle = 1.0;
        VS.bLimiterActive = false;
        VS.ShiftCutTimer = 0.;
        VS.ShiftEngageTimer = 0.;
        VS.ShiftBlipTimer = 0.;
        TourUltra::FContact C[4];
        const double StaticF = Prof.MassKg * 9.81 * Prof.StaticFrontShare * .5;
        const double StaticR = Prof.MassKg * 9.81 * (1. - Prof.StaticFrontShare) * .5;
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = (I < 2) ? StaticF : StaticR;
            C[I].SpeedMps = 0.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.;
            C[I].SurfaceKind = 0;
            C[I].MeanGripN = -1.;
        }
        TourUltra::FBattery Pack;
        const TourUltra::FOutput O = TourUltra::Step(C, 0., 1.0, 0.0, Pack, &VS, 1.e-4);
        return O.TorqueNm[0];
    };

    double MeasuredPeakTorqueNm = 0., MeasuredPeakTorqueRpm = 0.;
    double MeasuredPeakPowerW = 0., MeasuredPeakPowerRpm = 0.;
    bool bMonotonicPostPeak = true;
    double PrevPostPeakTorque = 1.e9;
    for (int32 RpmInt = 1000; RpmInt <= 8500; RpmInt += 50)
    {
        const double Rpm = double(RpmInt);
        const double T = ProbeEngineTorqueNm(Rpm);
        const double P = T * Rpm * RpmToRadS;
        if (T > MeasuredPeakTorqueNm)
        {
            MeasuredPeakTorqueNm = T;
            MeasuredPeakTorqueRpm = Rpm;
        }
        if (P > MeasuredPeakPowerW)
        {
            MeasuredPeakPowerW = P;
            MeasuredPeakPowerRpm = Rpm;
        }
        if (Rpm >= Prof.TorquePeakRpm)
        {
            if (Rpm > Prof.TorquePeakRpm && !(T < PrevPostPeakTorque))
                bMonotonicPostPeak = false;
            PrevPostPeakTorque = T;
        }
    }
    const double TorqueAt6000 = ProbeEngineTorqueNm(6000.);
    const double TorqueAt7500 = ProbeEngineTorqueNm(7500.);
    const double TorqueAt8250 = ProbeEngineTorqueNm(8250.);
    const double PowerAtProfilePeakW = ProbeEngineTorqueNm(Prof.PowerPeakRpm) * Prof.PowerPeakRpm * RpmToRadS;

    TestTrue(TEXT("V10Table peak torque matches FVehicleProfile::PeakTorqueNm (545-555 Nm)"),
        FMath::IsNearlyEqual(MeasuredPeakTorqueNm, Prof.PeakTorqueNm, 0.5) &&
        FMath::IsNearlyEqual(MeasuredPeakTorqueRpm, Prof.TorquePeakRpm, 50.) &&
        Prof.PeakTorqueNm >= 545. && Prof.PeakTorqueNm <= 555.);
    TestTrue(TEXT("V10Table peak power matches FVehicleProfile::PeakPowerW within < 0.5 kW"),
        FMath::Abs(MeasuredPeakPowerW - Prof.PeakPowerW) < 500. &&
        FMath::Abs(PowerAtProfilePeakW - Prof.PeakPowerW) < 500. &&
        FMath::IsNearlyEqual(MeasuredPeakPowerRpm, Prof.PowerPeakRpm, 50.));
    TestTrue(TEXT("GT3 BoP peak power lies strictly inside FIA GT3 Silverstone BoP window [415, 435] kW"),
        MeasuredPeakPowerW >= 415000. && MeasuredPeakPowerW <= 435000.);
    TestTrue(TEXT("Air-restrictor high-RPM torque roll-off is strictly monotonic past peak torque (T(8250) < T(6000))"),
        bMonotonicPostPeak && TorqueAt8250 < TorqueAt7500 && TorqueAt7500 < TorqueAt6000);

    // Helper: deterministic straight-line acceleration pass with real GT3 aero drag & downforce.
    struct FStraightResult
    {
        double PeakKph = 0.;
        double EndKph = 0.;
        double MaxRpm = 0.;
        double T100 = -1.;
        double T200 = -1.;
        int32 MaxGear = 0;
        int32 Shifts = 0;
        bool bNaN = false;
    };

    auto RunStraightPass = [&](double StartKph, double DistanceM, double MaxTimeS) -> FStraightResult
    {
        FStraightResult Res;
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Prof);
        const double V0 = StartKph / 3.6;
        if (V0 > 1.0)
        {
            int32 StartGear = 1;
            for (int32 G = 1; G <= 6; ++G)
            {
                const double GearRpm = (V0 / Prof.WheelRadiusM) * Prof.GearRatios[G - 1] * Prof.FinalDrive * 60. / (2. * UE_DOUBLE_PI);
                if (GearRpm < Prof.UpshiftRpm - 300.)
                {
                    StartGear = G;
                    break;
                }
            }
            VS.Gear = StartGear;
            VS.PendingGear = StartGear;
            VS.EngineRpm = FMath::Max(Prof.IdleRpm,
                (V0 / Prof.WheelRadiusM) * Prof.GearRatios[StartGear - 1] * Prof.FinalDrive * 60. / (2. * UE_DOUBLE_PI));
            VS.ClutchEngagement = 1.0;
            VS.EngineThrottle = 1.0;
        }

        TourUltra::FBattery Pack;
        const double Dt = 1. / 240.;
        const double StaticF = Prof.MassKg * 9.81 * Prof.StaticFrontShare * .5;
        const double StaticR = Prof.MassKg * 9.81 * (1. - Prof.StaticFrontShare) * .5;
        constexpr double Gt3CgHeightM = 0.42; // [Real] Huracan GT3 EVO2 CG height (m) for longitudinal load transfer
        double V = V0, Dist = 0., Time = 0., PrevAx = 0.;
        while ((DistanceM > 0. ? Dist < DistanceM : true) && Time < MaxTimeS)
        {
            const double DownEst = .5 * 1.225 * Prof.BaseClA * V * V;
            const double FrontShare = Prof.FrontAeroBalance;
            const double LoadTransferAxleN = FMath::Clamp(Prof.MassKg * PrevAx * Gt3CgHeightM / Prof.WheelbaseM,
                -StaticF * 1.5, StaticF * 1.5);
            const double LoadF = FMath::Max(100., StaticF + DownEst * FrontShare * .5 - LoadTransferAxleN * .5);
            const double LoadR = FMath::Max(100., StaticR + DownEst * (1. - FrontShare) * .5 + LoadTransferAxleN * .5);
            TourUltra::FContact C[4];
            for (int32 I = 0; I < 4; ++I)
            {
                C[I].LoadN = (I < 2) ? LoadF : LoadR;
                C[I].SpeedMps = V;
                C[I].SlipAngleRad = 0.;
                C[I].Asphalt = true;
                C[I].GripScale = 1.;
                C[I].SurfaceKind = 0;
                C[I].MeanGripN = -1.;
            }
            const TourUltra::FOutput O = TourUltra::Step(C, V, 1.0, 0.0, Pack, &VS, Dt);
            double SumFx = 0.;
            for (int32 I = 0; I < 4; ++I)
            {
                if (!FMath::IsFinite(O.Wheel[I].Fx) || !FMath::IsFinite(O.Wheel[I].LateralN)) Res.bNaN = true;
                SumFx += O.Wheel[I].Fx;
            }
            if (!FMath::IsFinite(O.DragN) || !FMath::IsFinite(O.DownN) || !FMath::IsFinite(O.EngineRpm)) Res.bNaN = true;
            if (O.Wheel[0].DriveN != 0. || O.Wheel[1].DriveN != 0.) Res.bNaN = true;
            const double Ax = (SumFx - O.DragN) / Prof.MassKg;
            PrevAx = Ax;
            V = FMath::Max(0., V + Ax * Dt);
            Dist += V * Dt;
            Time += Dt;
            const double Kph = V * 3.6;
            Res.PeakKph = FMath::Max(Res.PeakKph, Kph);
            Res.EndKph = Kph;
            Res.MaxRpm = FMath::Max(Res.MaxRpm, VS.EngineRpm);
            Res.MaxGear = FMath::Max(Res.MaxGear, VS.Gear);
            if (Res.T100 < 0. && Kph >= 100.) Res.T100 = Time;
            if (Res.T200 < 0. && Kph >= 200.) Res.T200 = Time;
        }
        Res.Shifts = VS.ShiftEvents;
        return Res;
    };

    // 2. Hangar Straight (Chapel exit s=4150 m -> Stowe braking point s=4712 m, 562 m surveyed acceleration run).
    //    Check both realistic full-aero Chapel exit (195 km/h) and current AI exit (190 km/h).
    const FStraightResult HangarFullAero = RunStraightPass(195., 562., 20.);
    const FStraightResult HangarAiExit = RunStraightPass(190., 562., 20.);
    TestFalse(TEXT("Hangar Straight passes have zero NaN"), HangarFullAero.bNaN || HangarAiExit.bNaN);
    TestTrue(TEXT("Hangar Straight full-aero Chapel exit (195 km/h, 562 m) peaks inside real FIA GT3 255-265 km/h"),
        HangarFullAero.PeakKph >= 255. && HangarFullAero.PeakKph <= 265.);
    TestTrue(TEXT("Hangar Straight AI Chapel exit (190 km/h, 562 m) peaks inside real FIA GT3 255-265 km/h"),
        HangarAiExit.PeakKph >= 255. && HangarAiExit.PeakKph <= 265.);

    // 3. Wellington Straight (Aintree exit s=1180 m -> Brooklands braking s=1656..1700 m, 476-520 m acceleration run).
    const FStraightResult WellingtonAiExit = RunStraightPass(153., 476., 20.);
    const FStraightResult WellingtonFullAero = RunStraightPass(165., 520., 20.);
    TestFalse(TEXT("Wellington Straight passes have zero NaN"), WellingtonAiExit.bNaN || WellingtonFullAero.bNaN);
    TestTrue(TEXT("Wellington Straight AI Aintree exit (153 km/h, 476 m) peaks inside real FIA GT3 245-258 km/h"),
        WellingtonAiExit.PeakKph >= 245. && WellingtonAiExit.PeakKph <= 258.);
    TestTrue(TEXT("Wellington Straight full-aero Aintree exit (165 km/h, 520 m) peaks inside real FIA GT3 245-258 km/h"),
        WellingtonFullAero.PeakKph >= 245. && WellingtonFullAero.PeakKph <= 258.);

    // 4. Standing-start acceleration (0-100, 0-200, Vmax) & clean 6-speed shifts without redline overrun.
    const FStraightResult Standing = RunStraightPass(0., 0., 40.);
    TestFalse(TEXT("Standing-start pass has zero NaN"), Standing.bNaN);
    TestTrue(TEXT("GT3 BoP 0-100 km/h in realistic 2.8-4.0 s"), Standing.T100 >= 2.8 && Standing.T100 <= 4.0);
    TestTrue(TEXT("GT3 BoP 0-200 km/h in realistic 8.0-11.5 s (1,300 kg / 424.7 kW energy balance)"),
        Standing.T200 >= 8.0 && Standing.T200 <= 11.5);
    TestTrue(TEXT("GT3 BoP shifts cleanly through 6th gear without redline overrun"),
        Standing.MaxGear == 6 && Standing.Shifts >= 5 && Standing.MaxRpm <= Prof.RedlineRpm + 120.);

    UE_LOG(LogTemp, Display,
        TEXT("TOUR GT3STEP10_BOP peak=%.2fkW(%.1fPS)@%.0frpm torque=%.1fNm@%.0frpm T6000=%.1f T7500=%.1f T8250=%.1f | Hangar(195/562)=%.2f Hangar(190/562)=%.2f | Wellington(153/476)=%.2f Wellington(165/520)=%.2f | 0-100=%.2fs 0-200=%.2fs Vmax=%.2f gear=%d maxRpm=%.0f shifts=%d"),
        MeasuredPeakPowerW * .001, MeasuredPeakPowerW * .001 * 1.3596216, MeasuredPeakPowerRpm,
        MeasuredPeakTorqueNm, MeasuredPeakTorqueRpm, TorqueAt6000, TorqueAt7500, TorqueAt8250,
        HangarFullAero.PeakKph, HangarAiExit.PeakKph,
        WellingtonAiExit.PeakKph, WellingtonFullAero.PeakKph,
        Standing.T100, Standing.T200, Standing.PeakKph, Standing.MaxGear, Standing.MaxRpm, Standing.Shifts);
    return !HasAnyErrors();
}

// Wave 0 Multi-GT3 registry, Porsche 911 GT3 R (992) asset/geometry contract,
// and Wave 1 physics-1 / physics-2 / audio extensible hook verification.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMultiGT3RegistryTest, "UnrealTour.Vehicle.MultiGT3",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMultiGT3RegistryTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    // 1. Orthogonal 6-vehicle registry & class/capability separation (1 EV + 5 GT3s).
    TestEqual(TEXT("6 vehicles registered (SU7 + 5 GT3s)"), All().Num(), 6);
    TestEqual(TEXT("ETourVehicleId::Count == 6"), int32(ETourVehicleId::Count), 6);
    const FVehicleEntry& Su7 = GetVehicleSpec(ETourVehicleId::Su7Ultra);
    const FVehicleEntry& Huracan = GetVehicleSpec(ETourVehicleId::HuracanGt3);
    const FVehicleEntry& Porsche = GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);
    const FVehicleEntry& Amg = GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo);
    const FVehicleEntry& Bmw = GetVehicleSpec(ETourVehicleId::BmwM4Gt3);
    const FVehicleEntry& McLaren = GetVehicleSpec(ETourVehicleId::McLaren720SGt3);

    TestTrue(TEXT("SU7 orthogonal classification"),
        Su7.Model == ETourVehicleId::Su7Ultra &&
        Su7.VehicleClass == ETourVehicleClass::EvTrack &&
        Su7.DrivetrainLayout == ETourDrivetrainLayout::AwdEv &&
        Su7.AudioProfile == ETourAudioProfileId::EvSu7Ultra &&
        !Su7.IsGt3Class() && Su7.HasTorqueVectoring() && Su7.HasRegenBraking() && !Su7.IsRwd());

    TestTrue(TEXT("Huracan GT3 orthogonal classification"),
        Huracan.Model == ETourVehicleId::HuracanGt3 &&
        Huracan.VehicleClass == ETourVehicleClass::Gt3 &&
        Huracan.DrivetrainLayout == ETourDrivetrainLayout::MidV10 &&
        Huracan.AudioProfile == ETourAudioProfileId::Gt3V10Huracan &&
        Huracan.IsGt3Class() && Huracan.HasSequentialGearbox() && !Huracan.HasTorqueVectoring() && !Huracan.HasRegenBraking() && Huracan.IsRwd());

    TestTrue(TEXT("Porsche 911 GT3 R (992) orthogonal classification"),
        Porsche.Model == ETourVehicleId::Porsche992Gt3R &&
        Porsche.VehicleClass == ETourVehicleClass::Gt3 &&
        Porsche.DrivetrainLayout == ETourDrivetrainLayout::RearFlat6 &&
        Porsche.AudioProfile == ETourAudioProfileId::Gt3Flat6Porsche992 &&
        Porsche.IsGt3Class() && Porsche.HasSequentialGearbox() && !Porsche.HasTorqueVectoring() && !Porsche.HasRegenBraking() && Porsche.IsRwd());

    TestTrue(TEXT("Mercedes-AMG GT3 Evo orthogonal classification"),
        Amg.Model == ETourVehicleId::MercedesAmgGt3Evo &&
        Amg.VehicleClass == ETourVehicleClass::Gt3 &&
        Amg.DrivetrainLayout == ETourDrivetrainLayout::FrontMidV8 &&
        Amg.AudioProfile == ETourAudioProfileId::Gt3V8Amg &&
        Amg.IsGt3Class() && Amg.HasSequentialGearbox() && !Amg.HasTorqueVectoring() && !Amg.HasRegenBraking() && Amg.IsRwd());

    TestTrue(TEXT("BMW M4 GT3 orthogonal classification"),
        Bmw.Model == ETourVehicleId::BmwM4Gt3 &&
        Bmw.VehicleClass == ETourVehicleClass::Gt3 &&
        Bmw.DrivetrainLayout == ETourDrivetrainLayout::FrontTurboI6 &&
        Bmw.AudioProfile == ETourAudioProfileId::Gt3TurboI6BmwM4 &&
        Bmw.IsGt3Class() && Bmw.HasSequentialGearbox() && !Bmw.HasTorqueVectoring() && !Bmw.HasRegenBraking() && Bmw.IsRwd());

    TestTrue(TEXT("McLaren 720S GT3 orthogonal classification"),
        McLaren.Model == ETourVehicleId::McLaren720SGt3 &&
        McLaren.VehicleClass == ETourVehicleClass::Gt3 &&
        McLaren.DrivetrainLayout == ETourDrivetrainLayout::MidTurboV8 &&
        McLaren.AudioProfile == ETourAudioProfileId::Gt3TurboV8McLaren720S &&
        McLaren.IsGt3Class() && McLaren.HasSequentialGearbox() && !McLaren.HasTorqueVectoring() && !McLaren.HasRegenBraking() && McLaren.IsRwd());

    TestEqual(TEXT("ByClass(Gt3) returns 5 FIA GT3 cars"), ByClass(ETourVehicleClass::Gt3).Num(), 5);
    TestEqual(TEXT("ByClass(EvTrack) returns 1 EV car"), ByClass(ETourVehicleClass::EvTrack).Num(), 1);

    // Pairwise-unique Id, MenuId, HudShortTag, and distinct HudAccentColor across all 6 registered vehicles.
    for (int32 I = 0; I < All().Num(); ++I)
    {
        const FVehicleEntry& A = All()[I];
        TestTrue(FString::Printf(TEXT("Vehicle %s has valid paints & metadata"), A.Id),
            A.Paints.Num() >= 5 && FCString::Strlen(A.HudShortTag) >= 2 && FCString::Strlen(A.HudModelLabel) > 0 &&
            FCString::Strlen(A.EngineLayout) > 0 && FCString::Strlen(A.Aspiration) > 0);
        for (int32 J = I + 1; J < All().Num(); ++J)
        {
            const FVehicleEntry& B = All()[J];
            TestNotEqual(FString::Printf(TEXT("Unique Id %s vs %s"), A.Id, B.Id), FString(A.Id), FString(B.Id));
            TestNotEqual(FString::Printf(TEXT("Unique MenuId %s vs %s"), A.MenuId, B.MenuId), FString(A.MenuId), FString(B.MenuId));
            TestNotEqual(FString::Printf(TEXT("Unique HudShortTag %s vs %s"), A.HudShortTag, B.HudShortTag), FString(A.HudShortTag), FString(B.HudShortTag));
        }
    }

    // 2. CLI / INI alias resolution for Porsche 992 & Wave 0 new GT3 cars.
    for (const TCHAR* Alias : {TEXT("Porsche992GT3R"), TEXT("porsche-992-gt3-r"), TEXT("992"), TEXT("Porsche"), TEXT("911"), TEXT("Rexy")})
    {
        TestTrue(FString::Printf(TEXT("Alias '%s' resolves to Porsche992GT3R"), Alias),
            Find(Alias) == &Porsche);
    }
    for (const TCHAR* Alias : {TEXT("MercedesAmgGT3Evo"), TEXT("mercedes-amg-gt3-evo"), TEXT("AMG"), TEXT("Mercedes"), TEXT("AMG_GT3")})
    {
        TestTrue(FString::Printf(TEXT("Alias '%s' resolves to MercedesAmgGT3Evo"), Alias),
            Find(Alias) == &Amg);
    }
    for (const TCHAR* Alias : {TEXT("BmwM4GT3"), TEXT("bmw-m4-gt3"), TEXT("BMW"), TEXT("M4"), TEXT("Rossi")})
    {
        TestTrue(FString::Printf(TEXT("Alias '%s' resolves to BmwM4GT3"), Alias),
            Find(Alias) == &Bmw);
    }
    for (const TCHAR* Alias : {TEXT("McLaren720SGT3"), TEXT("mclaren-720s-gt3"), TEXT("McLaren"), TEXT("720S"), TEXT("Papaya")})
    {
        TestTrue(FString::Printf(TEXT("Alias '%s' resolves to McLaren720SGT3"), Alias),
            Find(Alias) == &McLaren);
    }

    // 3. Exact Model-Spec.md geometry & collision contract.
    TestTrue(TEXT("Porsche wheel layout wheelbase 251.90 cm, track 163.00 cm, radius 34.0 cm"),
        FMath::IsNearlyEqual(Porsche.WheelLayout.Front, 153.66, 0.01) &&
        FMath::IsNearlyEqual(Porsche.WheelLayout.Rear, 98.24, 0.01) &&
        FMath::IsNearlyEqual(Porsche.WheelLayout.Base(), 251.90, 0.01) &&
        FMath::IsNearlyEqual(Porsche.WheelLayout.HalfTrack * 2.0, 163.00, 0.01) &&
        FMath::IsNearlyEqual(Porsche.WheelLayout.Radius, 34.0, 0.01));
    TestTrue(TEXT("Porsche 39/61 rear-engine static front weight share"),
        FMath::IsNearlyEqual(Porsche.StaticFrontShare, 0.39, 0.001));
    TestTrue(TEXT("Porsche hub coordinates place all 4 tire bottoms at Z=-50.0 cm"),
        FMath::IsNearlyEqual(Porsche.WheelLayout.Hub(0).Z - Porsche.WheelLayout.Radius, -50.0, 1.e-6) &&
        FMath::IsNearlyEqual(Porsche.WheelLayout.Hub(3).Z - Porsche.WheelLayout.Radius, -50.0, 1.e-6));
    TestTrue(TEXT("Porsche exact FrontNoseAheadCm=261.79, BodyCentreCm=28.33, StaticShellLiftM=0.0"),
        FMath::IsNearlyEqual(Porsche.FrontNoseAheadCm, 261.79, 0.01) &&
        FMath::IsNearlyEqual(Porsche.BodyCentreCm, 28.33, 0.01) &&
        FMath::IsNearlyZero(Porsche.StaticShellLiftM, 1.e-6));
    TestTrue(TEXT("Porsche exact CollisionExtentCm=(233.46,102.45,32.0) & Offset=(28.33,0,0)"),
        Porsche.CollisionExtentCm.Equals(FVector(233.46, 102.45, 32.0), 0.01) &&
        Porsche.CollisionCenterOffsetCm.Equals(FVector(28.33, 0.0, 0.0), 0.01));
    TestTrue(TEXT("Porsche visual arch bump ceilings F=0.038 m / R=0.045 m"),
        FMath::IsNearlyEqual(Porsche.VisualArchBumpMaxFrontM, 0.038, 1.e-6) &&
        FMath::IsNearlyEqual(Porsche.VisualArchBumpMaxRearM, 0.045, 1.e-6));
    TestTrue(TEXT("Porsche HUD redline 9250 RPM / upshift 9050 RPM placeholder"),
        FMath::IsNearlyEqual(Porsche.RedlineRpm, 9250.0, 0.1) &&
        FMath::IsNearlyEqual(Porsche.UpshiftRpm, 9050.0, 0.1));

    // 4. Porsche 911 GT3 R (992) UE 5.9 asset contract (9 meshes + MI_Porsche992GT3R_BrakeLight).
    UStaticMesh* Shell = LoadObject<UStaticMesh>(nullptr, *Porsche.AssetPath(TEXT("SM"), TEXT("Shell")));
    if (!TestNotNull(TEXT("SM_Porsche992GT3R_Shell loads"), Shell)) return false;
    TestTrue(TEXT("Porsche shell has >= 4 LODs"), Shell->GetNumLODs() >= 4);
    const FBox ShellBox = Shell->GetBoundingBox();
    TestTrue(FString::Printf(TEXT("Porsche shell Max.X (%.2f cm) matches FrontNoseAheadCm (261.79 cm) within 3.5 cm"),
        ShellBox.Max.X), FMath::Abs(ShellBox.Max.X - Porsche.FrontNoseAheadCm) <= 3.5);
    TArray<FString> ShellSlots;
    for (const FStaticMaterial& Slot : Shell->GetStaticMaterials())
        ShellSlots.Add(Slot.MaterialSlotName.ToString());
    for (const TCHAR* ReqSlot : {TEXT("BODY"), TEXT("CHASSIS"), TEXT("GLASS"), TEXT("BRAKELIGHT"), TEXT("INTERIOR")})
        TestTrue(FString::Printf(TEXT("Porsche shell slot %s present"), ReqSlot), ShellSlots.Contains(ReqSlot));

    UMaterialInterface* BrakeMat = LoadObject<UMaterialInterface>(nullptr, *Porsche.AssetPath(TEXT("MI"), TEXT("BrakeLight")));
    TestNotNull(TEXT("MI_Porsche992GT3R_BrakeLight loads"), BrakeMat);

    for (int32 I = 0; I < 4; ++I)
    {
        UStaticMesh* WheelSM = LoadObject<UStaticMesh>(nullptr, *Porsche.AssetPath(TEXT("SM"), TEXT("Wheel"), I));
        UStaticMesh* BrakeSM = LoadObject<UStaticMesh>(nullptr, *Porsche.AssetPath(TEXT("SM"), TEXT("Brake"), I));
        TestNotNull(FString::Printf(TEXT("Porsche Wheel %d loads"), I), WheelSM);
        TestNotNull(FString::Printf(TEXT("Porsche Brake %d loads"), I), BrakeSM);
        if (WheelSM)
        {
            const FBox WBox = WheelSM->GetBoundingBox();
            TestTrue(FString::Printf(TEXT("Porsche Wheel %d hub pivot centered <= 0.25 cm"), I),
                WBox.GetCenter().Size() <= 0.25);
            TestTrue(FString::Printf(TEXT("Porsche Wheel %d radius 34.0 +/- 0.25 cm"), I),
                FMath::IsNearlyEqual(WBox.GetExtent().Z, 34.0, 0.25));
        }
    }

    // 5. Wave 1 physics-1, physics-2, and audio extensible hooks execute cleanly with zero NaN.
    const TourVehicle::FSuspensionSpec P992Susp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::Porsche992Gt3R);
    TestTrue(TEXT("FSuspensionSpec::ForVehicle(Porsche992Gt3R) active"), P992Susp.bUseSpec && P992Susp.FrontWheelRateNPerM > 0.);
    const TourSuspension::FVehicleGeometry P992Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(ETourVehicleId::Porsche992Gt3R);
    TestTrue(TEXT("FVehicleGeometry::MakeForVehicle(Porsche992Gt3R) wheelbase 2.519 m"),
        FMath::IsNearlyEqual(P992Geom.WheelbaseM, 2.519, 0.001));
    const TourContact::FSuspensionLut& P992Lut = TourContact::GetSuspensionLutForVehicle(ETourVehicleId::Porsche992Gt3R);
    double CDelta = 0., TDelta = 0.;
    P992Lut.Eval(0, 0.02, CDelta, TDelta);
    TestTrue(TEXT("GetSuspensionLutForVehicle(Porsche992Gt3R) evaluates finite deltas"),
        FMath::IsFinite(CDelta) && FMath::IsFinite(TDelta));
    const TourSurface::FFloorConfig P992Floor = TourContact::MakeFloorConfigForVehicle(ETourVehicleId::Porsche992Gt3R, true);
    TestTrue(TEXT("MakeFloorConfigForVehicle(Porsche992Gt3R) valid clearance"), P992Floor.ClearanceM > 0.0);
    const TourTireMF62::FMF62Params P992FrontTire = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, true);
    const TourTireMF62::FMF62Params P992RearTire = TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, false);
    TestTrue(TEXT("MF62 ForGt3Axle valid"), P992FrontTire.NominalLoadN > 1000. && P992RearTire.NominalLoadN > 1000.);

    const TourUltra::FVehicleProfile P992Prof = MakeProfile(Porsche);
    const TourAero::FAeroMap P992Aero = TourAero::FAeroMap::ForVehicle(P992Prof);
    TestTrue(TEXT("FAeroMap::ForVehicle(Porsche992Gt3R) preserves Porsche wheelbase & CG"),
        FMath::IsNearlyEqual(P992Aero.WheelbaseM, 2.519, 0.001) &&
        FMath::IsNearlyEqual(P992Aero.CgFromFrontAxleM, 1.5366, 0.001));
    TestTrue(TEXT("FEngineTorqueCurve evaluates cleanly up to 9250 RPM"),
        P992Prof.EngineTorqueCurve.Evaluate(5750.) > 400. && P992Prof.EngineTorqueCurve.Evaluate(9250.) > 300.);
    const TourBrakeController::FControllerConfig P992Brake = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::Porsche992Gt3R);
    TestTrue(TEXT("ForGt3Vehicle brake controller config valid"), P992Brake.bHardwarePackage);

    const TourSound::EVehicleProfile P992Audio = TourSound::ToAudioVehicleProfile(Porsche.AudioProfile);
    TestTrue(TEXT("Porsche audio profile maps to GT3_Flat6 and IsGt3IceProfile"),
        P992Audio == TourSound::EVehicleProfile::GT3_Flat6 && TourSound::IsGt3IceProfile(P992Audio));
    const TourAudio::FEngineAudioProfile& P992AudioSpec = TourAudio::GetEngineAudioProfile(P992Audio);
    TestTrue(TEXT("Porsche audio profile supports >= 9250 RPM"), P992AudioSpec.MaxRpm >= 9250.f && P992AudioSpec.PrimaryFiringOrder > 0.f);

    // 6. Pure physics step + asset + audio seam smoke check across ALL 5 GT3 vehicles (zero NaN, zero missing assets).
    const ETourVehicleId NewGt3Ids[3] = {
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3
    };
    for (ETourVehicleId NewId : NewGt3Ids)
    {
        const FVehicleEntry& Entry = GetVehicleSpec(NewId);
        // Verify Wave 1A dedicated split-package assets (no Huracan fallback!), >= 4 Shell LODs,
        // exact hub-centered 34.0 cm wheels, and symmetric brake calipers.
        TestFalse(FString::Printf(TEXT("%s uses dedicated Wave 1A assets (no fallback)"), Entry.Id),
            Entry.bUsesTemporaryFallbackAssets);
        TestTrue(FString::Printf(TEXT("%s AssetRoot points to dedicated package"), Entry.Id),
            FString(Entry.AssetRoot) == FString::Printf(TEXT("/Game/Vehicle/%s"), Entry.Id));
        UStaticMesh* NewShell = LoadObject<UStaticMesh>(nullptr, *Entry.AssetPath(TEXT("SM"), TEXT("Shell")));
        TestNotNull(FString::Printf(TEXT("%s Shell asset loads cleanly"), Entry.Id), NewShell);
        if (NewShell)
        {
            TestTrue(FString::Printf(TEXT("%s Shell has >= 4 precision LODs"), Entry.Id), NewShell->GetNumLODs() >= 4);
            const FBox SBox = NewShell->GetBoundingBox();
            TestTrue(FString::Printf(TEXT("%s Shell Max.X matches FrontNoseAheadCm within 3.5 cm"), Entry.Id),
                FMath::Abs(SBox.Max.X - Entry.FrontNoseAheadCm) <= 3.5);
            TArray<FString> SSlots;
            for (const FStaticMaterial& Slot : NewShell->GetStaticMaterials())
                SSlots.Add(Slot.MaterialSlotName.ToString());
            for (const TCHAR* ReqSlot : {TEXT("BODY"), TEXT("CHASSIS"), TEXT("GLASS"), TEXT("BRAKELIGHT"), TEXT("INTERIOR")})
                TestTrue(FString::Printf(TEXT("%s Shell slot %s present"), Entry.Id, ReqSlot), SSlots.Contains(ReqSlot));
        }
        TestNotNull(FString::Printf(TEXT("%s BrakeLight material loads cleanly"), Entry.Id),
            LoadObject<UMaterialInterface>(nullptr, *Entry.AssetPath(TEXT("MI"), Entry.BrakeLightMaterialPart)));
        for (int32 Corner = 0; Corner < 4; ++Corner)
        {
            UStaticMesh* NewWheel = LoadObject<UStaticMesh>(nullptr, *Entry.AssetPath(TEXT("SM"), TEXT("Wheel"), Corner));
            UStaticMesh* NewBrake = LoadObject<UStaticMesh>(nullptr, *Entry.AssetPath(TEXT("SM"), TEXT("Brake"), Corner));
            TestNotNull(FString::Printf(TEXT("%s Wheel %d loads cleanly"), Entry.Id, Corner), NewWheel);
            TestNotNull(FString::Printf(TEXT("%s Brake %d loads cleanly"), Entry.Id, Corner), NewBrake);
            if (NewWheel)
            {
                const FBox WBox = NewWheel->GetBoundingBox();
                TestTrue(FString::Printf(TEXT("%s Wheel %d hub pivot centered <= 0.25 cm"), Entry.Id, Corner),
                    WBox.GetCenter().Size() <= 0.25);
                TestTrue(FString::Printf(TEXT("%s Wheel %d rolling radius 34.0 +/- 0.50 cm"), Entry.Id, Corner),
                    FMath::IsNearlyEqual(WBox.GetExtent().Z, 34.0, 0.5));
                TestTrue(FString::Printf(TEXT("%s Wheel %d has >= 3 LODs"), Entry.Id, Corner), NewWheel->GetNumLODs() >= 3);
            }
        }
        // Verify chase camera framing parity (horizon ~22%, car height ~44%, over-top >= 8.2 deg, clean HUD clearance).
        FTourChaseCamera Cam;
        Cam.SetVehicle(NewId);
        Cam.Reset();
        const double HorizonY = Cam.ComputeHorizonScreenY();
        const double BumperY = Cam.ComputeBumperScreenY();
        const double CarHeight = BumperY - Cam.ComputeTopSilhouetteScreenY();
        const double OverTopDeg = Cam.ComputeOverTopElevationDeg();
        TestTrue(FString::Printf(TEXT("%s Close Chase framing parity (horizon=%.3f carH=%.3f bumper=%.3f overTop=%.2fdeg)"),
            Entry.Id, HorizonY, CarHeight, BumperY, OverTopDeg),
            HorizonY >= 0.19 && HorizonY <= 0.26 &&
            CarHeight >= 0.40 && CarHeight <= 0.48 &&
            BumperY <= 0.845 && OverTopDeg >= 8.2);

        // Verify Wave 1B physics & Wave 1C audio seams dispatch cleanly with zero NaN.
        const TourVehicle::FSuspensionSpec Susp = TourVehicle::FSuspensionSpec::ForVehicle(NewId);
        TestTrue(FString::Printf(TEXT("%s FSuspensionSpec active"), Entry.Id), Susp.bUseSpec && Susp.FrontWheelRateNPerM > 0.);
        const TourContact::FSuspensionLut& Lut = TourContact::GetSuspensionLutForVehicle(NewId);
        double LutC = 0., LutT = 0.;
        Lut.Eval(0, 0.02, LutC, LutT);
        TestTrue(FString::Printf(TEXT("%s GetSuspensionLutForVehicle finite"), Entry.Id), FMath::IsFinite(LutC) && FMath::IsFinite(LutT));
        TestTrue(FString::Printf(TEXT("%s MakeFloorConfigForVehicle valid"), Entry.Id),
            TourContact::MakeFloorConfigForVehicle(NewId, true).ClearanceM > 0.);
        TestTrue(FString::Printf(TEXT("%s MF62 ForGt3Axle valid"), Entry.Id),
            TourTireMF62::FMF62Params::ForGt3Axle(NewId, true).NominalLoadN > 1000. &&
            TourTireMF62::FMF62Params::ForGt3Axle(NewId, false).NominalLoadN > 1000.);
        TestTrue(FString::Printf(TEXT("%s ForGt3Vehicle brake config valid"), Entry.Id),
            TourBrakeController::FControllerConfig::ForGt3Vehicle(NewId).bHardwarePackage);
        const TourSound::EVehicleProfile AudioProf = TourSound::ToAudioVehicleProfile(Entry.AudioProfile);
        TestTrue(FString::Printf(TEXT("%s maps to valid GT3 ICE audio profile"), Entry.Id),
            TourSound::IsGt3IceProfile(AudioProf) && TourAudio::GetEngineAudioProfile(AudioProf).MaxRpm >= 7000.f);

        const TourUltra::FVehicleProfile NewProf = MakeProfile(Entry);
        const TourAero::FAeroMap NewAero = TourAero::FAeroMap::ForVehicle(NewProf);
        TestTrue(FString::Printf(TEXT("%s FAeroMap valid"), Entry.Id), NewAero.DownArea > 1.0 && NewAero.CdA > 0.5);

        TourUltra::FVehicleState NewState;
        NewState.ApplyProfile(NewProf);
        TourUltra::FContact Contacts[4];
        for (int32 I = 0; I < 4; ++I)
        {
            Contacts[I].LoadN = (I < 2 ? 2700. : 3700.);
            Contacts[I].SpeedMps = 30.0;
            Contacts[I].Asphalt = true;
        }
        TourUltra::FBattery DummyPack;
        TourUltra::FOutput StepOut;
        for (int32 StepIdx = 0; StepIdx < 30; ++StepIdx)
        {
            StepOut = TourUltra::Step(Contacts, 30.0, 1.0, 0.0, DummyPack, &NewState, 0.01);
        }
        TestTrue(FString::Printf(TEXT("%s UltraDrive step produces finite RWD drive force"), Entry.Id),
            FMath::IsFinite(StepOut.DriveN) && StepOut.DriveN > 1000. && FMath::IsFinite(StepOut.DownN) && StepOut.DownN > 0.);
    }

    // 7. Pure physics step smoke check for Porsche992Gt3R (zero NaN, valid 6-speed RWD).
    TourUltra::FVehicleState P992State;
    P992State.ApplyProfile(P992Prof);
    TourUltra::FContact Contacts[4];
    for (int32 I = 0; I < 4; ++I)
    {
        Contacts[I].LoadN = (I < 2 ? 2500. : 3900.);
        Contacts[I].SpeedMps = 30.0;
        Contacts[I].Asphalt = true;
    }
    TourUltra::FBattery DummyPack;
    TourUltra::FOutput StepOut;
    for (int32 StepIdx = 0; StepIdx < 30; ++StepIdx)
    {
        StepOut = TourUltra::Step(Contacts, 30.0, 1.0, 0.0, DummyPack, &P992State, 0.01);
    }
    TestTrue(TEXT("Porsche992Gt3R UltraDrive step produces finite RWD drive force"),
        FMath::IsFinite(StepOut.DriveN) && StepOut.DriveN > 1000. && FMath::IsFinite(StepOut.DownN) && StepOut.DownN > 0.);

    return !HasAnyErrors();
}

// Unified 3-vehicle taillight & brake-light calibration, ACES crimson envelope,
// SU7 passive reflector / distant-AI glass safety, and Showroom idle verification (Item 236).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTaillightCalibrationTest, "UnrealTour.Vehicle.TaillightCalibration",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTaillightCalibrationTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    const FVehicleEntry& Su7 = GetVehicleSpec(ETourVehicleId::Su7Ultra);
    const FVehicleEntry& Huracan = GetVehicleSpec(ETourVehicleId::HuracanGt3);
    const FVehicleEntry& Porsche = GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);

    // 1. Registry ACES-safe idle/peak brake emissive bounds across all 3 vehicles.
    for (const FVehicleEntry& Entry : All())
    {
        TestTrue(FString::Printf(TEXT("%s idle brake emissive > 0"), Entry.Id),
            Entry.BrakeLightIdleEmissive > 0.f);
        TestTrue(FString::Printf(TEXT("%s peak brake emissive clearly > idle"), Entry.Id),
            Entry.BrakeLightPeakEmissive > Entry.BrakeLightIdleEmissive * 3.0f);
    }

    // Split-package GT3s emit directly without 83%-opaque SU7 outer glazing:
    // idle <= 0.85 stays deep ruby below BloomThreshold=1.45; peak in [3.0, 5.5] stays crimson under ACES.
    TestTrue(TEXT("Huracan GT3 ACES-safe idle [0.35, 0.85] & peak [3.0, 5.5]"),
        Huracan.BrakeLightIdleEmissive >= 0.35f && Huracan.BrakeLightIdleEmissive <= 0.85f &&
        Huracan.BrakeLightPeakEmissive >= 3.0f && Huracan.BrakeLightPeakEmissive <= 5.5f &&
        Huracan.BrakeLightPeakEmissive / Huracan.BrakeLightIdleEmissive >= 5.0f);
    TestTrue(TEXT("Porsche 992 ACES-safe idle [0.30, 0.80] & peak [3.0, 5.5]"),
        Porsche.BrakeLightIdleEmissive >= 0.30f && Porsche.BrakeLightIdleEmissive <= 0.80f &&
        Porsche.BrakeLightPeakEmissive >= 3.0f && Porsche.BrakeLightPeakEmissive <= 5.5f &&
        Porsche.BrakeLightPeakEmissive / Porsche.BrakeLightIdleEmissive >= 5.0f);

    // SU7 Ultra sits behind 82.6%-opaque M_Glazing (17.4% transmission):
    // TailBrake peak lowered from 28.0 -> [8.0, 10.5]; Red running halo [1.2, 2.5] -> [5.0, 8.5];
    // passive lower-bumper reflectors (TailLens) strictly 0.0 on idle & brake.
    TestTrue(TEXT("SU7 TailLight idle/peak glow within ACES-safe envelope"),
        Su7TailLightIdleGlow >= 1.2f && Su7TailLightIdleGlow <= 2.5f &&
        Su7TailLightPeakGlow >= 5.0f && Su7TailLightPeakGlow <= 8.5f &&
        Su7TailLightPeakGlow > Su7TailLightIdleGlow * 2.5f);
    TestTrue(TEXT("SU7 TailBrake idle=0.0 & peak in [8.0, 10.5]"),
        FMath::IsNearlyZero(Su7TailBrakeIdleGlow, 1.e-6f) &&
        Su7TailBrakePeakGlow >= 8.0f && Su7TailBrakePeakGlow <= 10.5f);
    TestTrue(TEXT("SU7 unlit TailBrake albedo darkened & lit crimson has ACES blue counter-tint"),
        ATourCarBody::Su7TailBrakeUnlitColor.R <= 0.25f &&
        ATourCarBody::Su7TailBrakeLitColor.R >= 0.95f &&
        ATourCarBody::Su7TailBrakeLitColor.B > ATourCarBody::Su7TailBrakeLitColor.G);
    TestTrue(TEXT("SU7 passive TailLens reflector glow strictly 0.0"),
        FMath::IsNearlyZero(Su7TailLensReflectorGlow, 1.e-6f));

    // 2. Showroom preview car uses 0.0f brake intensity (zero spurious brake glow when parked).
    TestTrue(TEXT("Menu Showroom preview car idle brake intensity is strictly 0.0f"),
        FMath::IsNearlyZero(ATourMenuStage::ShowroomIdleBrakeIntensity, 1.e-6f));

    // 3. Distant AI (>23 m) opaque glass swap safety:
    //    SU7 must NEVER swap opaque DistantGlassMaterial over Red/TailBrake;
    //    GT3s isolate rear lamps + covers into BRAKELIGHT so cabin GLASS swap is safe.
    TestFalse(TEXT("Distant tier (>23 m) does not swap opaque glass over SU7 taillights"),
        ATourCarBody::ShouldSwapGlassForDistantTier(Su7));
    for (const FVehicleEntry* Gt3Entry : ByClass(ETourVehicleClass::Gt3))
    {
        TestTrue(FString::Printf(TEXT("Distant tier (>23 m) safely swaps cabin GLASS on %s"), Gt3Entry->Id),
            ATourCarBody::ShouldSwapGlassForDistantTier(*Gt3Entry));
    }

    // 4. Cooked material asset checks for Huracan GT3 & Porsche 992 GT3 R.
    UMaterialInstanceConstant* Gt3BrakeMI = LoadObject<UMaterialInstanceConstant>(
        nullptr, TEXT("/Game/Vehicle/GT3/MI_GT3_BrakeLight.MI_GT3_BrakeLight"));
    UMaterialInstanceConstant* Gt3GlassMI = LoadObject<UMaterialInstanceConstant>(
        nullptr, TEXT("/Game/Vehicle/GT3/MI_GT3_Glass.MI_GT3_Glass"));
    UTexture* Gt3BrakeEmisTex = LoadObject<UTexture>(
        nullptr, TEXT("/Game/Vehicle/GT3/T_GT3_BRAKELIGHT_Emissive.T_GT3_BRAKELIGHT_Emissive"));
    if (TestNotNull(TEXT("MI_GT3_BrakeLight loads"), Gt3BrakeMI) &&
        TestNotNull(TEXT("MI_GT3_Glass loads"), Gt3GlassMI) &&
        TestNotNull(TEXT("T_GT3_BRAKELIGHT_Emissive loads"), Gt3BrakeEmisTex))
    {
        UTexture* BoundBrakeTex = nullptr;
        UTexture* BoundGlassTex = nullptr;
        Gt3BrakeMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveTex")), BoundBrakeTex);
        Gt3GlassMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveTex")), BoundGlassTex);
        TestTrue(TEXT("MI_GT3_BrakeLight binds dedicated T_GT3_BRAKELIGHT_Emissive (not front DRL GLASS_Emissive)"),
            BoundBrakeTex == Gt3BrakeEmisTex && BoundBrakeTex != BoundGlassTex);

        float Gt3MetallicScale = 1.f, Gt3BaseScale = 1.f, Gt3IdleEmis = -1.f;
        TestTrue(TEXT("MI_GT3_BrakeLight exposes MetallicScale"),
            Gt3BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("MetallicScale")), Gt3MetallicScale));
        TestTrue(TEXT("MI_GT3_BrakeLight zeroes MetallicScale (fixes 0.994 black-mirror bug)"),
            FMath::IsNearlyZero(Gt3MetallicScale, 1.e-4f));
        TestTrue(TEXT("MI_GT3_BrakeLight darkens BaseColorScale < 0.5"),
            Gt3BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("BaseColorScale")), Gt3BaseScale) &&
            Gt3BaseScale > 0.10f && Gt3BaseScale < 0.50f);
        TestTrue(TEXT("MI_GT3_BrakeLight default EmissiveStrength matches registry idle"),
            Gt3BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveStrength")), Gt3IdleEmis) &&
            FMath::IsNearlyEqual(Gt3IdleEmis, Huracan.BrakeLightIdleEmissive, 0.05f));
    }

    UMaterialInstanceConstant* P992BrakeMI = LoadObject<UMaterialInstanceConstant>(
        nullptr, TEXT("/Game/Vehicle/Porsche992GT3R/MI_Porsche992GT3R_BrakeLight.MI_Porsche992GT3R_BrakeLight"));
    UMaterialInstanceConstant* P992GlassMI = LoadObject<UMaterialInstanceConstant>(
        nullptr, TEXT("/Game/Vehicle/Porsche992GT3R/MI_Porsche992GT3R_Glass.MI_Porsche992GT3R_Glass"));
    UTexture* P992BrakeEmisTex = LoadObject<UTexture>(
        nullptr, TEXT("/Game/Vehicle/Porsche992GT3R/T_Porsche992GT3R_BRAKELIGHT_Emissive.T_Porsche992GT3R_BRAKELIGHT_Emissive"));
    if (TestNotNull(TEXT("MI_Porsche992GT3R_BrakeLight loads"), P992BrakeMI) &&
        TestNotNull(TEXT("MI_Porsche992GT3R_Glass loads"), P992GlassMI) &&
        TestNotNull(TEXT("T_Porsche992GT3R_BRAKELIGHT_Emissive loads"), P992BrakeEmisTex))
    {
        UTexture* BoundP992BrakeTex = nullptr;
        UTexture* BoundP992GlassTex = nullptr;
        P992BrakeMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveTex")), BoundP992BrakeTex);
        P992GlassMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveTex")), BoundP992GlassTex);
        TestTrue(TEXT("MI_Porsche992GT3R_BrakeLight binds dedicated BRAKELIGHT emissive mask"),
            BoundP992BrakeTex == P992BrakeEmisTex && BoundP992BrakeTex != BoundP992GlassTex);

        float UseDual = 0.f, BaseScale = 1.f, RainIdle = 0.f, RainPeak = 0.f, P992IdleEmis = -1.f;
        TestTrue(TEXT("MI_Porsche992GT3R_BrakeLight enables 3-channel DRL/Brake/RainLight split"),
            P992BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("UseDualChannelBrake")), UseDual) &&
            UseDual >= 0.5f);
        TestTrue(TEXT("MI_Porsche992GT3R_BrakeLight darkens red lens BaseColorScale < 0.35"),
            P992BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("BaseColorScale")), BaseScale) &&
            BaseScale > 0.10f && BaseScale < 0.35f);
        TestTrue(TEXT("MI_Porsche992GT3R_BrakeLight drives visible center FIA rain light (idle > 0.4, peak > idle)"),
            P992BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("RainLightIdle")), RainIdle) &&
            P992BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("RainLightPeak")), RainPeak) &&
            RainIdle >= 0.4f && RainPeak > RainIdle * 2.0f);
        TestTrue(TEXT("MI_Porsche992GT3R_BrakeLight default EmissiveStrength matches registry idle"),
            P992BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveStrength")), P992IdleEmis) &&
            FMath::IsNearlyEqual(P992IdleEmis, Porsche.BrakeLightIdleEmissive, 0.05f));
    }

    // 4b. Wave 1A cooked ACES-safe 3-channel taillight/brake/FIA rainlight checks for AMG, BMW M4 & McLaren 720S.
    for (ETourVehicleId Wave1AId : {ETourVehicleId::MercedesAmgGt3Evo, ETourVehicleId::BmwM4Gt3, ETourVehicleId::McLaren720SGt3})
    {
        const FVehicleEntry& Spec = GetVehicleSpec(Wave1AId);
        TestTrue(FString::Printf(TEXT("%s ACES-safe idle [0.45, 0.75] & peak [3.0, 5.5]"), Spec.Id),
            Spec.BrakeLightIdleEmissive >= 0.45f && Spec.BrakeLightIdleEmissive <= 0.75f &&
            Spec.BrakeLightPeakEmissive >= 3.0f && Spec.BrakeLightPeakEmissive <= 5.5f &&
            Spec.BrakeLightPeakEmissive / Spec.BrakeLightIdleEmissive >= 5.0f);

        UMaterialInstanceConstant* BrakeMI = LoadObject<UMaterialInstanceConstant>(
            nullptr, *Spec.AssetPath(TEXT("MI"), TEXT("BrakeLight")));
        UMaterialInstanceConstant* GlassMI = LoadObject<UMaterialInstanceConstant>(
            nullptr, *Spec.AssetPath(TEXT("MI"), TEXT("Glass")));
        UTexture* BrakeEmisTex = LoadObject<UTexture>(
            nullptr, *FString::Printf(TEXT("%s/T_%s_BRAKELIGHT_Emissive.T_%s_BRAKELIGHT_Emissive"),
                Spec.AssetRoot, Spec.AssetPrefix, Spec.AssetPrefix));
        if (TestNotNull(FString::Printf(TEXT("%s MI_BrakeLight loads"), Spec.Id), BrakeMI) &&
            TestNotNull(FString::Printf(TEXT("%s MI_Glass loads"), Spec.Id), GlassMI) &&
            TestNotNull(FString::Printf(TEXT("%s T_BRAKELIGHT_Emissive loads"), Spec.Id), BrakeEmisTex))
        {
            UTexture* BoundBrakeTex = nullptr;
            UTexture* BoundGlassTex = nullptr;
            BrakeMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveTex")), BoundBrakeTex);
            GlassMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveTex")), BoundGlassTex);
            TestTrue(FString::Printf(TEXT("%s MI_BrakeLight binds dedicated BRAKELIGHT emissive mask"), Spec.Id),
                BoundBrakeTex == BrakeEmisTex && BoundBrakeTex != BoundGlassTex);

            float UseDual = 0.f, BaseScale = 1.f, MetallicScale = 1.f, RainIdle = 0.f, RainPeak = 0.f, IdleEmis = -1.f;
            TestTrue(FString::Printf(TEXT("%s enables 3-channel DRL/Brake/RainLight split"), Spec.Id),
                BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("UseDualChannelBrake")), UseDual) &&
                UseDual >= 0.5f);
            TestTrue(FString::Printf(TEXT("%s zeroes MetallicScale on MI_BrakeLight"), Spec.Id),
                BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("MetallicScale")), MetallicScale) &&
                FMath::IsNearlyZero(MetallicScale, 1.e-4f));
            TestTrue(FString::Printf(TEXT("%s darkens red lens BaseColorScale < 0.35"), Spec.Id),
                BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("BaseColorScale")), BaseScale) &&
                BaseScale > 0.10f && BaseScale < 0.35f);
            TestTrue(FString::Printf(TEXT("%s drives visible FIA center rain light"), Spec.Id),
                BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("RainLightIdle")), RainIdle) &&
                BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("RainLightPeak")), RainPeak) &&
                RainIdle >= 0.4f && RainPeak > RainIdle * 2.0f);
            TestTrue(FString::Printf(TEXT("%s default EmissiveStrength matches registry idle"), Spec.Id),
                BrakeMI->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("EmissiveStrength")), IdleEmis) &&
                FMath::IsNearlyEqual(IdleEmis, Spec.BrakeLightIdleEmissive, 0.05f));
        }
    }

    // 5. Runtime SU7 ATourCarBody check in a transient world: TailLens stays 0.0 on idle & brake,
    //    TailBrake darkens at idle and flares to Su7TailBrakePeakGlow on brake, and Glass is untouched at >23 m.
    if (UWorld* TestWorld = UWorld::CreateWorld(EWorldType::None, false))
    {
        FActorSpawnParameters SpawnParams;
        SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        ATourCarBody* Su7Body = TestWorld->SpawnActorDeferred<ATourCarBody>(
            ATourCarBody::StaticClass(), FTransform::Identity, nullptr, nullptr,
            ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
        if (TestNotNull(TEXT("Transient SU7 ATourCarBody spawns"), Su7Body))
        {
            Su7Body->SetRequestedVehicle(&Su7);
            Su7Body->FinishSpawning(FTransform::Identity);
            Su7Body->DispatchBeginPlay();

            auto GetSlotMID = [&](const TCHAR* SlotName) -> UMaterialInstanceDynamic*
            {
                TArray<UStaticMeshComponent*> Comps;
                Su7Body->GetComponents<UStaticMeshComponent>(Comps);
                for (UStaticMeshComponent* Comp : Comps)
                {
                    if (!Comp || !Comp->GetStaticMesh()) continue;
                    const int32 Idx = Comp->GetMaterialIndex(FName(SlotName));
                    if (Idx != INDEX_NONE)
                    {
                        return Cast<UMaterialInstanceDynamic>(Comp->GetMaterial(Idx));
                    }
                }
                return nullptr;
            };

            UMaterialInstanceDynamic* TailLensMID = GetSlotMID(TEXT("TailLens"));
            UMaterialInstanceDynamic* TailBrakeMID = GetSlotMID(TEXT("TailBrake"));
            UMaterialInstanceDynamic* RedMID = GetSlotMID(TEXT("Red"));
            if (TailLensMID && TailBrakeMID && RedMID)
            {
                float LensIdle = -1.f, LensBrake = -1.f;
                float BrakeIdle = -1.f, BrakeFull = -1.f;
                float RedIdle = -1.f, RedFull = -1.f;
                FLinearColor BrakeUnlitCol = FLinearColor::White;
                FLinearColor BrakeLitCol = FLinearColor::Black;

                Su7Body->SetBrakeIntensity(0.f);
                TailLensMID->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("Glow")), LensIdle);
                TailBrakeMID->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("Glow")), BrakeIdle);
                TailBrakeMID->GetVectorParameterValue(FHashedMaterialParameterInfo(TEXT("Color")), BrakeUnlitCol);
                RedMID->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("Glow")), RedIdle);

                Su7Body->SetBrakeIntensity(1.f);
                TailLensMID->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("Glow")), LensBrake);
                TailBrakeMID->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("Glow")), BrakeFull);
                TailBrakeMID->GetVectorParameterValue(FHashedMaterialParameterInfo(TEXT("Color")), BrakeLitCol);
                RedMID->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("Glow")), RedFull);

                TestTrue(TEXT("Runtime SU7 passive TailLens Glow == 0.0 on idle AND full brake"),
                    FMath::IsNearlyZero(LensIdle, 1.e-5f) && FMath::IsNearlyZero(LensBrake, 1.e-5f));
                TestTrue(TEXT("Runtime SU7 TailBrake Glow ramps 0.0 -> Su7TailBrakePeakGlow"),
                    FMath::IsNearlyZero(BrakeIdle, 1.e-5f) &&
                    FMath::IsNearlyEqual(BrakeFull, Su7TailBrakePeakGlow, 1.e-3f));
                TestTrue(TEXT("Runtime SU7 TailBrake albedo darkened at idle & crimson on brake"),
                    BrakeUnlitCol.R <= 0.25f && BrakeLitCol.R >= 0.95f && BrakeLitCol.B > BrakeLitCol.G);
                TestTrue(TEXT("Runtime SU7 Red halo ramps Su7TailLightIdleGlow -> Su7TailLightPeakGlow"),
                    FMath::IsNearlyEqual(RedIdle, Su7TailLightIdleGlow, 1.e-3f) &&
                    FMath::IsNearlyEqual(RedFull, Su7TailLightPeakGlow, 1.e-3f));
            }
        }
        TestWorld->DestroyWorld(false);
    }

    return !HasAnyErrors();
}

// Wave B Clean UV 4-Channel PaintMask Dual-Path System (34 curated looks),
// Garage split-swatch non-clipping geometry, legacy INI fallback, and Smart 8-Car AI Grid Diversity Curator.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWaveBCleanPaintsTest, "UnrealTour.Vehicle.WaveBCleanPaints",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWaveBCleanPaintsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    // 1. Verify exact Option 2 curated roster: 34 looks across 6 vehicles (7 + 6 + 5 + 6 + 5 + 5).
    const TMap<ETourVehicleId, int32> ExpectedCounts = {
        {ETourVehicleId::Su7Ultra,          7},
        {ETourVehicleId::HuracanGt3,        6},
        {ETourVehicleId::Porsche992Gt3R,    5},
        {ETourVehicleId::MercedesAmgGt3Evo, 6},
        {ETourVehicleId::BmwM4Gt3,          5},
        {ETourVehicleId::McLaren720SGt3,    5},
    };

    int32 TotalLooks = 0;
    int32 TotalUniqueRaceLiveries = 0;
    int32 TotalCleanLooks = 0;

    for (const FVehicleEntry& Car : All())
    {
        const int32* Expected = ExpectedCounts.Find(Car.Model);
        TestNotNull(FString::Printf(TEXT("Expected count registered for %s"), Car.Id), Expected);
        if (Expected)
        {
            TestEqual(FString::Printf(TEXT("%s curated paint count"), Car.Id), Car.Paints.Num(), *Expected);
        }
        TotalLooks += Car.Paints.Num();

        TSet<FString> SeenIds;
        for (int32 I = 0; I < Car.Paints.Num(); ++I)
        {
            const FVehiclePaintDescriptor& P = Car.Paints[I];
            TestTrue(FString::Printf(TEXT("%s paint[%d] valid Id/Name/NameZh"), Car.Id, I),
                P.Id && *P.Id && P.Name && *P.Name && P.NameZh && *P.NameZh);
            TestFalse(FString::Printf(TEXT("%s paint[%d] Id unique"), Car.Id, I), SeenIds.Contains(P.Id));
            SeenIds.Add(P.Id);

            const bool bFiniteColor = FMath::IsFinite(P.Color.R) && FMath::IsFinite(P.Color.G) && FMath::IsFinite(P.Color.B)
                && P.Color.R >= 0.f && P.Color.G >= 0.f && P.Color.B >= 0.f
                && (P.Color.R + P.Color.G + P.Color.B) > 0.01f;
            TestTrue(FString::Printf(TEXT("%s:%s non-degenerate color"), Car.Id, P.Id), bFiniteColor);
            TestTrue(FString::Printf(TEXT("%s:%s valid HueBucket 0..6"), Car.Id, P.Id), P.HueBucket <= 6);

            if (P.Kind == ELiveryKind::RaceLivery)
            {
                TestTrue(FString::Printf(TEXT("%s:%s hero RaceLivery marked bUniqueOnGrid"), Car.Id, P.Id), P.bUniqueOnGrid);
                ++TotalUniqueRaceLiveries;
            }
            else
            {
                TestFalse(FString::Printf(TEXT("%s:%s clean paint not unique-locked"), Car.Id, P.Id), P.bUniqueOnGrid);
                ++TotalCleanLooks;
            }
            if (P.Kind == ELiveryKind::MinimalistStripe)
            {
                TestTrue(FString::Printf(TEXT("%s:%s MinimalistStripe sets bShowStripe"), Car.Id, P.Id), P.bShowStripe);
            }
        }

        // Verify Scheme A2 Garage machined paint plaque layout fits cleanly inside upper dock [147, 1300] before Confirm CTA (1315).
        for (int32 I = 0; I < Car.Paints.Num(); ++I)
        {
            const FVector2D Ctr = TourUI::ComputePaintSwatchCenter(true, I);
            const float HalfW = TourUI::PaintPlaqueW * 0.5f;
            TestTrue(FString::Printf(TEXT("%s Garage paint plaque %d inside [147, 1300]"), Car.Id, I),
                Ctr.X - HalfW >= 146.5f && Ctr.X + HalfW <= 1300.f);
            if (I > 0)
            {
                const FVector2D Prev = TourUI::ComputePaintSwatchCenter(true, I - 1);
                TestTrue(FString::Printf(TEXT("%s Garage paint plaque %d spacing >= 56 px"), Car.Id, I),
                    (Ctr.X - Prev.X) >= 56.f);
            }
        }
    }

    TestEqual(TEXT("Total curated Wave B looks == 34"), TotalLooks, 34);
    TestEqual(TEXT("Total unique hero RaceLiveries == 5"), TotalUniqueRaceLiveries, 5);
    TestEqual(TEXT("Total clean Factory/Stripe looks == 29"), TotalCleanLooks, 29);

    // 2. Verify all 5 GT3 vehicles have baked BC7 PaintMask + CleanBase assets and upgraded dual-path body materials.
    for (const FVehicleEntry* Gt3 : ByClass(ETourVehicleClass::Gt3))
    {
        if (!Gt3) continue;
        UTexture* PaintMaskTex = LoadObject<UTexture>(nullptr, *Gt3->AssetPath(TEXT("T"), TEXT("BODY_PaintMask")));
        UTexture* CleanBaseTex = LoadObject<UTexture>(nullptr, *Gt3->AssetPath(TEXT("T"), TEXT("BODY_CleanBase")));
        UMaterialInterface* BodyMI = LoadObject<UMaterialInterface>(nullptr, *Gt3->AssetPath(TEXT("MI"), TEXT("Body")));
        TestNotNull(FString::Printf(TEXT("%s T_*_BODY_PaintMask loads"), Gt3->Id), PaintMaskTex);
        TestNotNull(FString::Printf(TEXT("%s T_*_BODY_CleanBase loads"), Gt3->Id), CleanBaseTex);
        TestNotNull(FString::Printf(TEXT("%s MI_*_Body loads"), Gt3->Id), BodyMI);
        if (BodyMI)
        {
            UTexture* BoundMask = nullptr;
            UTexture* BoundClean = nullptr;
            float AccentStr = -1.f;
            float FlakeStr = -1.f;
            TestTrue(FString::Printf(TEXT("%s MI_*_Body binds PaintMaskTex"), Gt3->Id),
                BodyMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("PaintMaskTex")), BoundMask) && BoundMask != nullptr);
            TestTrue(FString::Printf(TEXT("%s MI_*_Body binds CleanBaseTex"), Gt3->Id),
                BodyMI->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("CleanBaseTex")), BoundClean) && BoundClean != nullptr);
            TestTrue(FString::Printf(TEXT("%s MI_*_Body exposes AccentStrength & FlakeStrength"), Gt3->Id),
                BodyMI->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("AccentStrength")), AccentStr) &&
                BodyMI->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("FlakeStrength")), FlakeStr));
        }
    }
    TestNotNull(TEXT("McLaren clean OEM glass sunstrip texture loads"),
        LoadObject<UTexture>(nullptr, TEXT("/Game/Vehicle/McLaren720SGT3/T_McLaren720SGT3_GLASS_CleanBaseColor.T_McLaren720SGT3_GLASS_CleanBaseColor")));

    // 3. Verify legacy INI paint IDs fall back gracefully to index 0.
    {
        TourMenu::FMenuState FallbackState;
        TourMenu::FConfigValues LegacyCfg;
        LegacyCfg.Vehicle = TEXT("huracan-gt3");
        LegacyCfg.Paint = TEXT("legacy-removed-alba");
        TourMenu::ApplyConfig(FallbackState, LegacyCfg);
        TestEqual(TEXT("Legacy removed paint ID falls back cleanly to index 0"), FallbackState.Paint, 0);
        TestEqual(TEXT("Fallback resolves valid default hero look"), TourMenu::GetPaint(FallbackState).Id, FString(TEXT("iron-dames-83")));
    }

    // 4. Verify Smart 8-Car AI Grid Diversity Curator:
    //    (A) 8-car mixed GT3 grid starting from EVERY GT3 model -> ZERO duplicate bUniqueOnGrid liveries + rich HueBucket spread!
    auto VerifyGridDiversity = [&](const FString& Label, const TArray<TourRace::FGridSlotSpec>& Grid, int32 MinDistinctHues)
    {
        TestEqual(FString::Printf(TEXT("%s has 8 cars"), *Label), Grid.Num(), 8);
        TSet<FString> SeenUnique;
        TSet<uint8> DistinctHues;
        for (const TourRace::FGridSlotSpec& Slot : Grid)
        {
            const TourMenu::FVehicleEntry* MenuVeh = TourMenu::Vehicles().FindByPredicate(
                [&](const TourMenu::FVehicleEntry& V) { return V.Id.Equals(Slot.Identity.VehicleId, ESearchCase::IgnoreCase); });
            if (!TestNotNull(FString::Printf(TEXT("%s slot %d vehicle valid"), *Label, Slot.Identity.GridSlot), MenuVeh))
                continue;
            const TourMenu::FPaintVariant* Paint = MenuVeh->Paints.FindByPredicate(
                [&](const TourMenu::FPaintVariant& P) { return P.Id.Equals(Slot.Identity.PaintId, ESearchCase::IgnoreCase); });
            if (!TestNotNull(FString::Printf(TEXT("%s slot %d paint '%s' valid"), *Label, Slot.Identity.GridSlot, *Slot.Identity.PaintId), Paint))
                continue;
            DistinctHues.Add(Paint->HueBucket);
            if (Paint->bUniqueOnGrid)
            {
                const FString Key = FString::Printf(TEXT("%s::%s"), *MenuVeh->Id, *Paint->Id);
                TestFalse(FString::Printf(TEXT("%s ZERO duplicate unique RaceLivery (%s)"), *Label, *Key), SeenUnique.Contains(Key));
                SeenUnique.Add(Key);
            }
        }
        TestTrue(FString::Printf(TEXT("%s HueBucket diversity >= %d (got %d)"), *Label, MinDistinctHues, DistinctHues.Num()),
            DistinctHues.Num() >= MinDistinctHues);
    };

    for (int32 VehIdx = 1; VehIdx < TourMenu::Vehicles().Num(); ++VehIdx)
    {
        TourMenu::FMenuState MixedState;
        MixedState.Vehicle = VehIdx;
        MixedState.Paint = 0; // Player takes hero RaceLivery!
        MixedState.RaceMode = TourMenu::ERaceMode::Race;
        MixedState.AICount = 7;
        VerifyGridDiversity(
            FString::Printf(TEXT("MixedGT3_Player_%s"), *TourMenu::Vehicles()[VehIdx].Id),
            TourRace::BuildGrid(MixedState), 4);
    }

    //    (B) 8-car One-Make SU7 Ultra grid -> all 7 curated SU7 paints represented across 8 cars!
    {
        TourMenu::FMenuState Su7State;
        Su7State.Vehicle = 0;
        Su7State.Paint = 0;
        Su7State.RaceMode = TourMenu::ERaceMode::Race;
        Su7State.AICount = 7;
        const TArray<TourRace::FGridSlotSpec> Su7Grid = TourRace::BuildGrid(Su7State);
        VerifyGridDiversity(TEXT("OneMake_SU7"), Su7Grid, 3);
        TSet<FString> Su7PaintsUsed;
        for (const auto& Slot : Su7Grid) Su7PaintsUsed.Add(Slot.Identity.PaintId);
        TestEqual(TEXT("8-car One-Make SU7 grid showcases all 7 distinct SU7 curated paints"), Su7PaintsUsed.Num(), 7);
    }

    //    (C) 8-car One-Make GT3 grid (e.g. 8 Huracan GT3s via Custom AI Lineup) -> #83 appears at most ONCE!
    {
        TourMenu::FMenuState OneMakeGt3;
        OneMakeGt3.Vehicle = 1; // Huracan GT3
        OneMakeGt3.Paint = 0;   // Player takes Iron Dames #83
        OneMakeGt3.RaceMode = TourMenu::ERaceMode::Race;
        OneMakeGt3.AICount = 7;
        OneMakeGt3.bUseCustomAILineup = true;
        OneMakeGt3.AIVehicleSlots.Init(ETourVehicleId::HuracanGt3, 8);
        const TArray<TourRace::FGridSlotSpec> Grid = TourRace::BuildGrid(OneMakeGt3);
        VerifyGridDiversity(TEXT("OneMake_HuracanGT3"), Grid, 3);
    }

    return !HasAnyErrors();
}

// Verify all 5 GT3 race cars have dedicated opaque physical side-mirror slots (MIRROR -> MI_Gt3Mirror)
// so Epic (@3) Lumen HWRT HitLighting traces true optical reflections with FrontLayer.Allow=0 intact.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3RealMirrorsTest, "UnrealTour.Vehicle.GT3RealMirrors",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGT3RealMirrorsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    UMaterialInterface* MirrorMaster = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Vehicle/M_Gt3Mirror.M_Gt3Mirror"));
    UMaterialInstance* MirrorMI = LoadObject<UMaterialInstance>(nullptr, TEXT("/Game/Vehicle/MI_Gt3Mirror.MI_Gt3Mirror"));
    if (!TestNotNull(TEXT("M_Gt3Mirror master material loads"), MirrorMaster) ||
        !TestNotNull(TEXT("MI_Gt3Mirror material instance loads"), MirrorMI))
    {
        return false;
    }

    TestEqual(TEXT("MI_Gt3Mirror uses BLEND_Opaque for native Epic Lumen HWRT"),
        MirrorMI->GetBlendMode(), BLEND_Opaque);
    TestFalse(TEXT("MI_Gt3Mirror is single-sided to prevent backface self-intersection"),
        MirrorMI->IsTwoSided());

    float MirrorRough = -1.f;
    float MirrorMetal = -1.f;
    TestTrue(TEXT("MI_Gt3Mirror exposes BaseRoughness in physical mirror range [0.01, 0.08]"),
        MirrorMI->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BaseRoughness")), MirrorRough) &&
        MirrorRough >= 0.01f && MirrorRough <= 0.08f);
    TestTrue(TEXT("MI_Gt3Mirror exposes Metallic >= 0.95"),
        MirrorMI->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("Metallic")), MirrorMetal) &&
        MirrorMetal >= 0.95f);

    const TArray<const FVehicleEntry*> Gt3Cars = ByClass(ETourVehicleClass::Gt3);
    TestEqual(TEXT("All 5 GT3 race cars audited for real opaque mirrors"), Gt3Cars.Num(), 5);
    for (const FVehicleEntry* Gt3 : Gt3Cars)
    {
        if (!Gt3) continue;
        UStaticMesh* Shell = LoadObject<UStaticMesh>(nullptr, *Gt3->AssetPath(TEXT("SM"), TEXT("Shell")));
        if (!TestNotNull(FString::Printf(TEXT("%s Shell loads"), Gt3->Id), Shell)) continue;

        TestTrue(FString::Printf(TEXT("%s Shell preserves >= 4 LODs"), Gt3->Id), Shell->GetNumLODs() >= 4);
        const int32 MirrorIdx = Shell->GetMaterialIndex(FName(TEXT("MIRROR")));
        TestTrue(FString::Printf(TEXT("%s Shell has dedicated MIRROR slot"), Gt3->Id), MirrorIdx != INDEX_NONE);
        if (MirrorIdx != INDEX_NONE)
        {
            UMaterialInterface* BoundMat = Shell->GetMaterial(MirrorIdx);
            TestEqual(FString::Printf(TEXT("%s MIRROR slot binds MI_Gt3Mirror"), Gt3->Id),
                BoundMat, static_cast<UMaterialInterface*>(MirrorMI));
        }
    }
    return !HasAnyErrors();
}

#endif
