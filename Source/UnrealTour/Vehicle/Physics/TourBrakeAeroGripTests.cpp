#include "TourBrakeAero.h"
#include "TourBrakeGrip.h"
#include "TourTire.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeAeroTest, "UnrealTour.Drive.BrakeAero",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeAeroTest::RunTest(const FString&)
{
    using namespace TourBrakeAero;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEAERO %s"), *Text);
    };
    const FActiveAeroSpec GT3 = FActiveAeroSpec::Su7ActiveAero();
    const FActiveAeroSpec Base = FActiveAeroSpec::Baseline();

    // 1. Coast / acceleration aero is identical to the calibrated curves.
    {
        FAeroBrakeInput In;
        In.SpeedMps = 300. / 3.6;
        In.BrakePedal = 0.;
        In.RideHeightFrontM = In.RideHeightRearM = .10;
        In.CoolantTempC = 25.;
        const auto Coast = StaticEvaluate(GT3, 0., In);
        Print(FString::Printf(TEXT("coast300 drag=%.3f down=%.3f deploy=%.3f"), Coast.DragN, Coast.DownforceN, Coast.Deploy));
        TestTrue(TEXT("Coast drag at 300 km/h is the calibrated 3062.5 N"),
            FMath::Abs(Coast.DragN - 3062.5) < .05);
        TestTrue(TEXT("Coast downforce at 300 km/h is the calibrated ClA 0.48 curve"),
            FMath::Abs(Coast.DownforceN - .5 * 1.225 * .48 * FMath::Square(300. / 3.6)) < .05);
        TestTrue(TEXT("Baseline spec has no braking aero delta"),
            Base.BrakeDeltaClA == 0. && Base.BrakeDeltaCdA == 0. &&
            FMath::Abs(StaticEvaluate(Base, 1., In).DragN - Coast.DragN) < 1e-9);
        TestTrue(TEXT("Wheel downforce sums to total downforce"),
            FMath::Abs(Coast.WheelDownN[0] + Coast.WheelDownN[1] + Coast.WheelDownN[2] + Coast.WheelDownN[3] -
                Coast.DownforceN) < 1e-6);
        TestTrue(TEXT("Level coasting front balance stays 40 percent"),
            FMath::Abs(Coast.FrontBalance - .40) < 1e-6);
        // DragAtSpeed helper at deploy 0 is the compat curve.
        TestTrue(TEXT("DragAtSpeed matches production curve"),
            FMath::Abs(DragAtSpeed(300. / 3.6, GT3) - 3062.5) < .05);
    }

    // 2. Braking deploy adds downforce and drag at the right scale.
    {
        FAeroBrakeInput In;
        In.SpeedMps = 300. / 3.6;
        In.BrakePedal = 1.;
        In.RideHeightFrontM = In.RideHeightRearM = .10;
        In.CoolantTempC = 25.;
        const auto Deployed = StaticEvaluate(GT3, 1., In);
        const double ExpectedDown = .5 * 1.225 * .95 * FMath::Square(300. / 3.6);
        const double ExpectedDrag = .5 * 1.225 * .10 * FMath::Square(300. / 3.6);
        Print(FString::Printf(TEXT("deploy1 at 300: drag=%.1f down=%.1f extra_drag=%.1f extra_down=%.1f front=%.3f"),
            Deployed.DragN, Deployed.DownforceN, Deployed.ExtraDragN, Deployed.ExtraDownN, Deployed.FrontBalance));
        TestTrue(TEXT("Active aero adds the specified downforce"),
            FMath::Abs(Deployed.ExtraDownN - ExpectedDown) < .1 * ExpectedDown + 1. && Deployed.ExtraDownN > 3900.);
        TestTrue(TEXT("Active aero adds the specified drag"),
            FMath::Abs(Deployed.ExtraDragN - ExpectedDrag) < .1 * ExpectedDrag + 1. && Deployed.ExtraDragN > 400.);
        TestTrue(TEXT("Braking downforce shifts forward toward 44 percent"),
            Deployed.FrontBalance > .41 && Deployed.FrontBalance < .44);
        TestTrue(TEXT("Total downforce equals base plus extra"),
            FMath::Abs(Deployed.DownforceN - (.5 * 1.225 * 1.43 * FMath::Square(300. / 3.6))) < 2.);
        TestTrue(TEXT("Side force and yaw moment stay finite"),
            FMath::IsFinite(Deployed.SideForceN) && FMath::IsFinite(Deployed.YawMomentNm));
        // Quadratic speed scaling.
        In.SpeedMps = 100. / 3.6;
        const auto Slow = StaticEvaluate(GT3, 1., In);
        const double Ratio = Slow.ExtraDownN / FMath::Max(1., Deployed.ExtraDownN);
        TestTrue(TEXT("Extra downforce scales with speed squared"),
            FMath::Abs(Ratio - 1. / 9.) < .01);
        TestTrue(TEXT("Cooling airflow rises with deploy and speed"),
            Deployed.CoolingAirflow > StaticEvaluate(GT3, 0., In).CoolingAirflow &&
            CoolingAirflow(80., 1.) > CoolingAirflow(10., 1.) &&
            CoolingAirflow(80., 1.) <= 1.6);
    }

    // 3. Deploy target and actuator dynamics.
    {
        TestTrue(TEXT("No deploy below pedal threshold"), DeployTarget(GT3, 80., .02) == 0.);
        TestTrue(TEXT("No deploy below minimum speed"), DeployTarget(GT3, 3., 1.) == 0.);
        TestTrue(TEXT("Full pedal at 300 km/h deploys fully"),
            FMath::Abs(DeployTarget(GT3, 300. / 3.6, 1.) - 1.) < 1e-9);
        TestTrue(TEXT("Deploy target rises with speed and pedal"),
            DeployTarget(GT3, 20., 1.) > DeployTarget(GT3, 10., 1.) &&
            DeployTarget(GT3, 60., .8) > DeployTarget(GT3, 60., .2));
        FAeroBrakeState State;
        ResetState(State);
        FAeroBrakeInput In;
        In.SpeedMps = 80.;
        In.BrakePedal = 1.;
        In.Dt = 1. / 120.;
        double DeployAtTau = 0.;
        for (int32 K = 0; K < 120; ++K)
        {
            const auto Out = Step(State, GT3, In);
            if (K == 14) DeployAtTau = Out.Deploy;
        }
        Print(FString::Printf(TEXT("deploy at ~1 tau=%.3f after 1s=%.3f"), DeployAtTau, State.Deploy));
        TestTrue(TEXT("Actuator approaches 63 percent after one attack time constant"),
            DeployAtTau > .5 && DeployAtTau < .75);
        TestTrue(TEXT("Actuator reaches full deploy within a second"), State.Deploy > .999);
        In.BrakePedal = 0.;
        double ReleaseAtTau = 0.;
        for (int32 K = 0; K < 120; ++K)
        {
            const auto Out = Step(State, GT3, In);
            if (K == 20) ReleaseAtTau = Out.Deploy;
        }
        TestTrue(TEXT("Actuator releases after braking"), State.Deploy < .05 && ReleaseAtTau > .05);
    }

    // 4. Rate independence and robustness.
    {
        FAeroBrakeState A, B;
        ResetState(A);
        ResetState(B);
        FAeroBrakeInput In;
        In.SpeedMps = 60.;
        In.BrakePedal = 1.;
        for (int32 K = 0; K < 30; ++K)
        {
            In.Dt = 1. / 30.;
            Step(A, GT3, In);
        }
        for (int32 K = 0; K < 240; ++K)
        {
            In.Dt = 1. / 240.;
            Step(B, GT3, In);
        }
        TestTrue(TEXT("Deploy dynamics are rate independent within 1 percent"),
            FMath::Abs(A.Deploy - B.Deploy) < .01);
        FAeroBrakeInput Bad;
        Bad.SpeedMps = std::numeric_limits<double>::quiet_NaN();
        Bad.BrakePedal = std::numeric_limits<double>::quiet_NaN();
        Bad.Dt = std::numeric_limits<double>::quiet_NaN();
        Bad.PitchRad = Bad.RollRad = Bad.YawRad = std::numeric_limits<double>::quiet_NaN();
        const auto Out = Step(A, GT3, Bad);
        TestTrue(TEXT("Non-finite aero inputs stay finite"),
            FMath::IsFinite(Out.DragN) && FMath::IsFinite(Out.DownforceN) &&
            FMath::IsFinite(Out.Deploy) && Out.DownforceN >= 0. && Out.DragN >= 0.);
        // Roll/yaw/pitch inputs remain finite and physical.
        FAeroBrakeInput Att;
        Att.SpeedMps = 50.;
        Att.BrakePedal = .8;
        Att.PitchRad = -.04;
        Att.RollRad = .03;
        Att.YawRad = .08;
        Att.RideHeightFrontM = .06;
        Att.RideHeightRearM = .08;
        const auto AttOut = StaticEvaluate(GT3, .7, Att);
        TestTrue(TEXT("Attitude inputs keep downforce and balance physical"),
            AttOut.DownforceN > 0. && AttOut.FrontBalance > .25 && AttOut.FrontBalance < .65 &&
            FMath::Abs(AttOut.SideForceN) > 1. && FMath::Abs(AttOut.YawMomentNm) > 1.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeGripTest, "UnrealTour.Drive.BrakeGrip",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeGripTest::RunTest(const FString&)
{
    using namespace TourBrakeGrip;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEGRIP %s"), *Text);
    };

    // 1. Compounds and parameter application.
    {
        const FCompoundSpec Road = FCompoundSpec::RoadPS4S();
        const FCompoundSpec Race = FCompoundSpec::RaceSlickGT3();
        const FCompoundSpec Dhe = FCompoundSpec::PirelliDheGT3();
        const FCompoundSpec Wet = FCompoundSpec::WetIntermediate();
        const FCompoundSpec End = FCompoundSpec::EnduranceSlick();
        Print(FString::Printf(TEXT("mu road=%.2f race=%.2f dhe=%.2f wet=%.2f endurance=%.2f race_grass/dry=%.4f"),
            Road.DryMu, Race.DryMu, Dhe.DryMu, Wet.DryMu, End.DryMu, Race.GrassMu / Race.DryMu));
        TestTrue(TEXT("Race compound raises dry grip 18 percent and stays 1.44 for SU7 Ultra"),
            FMath::Abs(Race.DryMu - 1.44) < 1e-9 && FMath::Abs(Race.DryMu / Road.DryMu - 1.18) < .005);
        TestTrue(TEXT("Pirelli P Zero DHE GT3 compound sits in real FIA GT3 rubbered-in slick band [1.58, 1.62] with realistic surface ordering"),
            Dhe.DryMu >= 1.58 && Dhe.DryMu <= 1.62 &&
            Dhe.DryMu > Dhe.KerbMu && Dhe.KerbMu > Dhe.WetMu &&
            Dhe.WetMu > Dhe.GravelMu && Dhe.GravelMu > Dhe.GrassMu &&
            Dhe.WetMu < Road.WetMu && Dhe.GrassMu <= Road.GrassMu);
        TestTrue(TEXT("Race compound lowers load sensitivity"),
            Race.LoadSlope < Road.LoadSlope && Race.LoadRefN > Road.LoadRefN);
        TestTrue(TEXT("Surface ratios are preserved for the race compound"),
            FMath::Abs(Race.GrassMu / Race.DryMu - .50 / 1.22) < 1e-9 &&
            Race.KerbMu > Race.WetMu && Race.WetMu > Race.GravelMu && Race.GravelMu > Race.GrassMu);
        TestTrue(TEXT("Wet and endurance compounds sit between road and race"),
            Wet.WetMu > Race.WetMu && Wet.DryMu < Race.DryMu && End.DryMu < Race.DryMu && End.DryMu > Road.DryMu);
        TourTire::FParams Params;
        ApplyCompound(Dhe, Params);
        TestTrue(TEXT("ApplyCompound writes PirelliDheGT3 parameters cleanly"),
            FMath::Abs(Params.SurfaceMu[0] - Dhe.DryMu) < 1e-9 &&
            FMath::Abs(Params.SurfaceMu[1] - Dhe.WetMu) < 1e-9 &&
            FMath::Abs(Params.SurfaceMu[2] - Dhe.KerbMu) < 1e-9 &&
            FMath::Abs(Params.SurfaceMu[3] - Dhe.GrassMu) < 1e-9 &&
            FMath::Abs(Params.SurfaceMu[4] - Dhe.GravelMu) < 1e-9 &&
            FMath::Abs(Params.LoadRefN - Dhe.LoadRefN) < 1e-9 &&
            FMath::Abs(Params.LoadSlope - Dhe.LoadSlope) < 1e-9 &&
            FMath::Abs(Params.LoadClampMin - Dhe.LoadClampMin) < 1e-9 &&
            FMath::Abs(Params.LoadClampMax - Dhe.LoadClampMax) < 1e-9 &&
            FMath::Abs(Params.RelaxLatM - Dhe.RelaxLatM) < 1e-9);
        ApplyCompound(Race, Params);
        TestTrue(TEXT("ApplyCompound writes the tire parameters"),
            FMath::Abs(Params.SurfaceMu[0] - 1.44) < 1e-9 && FMath::Abs(Params.LoadRefN - 6600.) < 1e-9 &&
            FMath::Abs(Params.LoadSlope - .06) < 1e-9 && FMath::Abs(Params.SurfaceMu[3] / Params.SurfaceMu[0] - .50 / 1.22) < 1e-9);
        ApplyCompound(Road, Params);
        TestTrue(TEXT("Road compound restores legacy tire parameters"),
            FMath::Abs(Params.SurfaceMu[0] - 1.22) < 1e-9 && FMath::Abs(Params.SurfaceMu[3] - .50) < 1e-9 &&
            FMath::Abs(Params.LoadRefN - 6000.) < 1e-9 && FMath::Abs(Params.LoadSlope - .08) < 1e-9);
        // Load sensitivity: race compound is flatter under load transfer.
        const double RoadHi = GripAtLoad(9000., 1.22, 6000., .08);
        const double RaceHi = GripAtLoad(9000., 1.44, 6600., .06);
        TestTrue(TEXT("Race compound delivers more absolute grip at high load"), RaceHi > RoadHi * 1.15);
        TestTrue(TEXT("Zero load or mu gives zero grip"),
            GripAtLoad(0., 1.4, 6600., .06) == 0. && GripAtLoad(5000., 0., 6600., .06) == 0.);
        // Weight transfer and max decel.
        const double Transfer = WeightTransferN(2435., 1.5, .45, 3.0);
        Print(FString::Printf(TEXT("weight transfer 1.5g=%.1f N maxdecel race=%.3f g road=%.3f g"),
            Transfer, MaxDecelG(1.44, 6600., .06, 2435., 2000., 2500., .013),
            MaxDecelG(1.22, 6000., .08, 2435., 2000., 2500., .013)));
        TestTrue(TEXT("Weight transfer at 1.5 g is ~5.4 kN"), FMath::Abs(Transfer - 2435. * 9.81 * 1.5 * .45 / 3.) < 1.);
        TestTrue(TEXT("Race compound raises max decel estimate"),
            MaxDecelG(1.44, 6600., .06, 2435., 2000., 2500., .013) >
            MaxDecelG(1.22, 6000., .08, 2435., 2000., 2500., .013) + .15);
    }

    // 2. Deceleration math and stop-distance estimates.
    {
        const double Req = RequiredDecelG(300. / 3.6, 100. / 3.6, 200.);
        Print(FString::Printf(TEXT("required 300->100 in 200m = %.4f g, 190m = %.4f g, 185m = %.4f g"),
            Req, RequiredDecelG(300. / 3.6, 100. / 3.6, 190.),
            RequiredDecelG(300. / 3.6, 100. / 3.6, 185.)));
        TestTrue(TEXT("200 m requires 1.573 g"), FMath::Abs(Req - 1.573) < .002);
        TestTrue(TEXT("Constant decel distance inverts the requirement"),
            FMath::Abs(ConstantDecelDistanceM(300. / 3.6, 100. / 3.6, Req) - 200.) < .01);
        const double Road = EstimatedStopDistanceM(300. / 3.6, 100. / 3.6, 1.22, 6000., .08, .48, .72, 2435., .40);
        const double Race = EstimatedStopDistanceM(300. / 3.6, 100. / 3.6, 1.44, 6600., .06, 1.43, .82, 2435., .44);
        const double Endurance = EstimatedStopDistanceM(300. / 3.6, 100. / 3.6, 1.38, 6500., .065, 1.43, .82, 2435., .44);
        Print(FString::Printf(TEXT("estimated 300->100: road=%.1f m race=%.1f m endurance=%.1f m"),
            Road, Race, Endurance));
        TestTrue(TEXT("Road model estimate matches measured 237 m within 4 percent"),
            FMath::Abs(Road - 236.9) / 236.9 < .04);
        TestTrue(TEXT("Race package estimate is under 200 m and above 170 m"), Race > 170. && Race < 200.);
        TestTrue(TEXT("Endurance compound is between road and race"), Endurance > Race && Endurance < Road);
        TestTrue(TEXT("Higher mu always shortens stop distance"),
            EstimatedStopDistanceM(300. / 3.6, 100. / 3.6, 1.55, 6600., .06, 1.43, .82, 2435., .44) < Race);
        // Launch envelope shape.
        const FLaunchEnvelopeSpec L = FLaunchEnvelopeSpec::Default();
        TestTrue(TEXT("Launch envelope low-speed scale is below one and ramps to one"),
            FMath::Abs(LaunchEnvelopeScale(0., L) - L.LowSpeedScale) < 1e-9 &&
            FMath::Abs(LaunchEnvelopeScale(80., L) - 1.) < 1e-9 &&
            LaunchEnvelopeScale(30., L) > LaunchEnvelopeScale(5., L) &&
            LaunchEnvelopeScale(30., L) < 1.);
        FLaunchEnvelopeSpec Off = L;
        Off.bEnabled = false;
        TestTrue(TEXT("Disabled launch envelope returns one"), LaunchEnvelopeScale(5., Off) == 1.);
        TestTrue(TEXT("Default launch gain is calibrated near one"), L.TractionGain > .98 && L.TractionGain < 1.06);
    }

    // 3. Production state defaults and rollback.
    {
        TourUltra::FVehicleState Active;
        TestTrue(TEXT("Active state applies race compound to production tire params"),
            Active.bBrakePackage && FMath::Abs(Active.Params.SurfaceMu[0] - 1.44) < 1e-9 &&
            FMath::Abs(Active.Params.LoadRefN - 6600.) < 1e-9 && Active.LaunchEnvelope.bEnabled);
        TestTrue(TEXT("Active state initializes controller, regen and aero states"),
            Active.BrakeControllerState.bInitialized && Active.RegenState.bInitialized &&
            Active.AeroBrakeState.bInitialized && Active.BrakeControllerState.Thermal[0].DiscBulkC == 40.);
        TourUltra::FVehicleState Compat;
        Compat.ResetCompat();
        TestTrue(TEXT("Compat restores road compound, params and disables package"),
            !Compat.bBrakePackage && FMath::Abs(Compat.Params.SurfaceMu[0] - 1.22) < 1e-9 &&
            FMath::Abs(Compat.Params.LoadRefN - 6000.) < 1e-9 &&
            FMath::Abs(Compat.Params.LoadSlope - .08) < 1e-9 &&
            FMath::Abs(Compat.Params.RelaxLatM - .26) < 1e-9 && !Compat.LaunchEnvelope.bEnabled);
        // Active reset after compat restores the active package.
        Compat.Reset();
        TestTrue(TEXT("Reset after compat restores active package"),
            Compat.bBrakePackage && FMath::Abs(Compat.Params.SurfaceMu[0] - 1.44) < 1e-9);
        // Non-finite robustness of grip helpers.
        const double NF = std::numeric_limits<double>::quiet_NaN();
        TestTrue(TEXT("Grip helper is finite on non-finite inputs"),
            FMath::IsFinite(GripAtLoad(NF, NF, NF, NF)) && FMath::IsFinite(RequiredDecelG(NF, NF, NF)));
    }
    return true;
}
#endif
