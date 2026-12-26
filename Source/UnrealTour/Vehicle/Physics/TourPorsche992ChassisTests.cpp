#include "TourVehicle.h"
#include "TourSuspensionGeometry.h"
#include "TourContact.h"
#include "TourTireMF62.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Item 189A (physics-1): Deterministic verification of Porsche 911 GT3 R (992)
// rear-engine 39/61 chassis, KW V6 suspension spec, double-wishbone front &
// 5-link rear kinematics, floor contract, staggered MF6.2 tires, polar inertia
// scale, 960 Hz SolveClassifiedFootprint wiring, and 100% bit-identical zero
// regression for HuracanGt3 and Su7Ultra.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPorsche992ChassisTest, "UnrealTour.Physics.Porsche992Chassis",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPorsche992ChassisTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PORSCHE992_CHASSIS %s"), *Msg);
    };

    // =========================================================================
    // 1. Named Constants & Differentiated Suspension Spec
    // =========================================================================
    {
        using namespace TourVehicle;
        const FSuspensionSpec P992 = FSuspensionSpec::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        const FSuspensionSpec Hur = FSuspensionSpec::ForVehicle(ETourVehicleId::HuracanGt3);

        TestTrue(TEXT("Porsche 992 suspension spec is active"), P992.bUseSpec);
        TestEqual(TEXT("Porsche 992 front wheel rate = 84000 N/m"), P992.FrontWheelRateNPerM, 84000.0, 1e-12);
        TestEqual(TEXT("Porsche 992 rear wheel rate = 108000 N/m"), P992.RearWheelRateNPerM, 108000.0, 1e-12);
        TestTrue(TEXT("Porsche 992 softer front spring than Huracan"), P992.FrontWheelRateNPerM < Hur.FrontWheelRateNPerM);
        TestTrue(TEXT("Porsche 992 stiffer rear spring than Huracan"), P992.RearWheelRateNPerM > Hur.RearWheelRateNPerM);
        TestTrue(TEXT("Porsche 992 stiffer front ARB than Huracan (+12.8% front LLTD bias)"),
            P992.AntiRollFrontNPerM > Hur.AntiRollFrontNPerM);
        TestTrue(TEXT("Porsche 992 softer rear ARB than Huracan (hairpin exit traction)"),
            P992.AntiRollRearNPerM < Hur.AntiRollRearNPerM);
        TestEqual(TEXT("Porsche 992 total ARB stiffness preserved at 40 kN/m"),
            P992.AntiRollFrontNPerM + P992.AntiRollRearNPerM, 40000.0, 1e-9);
        TestTrue(TEXT("Porsche 992 firmer KW V6 low-speed bump & rebound than Huracan"),
            P992.LowSpeedBumpNsPerM > Hur.LowSpeedBumpNsPerM &&
            P992.LowSpeedReboundNsPerM > Hur.LowSpeedReboundNsPerM);
        TestEqual(TEXT("Porsche 992 damper knee = 0.17 m/s"), P992.DamperKneeMps, 0.17, 1e-12);
        TestEqual(TEXT("Porsche 992 front/rear heave packer onset = 20/26 mm"),
            P992.FrontHeavePackerStartM, 0.020, 1e-12);
        TestEqual(TEXT("Porsche 992 rear heave packer onset = 26 mm"),
            P992.RearHeavePackerStartM, 0.026, 1e-12);
        TestTrue(TEXT("Porsche 992 stronger front static negative camber than Huracan"),
            P992.StaticFrontCamberRad < Hur.StaticFrontCamberRad);
        TestTrue(TEXT("Porsche 992 flatter rear static camber than Huracan"),
            P992.StaticRearCamberRad > Hur.StaticRearCamberRad);
        TestTrue(TEXT("Porsche 992 greater rear static toe-in than Huracan (+0.30 vs +0.25 deg)"),
            P992.StaticRearToeInRad > Hur.StaticRearToeInRad);
        TestTrue(TEXT("Porsche 992 lower flat-6 boxer CG height than Huracan (0.41 vs 0.42 m)"),
            P992.CgHeightM < Hur.CgHeightM);
        TestEqual(TEXT("Porsche 992 CG height = 0.41 m"), P992.CgHeightM, 0.41, 1e-12);
        TestTrue(TEXT("Porsche 992 polar inertia scale == (0.96, 1.08, 1.10)"),
            FMath::IsNearlyEqual(P992.InertiaTensorScale.X, 0.96, 1e-12) &&
            FMath::IsNearlyEqual(P992.InertiaTensorScale.Y, 1.08, 1e-12) &&
            FMath::IsNearlyEqual(P992.InertiaTensorScale.Z, 1.10, 1e-12));

        Print(FString::Printf(
            TEXT("spec K=(%.0f/%.0f) ARB=(%.0f/%.0f) C_low=(%.0f/%.0f) CG=%.2fm Iscale=(%.2f,%.2f,%.2f)"),
            P992.FrontWheelRateNPerM, P992.RearWheelRateNPerM,
            P992.AntiRollFrontNPerM, P992.AntiRollRearNPerM,
            P992.LowSpeedBumpNsPerM, P992.LowSpeedReboundNsPerM,
            P992.CgHeightM,
            P992.InertiaTensorScale.X, P992.InertiaTensorScale.Y, P992.InertiaTensorScale.Z));
    }

    // =========================================================================
    // 2. Bit-Identical Zero Regression (HuracanGt3 & Su7Ultra)
    // =========================================================================
    {
        using namespace TourVehicle;
        const FSuspensionSpec Su7 = FSuspensionSpec::ForVehicle(ETourVehicleId::Su7Ultra);
        const FSuspensionSpec Hur = FSuspensionSpec::ForVehicle(ETourVehicleId::HuracanGt3);

        TestFalse(TEXT("SU7 Ultra keeps legacy MassScale path (bUseSpec == false)"), Su7.bUseSpec);
        TestTrue(TEXT("SU7 Ultra InertiaTensorScale is exact (1,1,1)"),
            Su7.InertiaTensorScale == FVector(1., 1., 1.));
        TestTrue(TEXT("Huracan GT3 InertiaTensorScale is exact (1,1,1)"),
            Hur.InertiaTensorScale == FVector(1., 1., 1.));

        const double TestTravels[] = { -0.05, 0.0, 0.025, 0.055 };
        const double TestVels[] = { -0.35, -0.08, 0.0, 0.12, 0.45 };
        for (double Tr : TestTravels)
        {
            for (double V : TestVels)
            {
                TestTrue(TEXT("DamperForceSpec(Huracan) bit-identical to DamperForceGT3"),
                    DamperForceSpec(Hur, V) == DamperForceGT3(V));
                TestTrue(TEXT("DamperTangentSpec(Huracan) bit-identical to DamperTangentGT3"),
                    DamperTangentSpec(Hur, V) == DamperTangentGT3(V));
                for (int32 Axle = 0; Axle < 2; ++Axle)
                {
                    const bool bFront = (Axle == 0);
                    const FCornerLoad A = CornerLoadSpec(Hur, 3200.0, Tr, V, bFront);
                    const FCornerLoad B = CornerLoadGT3(3200.0, Tr, V, bFront);
                    TestTrue(TEXT("CornerLoadSpec(Huracan) bit-identical to CornerLoadGT3"),
                        A.Spring == B.Spring && A.Damper == B.Damper &&
                        A.BumpStop == B.BumpStop && A.Load == B.Load);
                }
            }
        }

        const double ArbTravel[4] = { 0.032, 0.018, 0.036, 0.024 };
        double LoadSpec[4] = { 4200., 3100., 5400., 4300. };
        double LoadGt3[4] = { 4200., 3100., 5400., 4300. };
        double ArbSpecArr[4] = {}, ArbGt3Arr[4] = {};
        AntiRollSpec(Hur, ArbTravel, LoadSpec, ArbSpecArr);
        AntiRollGT3(ArbTravel, LoadGt3, ArbGt3Arr);
        for (int32 I = 0; I < 4; ++I)
        {
            TestTrue(TEXT("AntiRollSpec(Huracan) bit-identical to AntiRollGT3"),
                LoadSpec[I] == LoadGt3[I] && ArbSpecArr[I] == ArbGt3Arr[I]);
        }

        const TourSurface::FFloorConfig FloorHur =
            TourContact::MakeFloorConfigForVehicle(ETourVehicleId::HuracanGt3, true);
        const TourSurface::FFloorConfig FloorLegacy = TourContact::MakeFloorConfig(true);
        TestTrue(TEXT("MakeFloorConfigForVehicle(HuracanGt3) bit-identical to MakeFloorConfig(true)"),
            FloorHur.ClearanceM == FloorLegacy.ClearanceM &&
            FloorHur.StiffnessNPerM == FloorLegacy.StiffnessNPerM &&
            FloorHur.DamperNsPerM == FloorLegacy.DamperNsPerM &&
            FloorHur.MaxForceN == FloorLegacy.MaxForceN &&
            FloorHur.FrictionMu == FloorLegacy.FrictionMu &&
            FloorHur.CgFromFrontM == FloorLegacy.CgFromFrontM &&
            FloorHur.WheelbaseM == FloorLegacy.WheelbaseM &&
            FloorHur.TrackM == FloorLegacy.TrackM);

        const TourTireMF62::FMF62Params HurF =
            TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, true);
        const TourTireMF62::FMF62Params HurFRef = TourTireMF62::FMF62Params::PirelliDheGT3Front();
        const TourTireMF62::FMF62Params HurR =
            TourTireMF62::FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, false);
        const TourTireMF62::FMF62Params HurRRef = TourTireMF62::FMF62Params::PirelliDheGT3Rear();
        TestTrue(TEXT("ForGt3Axle(HuracanGt3, front) bit-identical to PirelliDheGT3Front()"),
            HurF.NominalLoadN == HurFRef.NominalLoadN &&
            HurF.UnloadedRadiusM == HurFRef.UnloadedRadiusM &&
            HurF.PKy1 == HurFRef.PKy1 && HurF.PKy2 == HurFRef.PKy2);
        TestTrue(TEXT("ForGt3Axle(HuracanGt3, rear) bit-identical to PirelliDheGT3Rear()"),
            HurR.NominalLoadN == HurRRef.NominalLoadN &&
            HurR.UnloadedRadiusM == HurRRef.UnloadedRadiusM &&
            HurR.PKx1 == HurRRef.PKx1 && HurR.PDx2 == HurRRef.PDx2 &&
            HurR.PKy1 == HurRRef.PKy1 && HurR.PKy2 == HurRRef.PKy2 && HurR.PEy2 == HurRRef.PEy2);
    }

    // =========================================================================
    // 3. 992 Double-Wishbone Front & Multi-Link Rear Kinematics
    // =========================================================================
    {
        using namespace TourSuspension;
        const FVehicleGeometry P992 = FVehicleGeometry::MakeForVehicle(ETourVehicleId::Porsche992Gt3R);
        const FVehicleGeometry Hur = FVehicleGeometry::MakeForVehicle(ETourVehicleId::HuracanGt3);

        TestEqual(TEXT("Porsche 992 wheelbase = 2.519 m"), P992.WheelbaseM, 2.519, 1e-9);
        TestEqual(TEXT("Porsche 992 front track = 1.630 m"), P992.TrackFrontM, 1.630, 1e-9);
        TestEqual(TEXT("Porsche 992 rear track = 1.630 m"), P992.TrackRearM, 1.630, 1e-9);
        TestEqual(TEXT("Porsche 992 CG height = 0.410 m"), P992.CgHeightM, 0.410, 1e-9);
        TestEqual(TEXT("Porsche 992 front brake share = 57.5%"), P992.FrontLeft.Hardpoints.BrakeShare, 0.575, 1e-9);
        TestEqual(TEXT("Porsche 992 rear brake share = 42.5%"), P992.RearLeft.Hardpoints.BrakeShare, 0.425, 1e-9);
        TestEqual(TEXT("Porsche 992 RWD drive share = 0/1"), P992.FrontLeft.Hardpoints.DriveShare, 0.0, 1e-9);
        TestEqual(TEXT("Porsche 992 rear drive share = 1.0"), P992.RearLeft.Hardpoints.DriveShare, 1.0, 1e-9);

        const FKinematics P992F0 = P992.Kinematics(0, 0.0);
        const FKinematics P992F40 = P992.Kinematics(0, 0.04);
        const FKinematics HurF40 = Hur.Kinematics(0, 0.04);

        const FKinematics P992R0 = P992.Kinematics(2, 0.0);
        const FKinematics P992R20 = P992.Kinematics(2, 0.02);
        const FKinematics P992R40 = P992.Kinematics(2, 0.04);
        const FKinematics HurR0 = Hur.Kinematics(2, 0.0);

        const double P992FrontCam40Deg = FMath::RadiansToDegrees(P992F40.CamberRad);
        const double HurFrontCam40Deg = FMath::RadiansToDegrees(HurF40.CamberRad);
        const double P992FrontCasterDeg = FMath::RadiansToDegrees(P992F0.CasterRad);
        const double P992FrontToe40Deg = FMath::RadiansToDegrees(P992F40.ToeRad);
        const double P992RearCam40Deg = FMath::RadiansToDegrees(P992R40.CamberRad);
        const double P992RearToe20Deg = FMath::RadiansToDegrees(P992R20.ToeRad);
        const double P992RearToe40Deg = FMath::RadiansToDegrees(P992R40.ToeRad);

        Print(FString::Printf(
            TEXT("kinematics F@40mm(cam=%.3fdeg vs Hur=%.3fdeg, toe=%.3fdeg, caster=%.2fdeg, RC=%.4fm, antiDive=%.2f%%) R@40mm(cam=%.3fdeg, toe=%.3fdeg, antiSquat=%.2f%% vs Hur=%.2f%%)"),
            P992FrontCam40Deg, HurFrontCam40Deg, P992FrontToe40Deg, P992FrontCasterDeg,
            P992F0.RollCenterHeightM, P992F0.AntiDivePct,
            P992RearCam40Deg, P992RearToe40Deg, P992R0.AntiSquatPct, HurR0.AntiSquatPct));

        TestTrue(TEXT("Front double-wishbone bump camber @ +40 mm in [-1.25, -1.10] deg"),
            P992FrontCam40Deg >= -1.25 && P992FrontCam40Deg <= -1.10);
        TestTrue(TEXT("Porsche 992 front bump camber gain stronger than Huracan"),
            P992FrontCam40Deg < HurFrontCam40Deg);
        TestTrue(TEXT("Front caster angle in [6.5, 7.2] deg"),
            P992FrontCasterDeg >= 6.5 && P992FrontCasterDeg <= 7.2);
        TestTrue(TEXT("Front anti-dive in [20%, 25%]"),
            P992F0.AntiDivePct >= 20.0 && P992F0.AntiDivePct <= 25.0);
        TestTrue(TEXT("Front static roll-center height in [0.03, 0.08] m"),
            P992F0.RollCenterHeightM >= 0.03 && P992F0.RollCenterHeightM <= 0.08);
        TestTrue(TEXT("Front bump-steer @ +40 mm <= 0.10 deg"),
            FMath::Abs(P992FrontToe40Deg) <= 0.10);
        TestTrue(TEXT("Rear 5-link bump camber @ +40 mm in [-0.85, -0.65] deg"),
            P992RearCam40Deg >= -0.85 && P992RearCam40Deg <= -0.65);
        TestTrue(TEXT("Rear RWD anti-squat in [24%, 30%] and greater than Huracan"),
            P992R0.AntiSquatPct >= 24.0 && P992R0.AntiSquatPct <= 30.0 &&
            P992R0.AntiSquatPct > HurR0.AntiSquatPct);
        TestTrue(TEXT("Rear progressive bump toe-in @ +40 mm in [+0.10, +0.22] deg"),
            P992RearToe40Deg >= 0.10 && P992RearToe40Deg <= 0.22 &&
            P992RearToe40Deg > P992RearToe20Deg && P992RearToe20Deg > 0.0);
    }

    // =========================================================================
    // 4. Floor Config Contract
    // =========================================================================
    {
        const TourSurface::FFloorConfig Floor =
            TourContact::MakeFloorConfigForVehicle(ETourVehicleId::Porsche992Gt3R, true);
        TestEqual(TEXT("Porsche 992 static splitter height = 0.0580 m"),
            TourContact::Porsche992FloorStaticHeightM, 0.0580, 1e-12);
        TestEqual(TEXT("Porsche 992 floor plank clearance = 0.006 m"), Floor.ClearanceM, 0.006, 1e-12);
        TestEqual(TEXT("Porsche 992 floor CG-to-front-splitter overhang = 2.20 m"), Floor.CgFromFrontM, 2.20, 1e-12);
        TestEqual(TEXT("Porsche 992 floor span = 2.20 + 0.9824 m"), Floor.WheelbaseM, 2.20 + 0.9824, 1e-12);
        TestEqual(TEXT("Porsche 992 floor skid width = 1.24 m"), Floor.TrackM, 1.24, 1e-12);
        TestTrue(TEXT("Porsche 992 floor config values are finite"),
            FMath::IsFinite(Floor.ClearanceM) && FMath::IsFinite(Floor.StiffnessNPerM) &&
            FMath::IsFinite(Floor.DamperNsPerM) && FMath::IsFinite(Floor.MaxForceN) &&
            FMath::IsFinite(Floor.FrictionMu) && FMath::IsFinite(Floor.CgFromFrontM) &&
            FMath::IsFinite(Floor.WheelbaseM) && FMath::IsFinite(Floor.TrackM));
    }

    // =========================================================================
    // 5. MF6.2 Staggered Tire & Hairpin Traction Verification
    // =========================================================================
    {
        using namespace TourTireMF62;
        const FMF62Params P992F = FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, true);
        const FMF62Params P992R = FMF62Params::ForGt3Axle(ETourVehicleId::Porsche992Gt3R, false);
        const FMF62Params HurR = FMF62Params::ForGt3Axle(ETourVehicleId::HuracanGt3, false);

        TestEqual(TEXT("Porsche 992 front shares Pirelli DHE PDy1 = 1.58"), P992F.PDy1, 1.58, 1e-12);
        TestEqual(TEXT("Porsche 992 front shares Pirelli DHE PDx1 = 1.56"), P992F.PDx1, 1.56, 1e-12);
        TestEqual(TEXT("Porsche 992 rear shares Pirelli DHE PDy1 = 1.58"), P992R.PDy1, 1.58, 1e-12);
        TestEqual(TEXT("Porsche 992 rear shares Pirelli DHE PDx1 = 1.56"), P992R.PDx1, 1.56, 1e-12);
        TestTrue(TEXT("Porsche 992 staggered nominal load Rear > Front (4020 > 2720 N)"),
            P992R.NominalLoadN > P992F.NominalLoadN);
        TestEqual(TEXT("Porsche 992 front nominal load = 2720 N"), P992F.NominalLoadN, 2720.0, 1e-9);
        TestEqual(TEXT("Porsche 992 rear nominal load = 4020 N"), P992R.NominalLoadN, 4020.0, 1e-9);
        TestEqual(TEXT("Porsche 992 front radius = 0.340 m"), P992F.UnloadedRadiusM, 0.340, 1e-9);
        TestEqual(TEXT("Porsche 992 rear carcass radius = 0.355 m"), P992R.UnloadedRadiusM, 0.355, 1e-9);

        // Hairpin exit longitudinal peak comparison:
        // 61% rear-engine Porsche (Fz = 4800 N) vs 58% mid-engine Huracan (Fz = 4450 N).
        double P992RearFxPeak = 0.0;
        double HurRearFxPeak = 0.0;
        for (int32 S = 1; S <= 300; ++S)
        {
            const double Kappa = static_cast<double>(S) * 0.001;
            FMF62Input InP992;
            InP992.LoadN = 4800.0;
            InP992.SlipRatio = Kappa;
            InP992.ForwardSpeedMps = 22.0;
            P992RearFxPeak = FMath::Max(P992RearFxPeak, Evaluate(InP992, P992R).FxN);

            FMF62Input InHur = InP992;
            InHur.LoadN = 4450.0;
            HurRearFxPeak = FMath::Max(HurRearFxPeak, Evaluate(InHur, HurR).FxN);
        }
        TestTrue(TEXT("Porsche 992 61% rear hairpin exit Fx_peak strictly exceeds Huracan 58% rear"),
            P992RearFxPeak > HurRearFxPeak + 300.0);

        // Finite monotonic lateral force build to peak & negative pneumatic trail reversal past peak.
        for (int32 Axle = 0; Axle < 2; ++Axle)
        {
            const FMF62Params& Params = (Axle == 0) ? P992F : P992R;
            double PeakMu = 0.0;
            const double AlphaPeakRad = FindPeakLateralSlipAngleRad(Params.NominalLoadN, 0.0, Params, &PeakMu);
            TestTrue(TEXT("Porsche 992 tire peak lateral mu stays near Pirelli DHE 1.58"),
                FMath::IsNearlyEqual(PeakMu, 1.58, 0.02));

            double PrevFy = -1.0;
            for (int32 K = 0; K <= 8; ++K)
            {
                const double Alpha = -AlphaPeakRad * (static_cast<double>(K) / 8.0);
                FMF62Input In;
                In.LoadN = Params.NominalLoadN;
                In.SlipAngleRad = Alpha;
                In.ForwardSpeedMps = 40.0;
                const FMF62Output Out = Evaluate(In, Params);
                TestTrue(TEXT("Lateral force finite and monotonically increasing up to alpha_peak"),
                    FMath::IsFinite(Out.FyN) && Out.FyN >= PrevFy - 1e-3);
                PrevFy = Out.FyN;
            }

            FMF62Input PastPeak;
            PastPeak.LoadN = Params.NominalLoadN;
            PastPeak.SlipAngleRad = -1.25 * AlphaPeakRad;
            PastPeak.ForwardSpeedMps = 40.0;
            const FMF62Output OutPast = Evaluate(PastPeak, Params);

            FMF62Input DeepSlide = PastPeak;
            DeepSlide.SlipAngleRad = -FMath::DegreesToRadians(12.0);
            const FMF62Output OutDeep = Evaluate(DeepSlide, Params);

            TestTrue(TEXT("Porsche 992 MF6.2 pneumatic trail reverses negative past peak slip"),
                FMath::IsFinite(OutPast.PneumaticTrailM) && OutPast.PneumaticTrailM < 0.0 &&
                OutDeep.PneumaticTrailM < -0.005);
        }

        Print(FString::Printf(
            TEXT("MF62 hairpin Fx_peak: P992(4800N)=%.1fN vs Huracan(4450N)=%.1fN (+%.1f%%)"),
            P992RearFxPeak, HurRearFxPeak, 100.0 * (P992RearFxPeak / HurRearFxPeak - 1.0)));
    }

    // =========================================================================
    // 6. 960 Hz SolveClassifiedFootprint Wiring Smoke
    // =========================================================================
    {
        const TourVehicleRegistry::FVehicleEntry& P992Entry =
            TourVehicleRegistry::ByKind(ETourVehicleId::Porsche992Gt3R);
        const TourUltra::FVehicleProfile P992Prof = TourVehicleRegistry::MakeProfile(P992Entry);

        auto MakeBody = [&](double ZPosM, double SpeedMps)
        {
            TourContact::FBody Body;
            Body.X = FVector(0.0, 0.0, ZPosM);
            Body.V = FVector(SpeedMps, 0.0, 0.0);
            Body.W = FVector::ZeroVector;
            Body.R = FQuat::Identity;
            Body.MassKg = P992Prof.MassKg;
            Body.Gravity = -9.81;
            const FVector BoxI = TourSuspension::ComputeBoxInertia(P992Prof.MassKg, 4.669, 2.049, 0.64);
            const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::Porsche992Gt3R).InertiaTensorScale;
            Body.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
            return Body;
        };

        auto MakeState = [&]()
        {
            TourUltra::FVehicleState St;
            St.ApplyProfile(P992Prof);
            St.bContactFootprint = true;
            St.bUnsprungDynamics = false; // direct spring verification at exact prescribed heave
            St.bUseTireMF62 = true;
            St.bSurfaceActive = true;
            St.bAeroGT = false;
            St.bSteeringActive = true;
            return St;
        };

        TourContact::FControls Ctrl;
        Ctrl.Grip = 1.0;

        // 6a. Static rest (Z = 0.50 m, zero heave): check 39/61 weight distribution & static alignment.
        TourUltra::FVehicleState StRest = MakeState();
        TourUltra::FBattery BatRest;
        TourContact::FResult ResRest;
        TourContact::SolveClassified(
            MakeBody(0.50, 20.0), Ctrl, BatRest, 1.0 / 960.0, 1,
            [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            ResRest, &StRest,
            [](const TourContact::FPoint&) { return 0; });

        const double FrontRestN = ResRest.Tires[0].LoadN + ResRest.Tires[1].LoadN;
        const double RearRestN = ResRest.Tires[2].LoadN + ResRest.Tires[3].LoadN;
        const double TotalRestN = FrontRestN + RearRestN;
        const double FrontShare = FrontRestN / FMath::Max(1.0, TotalRestN);

        TestTrue(TEXT("SolveClassifiedFootprint rest ledger validates cleanly"), ResRest.Ledger.Validate());
        TestTrue(TEXT("SolveClassifiedFootprint forces & torques finite"),
            FMath::IsFinite(ResRest.Force.X) && FMath::IsFinite(ResRest.Force.Y) && FMath::IsFinite(ResRest.Force.Z) &&
            FMath::IsFinite(ResRest.Torque.X) && FMath::IsFinite(ResRest.Torque.Y) && FMath::IsFinite(ResRest.Torque.Z));
        TestEqual(TEXT("Porsche 992 static front load share matches 39.0%"), FrontShare, 0.39, 0.005);
        TestEqual(TEXT("Porsche 992 FL static camber wired (-1.8 deg * SideSign)"),
            FMath::RadiansToDegrees(ResRest.Tires[0].CamberRad), 1.8, 0.01);
        TestEqual(TEXT("Porsche 992 RL static camber wired (-2.4 deg * SideSign)"),
            FMath::RadiansToDegrees(ResRest.Tires[2].CamberRad), 2.4, 0.01);
        TestEqual(TEXT("Porsche 992 RR static toe-in wired (+0.30 deg)"),
            FMath::RadiansToDegrees(ResRest.Tires[3].SlipAngleRad), 0.30, 0.01);

        // 6b. +15 mm heave compression (Z = 0.485 m, below 20 mm heave packer):
        // verify exact 84 kN/m front and 108 kN/m rear FSuspensionSpec spring rate dispatch!
        TourUltra::FVehicleState StBump = MakeState();
        TourUltra::FBattery BatBump;
        TourContact::FResult ResBump;
        constexpr double HeaveM = 0.015;
        TourContact::SolveClassified(
            MakeBody(0.50 - HeaveM, 0.0), Ctrl, BatBump, 1.0 / 960.0, 1,
            [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            ResBump, &StBump,
            [](const TourContact::FPoint&) { return 0; });

        const double DeltaFrontSpringN = ResBump.Tires[0].SpringN - ResRest.Tires[0].SpringN;
        const double DeltaRearSpringN = ResBump.Tires[2].SpringN - ResRest.Tires[2].SpringN;
        TestEqual(TEXT("Front spring delta matches Porsche 84 kN/m rate (1260 N at 15 mm)"),
            DeltaFrontSpringN, TourVehicle::Porsche992Susp::FrontWheelRateNPerM * HeaveM, 1.0);
        TestEqual(TEXT("Rear spring delta matches Porsche 108 kN/m rate (1620 N at 15 mm)"),
            DeltaRearSpringN, TourVehicle::Porsche992Susp::RearWheelRateNPerM * HeaveM, 1.0);

        // 6c. Multi-substep 960 Hz full active unsprung + aero + MF6.2 smoke run (16 substeps = 1 frame @ 60 Hz).
        TourUltra::FVehicleState StFull = MakeState();
        StFull.bUnsprungDynamics = true;
        StFull.bAeroGT = true;
        TourUltra::FBattery BatFull;
        TourContact::FResult ResFull;
        TourContact::SolveClassified(
            MakeBody(0.50, 45.0), Ctrl, BatFull, 1.0 / 60.0, 16,
            [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            ResFull, &StFull,
            [](const TourContact::FPoint&) { return 0; });

        TestTrue(TEXT("960 Hz full active Porsche 992 smoke run validates ledger"), ResFull.Ledger.Validate());
        TestTrue(TEXT("960 Hz full active Porsche 992 tires all positive & finite"),
            ResFull.Tires[0].LoadN > 1000.0 && ResFull.Tires[1].LoadN > 1000.0 &&
            ResFull.Tires[2].LoadN > 2000.0 && ResFull.Tires[3].LoadN > 2000.0);

        Print(FString::Printf(
            TEXT("960Hz smoke frontShare=%.3f dFrontSpring=%.1fN dRearSpring=%.1fN fullLoads=(%.0f,%.0f,%.0f,%.0f)"),
            FrontShare, DeltaFrontSpringN, DeltaRearSpringN,
            ResFull.Tires[0].LoadN, ResFull.Tires[1].LoadN, ResFull.Tires[2].LoadN, ResFull.Tires[3].LoadN));
    }

    return true;
}
#endif
