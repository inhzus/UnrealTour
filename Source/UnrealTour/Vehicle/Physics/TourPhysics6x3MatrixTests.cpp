#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourBrakePlanner.h"
#include "TourCollisionModel.h"
#include "TourContact.h"
#include "TourContactGeometry.h"
#include "TourContactSim.h"
#include "TourHaptics.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourTireMF62.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourRacingDriver.h"
#include "../../TourRoute.h"
#include "../../TourSettings.h"
#include "../../Track/SuzukaCircuitBuilder.h"
#include "../../Track/TourGroundSurfaceGrid.h"
#include "../../Track/TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 310 (Wave B — physics team): Unified 6 Cars x 4 Circuits Matrix Audit (+MonzaGP, Item 404)
// & Wave B P2 Hardening Regression Suite (P2-1 through P2-11 + all Wave A/B invariants).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics6x3MatrixAuditTest, "UnrealTour.Physics.Matrix6x3Audit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics6x3MatrixAuditTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR MATRIX6X3 %s"), *Msg);
    };

    const ETourVehicleId AllCars[6] = {
        ETourVehicleId::Su7Ultra,
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    const TourTrackRegistry::ETourCircuitId AllCircuits[4] = {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP,
    };

    auto MakeStaticBody = [](const FVehicleEntry& Entry, const TourUltra::FVehicleProfile& Prof,
        double SpeedMps, double GroundZM = 0.0)
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, GroundZM + 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    // =========================================================================
    // 1. [P2-1] Non-bAeroGT GT3 Aero Pitch Lever Arm (SI Meters, No 100x Shrink)
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bAeroGT = false;
            VS.bUnsprungDynamics = false;
            TourUltra::FBattery Pack;
            TourContact::FControls Ctrl;
            TourContact::FResult Res;
            TourContact::SolveClassified(
                MakeStaticBody(Entry, Prof, 70.0), Ctrl, Pack, 1.0 / 960.0, 1,
                [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                Res, &VS, [](const TourContact::FPoint&) { return 0; });

            const double WheelbaseM = Prof.FrontAxleM + Prof.RearAxleM;
            const double LeverM = Prof.FrontAeroBalance * WheelbaseM - Prof.RearAxleM;
            // In UE left-handed coordinates, (Forward * LeverM) ^ (-Up * DownN) = +Right * (LeverM * DownN);
            // for CP behind CG (LeverM < 0), TorqueAero.Y < 0 (nose-up restoring pitch moment).
            const double ExpectedPitchNm = LeverM * Res.Power.DownN;
            TestTrue(FString::Printf(TEXT("P2-1 %s non-bAeroGT aero pitch lever=%.4fm matches exact SI torque (%.1f vs %.1f Nm)"),
                    Entry.Id, LeverM, Res.Ledger.TorqueAero.Y, ExpectedPitchNm),
                LeverM < -0.05 &&
                Res.Power.DownN > 4000.0 &&
                FMath::IsNearlyEqual(Res.Ledger.TorqueAero.Y, ExpectedPitchNm, 1.0) &&
                FMath::Abs(Res.Ledger.TorqueAero.Y) > 200.0 &&
                Res.Ledger.Validate());
        }
    }

    // =========================================================================
    // 2. [P2-2] Kinematic Bump-Steer ToeRad Sign-Convention (+ToeRad = Toe-In)
    // =========================================================================
    {
        using namespace TourSuspension;

        // 2a. Synthetic front-mounted tie rod: pulling front of upright inboard (-Y) in bump
        //     must yield strictly positive ToeRad (toe-in); pushing it outboard (+Y) must yield negative ToeRad (toe-out).
        FCornerGeometry BaseCorner = FVehicleGeometry::MakeSU7().FrontRight;
        // Front-mounted tie rod (X > 0): high inner pivot (InnerZ > OuterZ) extends horizontally in bump -> pushes front outboard -> toe-out (< 0).
        FCornerGeometry PushOutCorner = BaseCorner;
        PushOutCorner.Hardpoints.TieRodInner = FVector(+0.18, -0.45, +0.08);
        PushOutCorner.Hardpoints.TieRodOuter = FVector(+0.18, -0.10, +0.00);
        // Front-mounted tie rod (X > 0): low inner pivot (InnerZ < OuterZ) shortens horizontally in bump -> pulls front inboard -> toe-in (> 0).
        FCornerGeometry PullInCorner = BaseCorner;
        PullInCorner.Hardpoints.TieRodInner = FVector(+0.18, -0.45, -0.08);
        PullInCorner.Hardpoints.TieRodOuter = FVector(+0.18, -0.10, +0.00);

        const double PushOutToeDeg = FMath::RadiansToDegrees(PushOutCorner.AtTravel(0.04).ToeRad);
        const double PullInToeDeg = FMath::RadiansToDegrees(PullInCorner.AtTravel(0.04).ToeRad);
        TestTrue(FString::Printf(TEXT("P2-2 geometric sign convention: front pull-in=%.3fdeg (>0 toe-in), front push-out=%.3fdeg (<0 toe-out)"),
                PullInToeDeg, PushOutToeDeg),
            PullInToeDeg > 0.25 && PushOutToeDeg < -0.25);

        // 2b. All 6 cars produce true geometric rear bump toe-in (ToeRad > 0 at +40 mm bump).
        for (const ETourVehicleId Id : AllCars)
        {
            const FVehicleGeometry Geom = FVehicleGeometry::MakeForVehicle(Id);
            const FKinematics R0 = Geom.Kinematics(2, 0.0);
            const FKinematics R40 = Geom.Kinematics(2, 0.04);
            const double RearToe40Deg = FMath::RadiansToDegrees(R40.ToeRad);
            TestTrue(FString::Printf(TEXT("P2-2 car[%d] rear geometric bump toe-in @ +40 mm = %+.3f deg (> 0)"),
                    VehicleIdIndex(Id), RearToe40Deg),
                FMath::Abs(R0.ToeRad) < 1e-6 && RearToe40Deg > 0.05 && RearToe40Deg < 1.5);
        }
    }

    // =========================================================================
    // 3. [P2-3] 3-Car Pileup Contact Accumulator & Barrier Envelope Guard
    // =========================================================================
    {
        using namespace TourCollisionModel;

        // 3a. 3-car sandwich (2 simultaneous CarChassis hits: left + right) preserves both
        //     without overwriting and keeps ShouldElevateBarrierEnvelope() == false.
        FStepContactAccumulator Pileup;
        Pileup.Record(FVector(0.5, -1.0, 0.0), 4.0, 2.0, 1300.0, ECollisionSurface::CarChassis, true);
        Pileup.Record(FVector(0.5, +1.0, 0.0), 4.0, 2.0, 1300.0, ECollisionSurface::CarChassis, true);
        const FTourCollisionEvent PileupEv = Pileup.BuildCollisionEvent(FVector(-1.0, 0.0, 0.0));
        TestTrue(TEXT("P2-3a: 3-car sandwich records 2 CarCar pairs with balanced centroid and no barrier elevation"),
            Pileup.CarCar.PairCount == 2 &&
            Pileup.Barrier.PairCount == 0 &&
            !Pileup.ShouldElevateBarrierEnvelope() &&
            PileupEv.bValid &&
            FMath::Abs(PileupEv.LocalPointM.Y) < 1e-6);

        // 3b. Heavy Car-Car hit + light grazing barrier brush (0.20 m/s <= BarrierEnvelopeMinClosingVnMps = 0.35 m/s):
        //     both categories recorded independently AND barrier envelope stays FALSE (tight 0.8 rad/s cap).
        FStepContactAccumulator CarPlusBrush;
        CarPlusBrush.Record(FVector(0.8, -0.95, 0.0), 6.0, 3.0, 1325.0, ECollisionSurface::CarChassis, true);
        CarPlusBrush.Record(FVector(0.0, +1.00, 0.0), 0.20, 10.0, 0.0, ECollisionSurface::ArmcoBarrier, true);
        const FTourCollisionEvent BrushEv = CarPlusBrush.BuildCollisionEvent(FVector(-0.5, +2.0, 0.0));
        TestTrue(TEXT("P2-3b: Car-Car + grazing barrier brush preserves both slots and keeps Car-Car 0.8 rad/s envelope"),
            CarPlusBrush.CarCar.bHasRealTouch &&
            CarPlusBrush.Barrier.bHasRealTouch &&
            !CarPlusBrush.ShouldElevateBarrierEnvelope() &&
            BrushEv.Material == static_cast<uint8>(ECollisionSurface::CarChassis) &&
            FMath::IsNearlyEqual(BrushEv.ClosingVnMps, 6.0, 1e-6) &&
            FMath::IsNearlyEqual(BrushEv.TangentialVtMps, 10.0, 1e-6));

        // 3c. Real barrier impact (> 0.35 m/s) elevates barrier envelope cleanly.
        FStepContactAccumulator RealWall;
        RealWall.Record(FVector(1.5, +0.9, 0.0), 2.5, 4.0, 0.0, ECollisionSurface::ConcreteWall, true);
        TestTrue(TEXT("P2-3c: Real barrier impact (> 0.35 m/s) elevates barrier envelope"),
            RealWall.ShouldElevateBarrierEnvelope());
    }

    // =========================================================================
    // 4. [P2-4] Single Source of Truth for Track Widths & Per-Car TrackHalfM RC
    // =========================================================================
    {
        using namespace TourSuspension;
        const double ExpectedTrackM[6] = {
            1.7000, // Su7Ultra
            1.5984, // HuracanGt3
            1.6300, // Porsche992Gt3R
            1.6400, // MercedesAmgGt3Evo
            1.6300, // BmwM4Gt3
            1.6500, // McLaren720SGt3
        };
        for (int32 I = 0; I < 6; ++I)
        {
            const ETourVehicleId Id = AllCars[I];
            const FVehicleEntry& Spec = GetVehicleSpec(Id);
            const FVehicleGeometry Geom = FVehicleGeometry::MakeForVehicle(Id);
            TestTrue(FString::Printf(TEXT("P2-4 %s unified track=%.4fm across Registry, FVehicleGeometry, and FHardpoints.TrackHalfM"),
                    Spec.Id, ExpectedTrackM[I]),
                FMath::IsNearlyEqual(Spec.TrackM, ExpectedTrackM[I], 1e-4) &&
                FMath::IsNearlyEqual(Geom.TrackFrontM, ExpectedTrackM[I], 1e-4) &&
                FMath::IsNearlyEqual(Geom.TrackRearM, ExpectedTrackM[I], 1e-4) &&
                FMath::IsNearlyEqual(Geom.FrontLeft.Hardpoints.TrackHalfM, 0.5 * ExpectedTrackM[I], 1e-4) &&
                FMath::IsNearlyEqual(Geom.RearLeft.Hardpoints.TrackHalfM, 0.5 * ExpectedTrackM[I], 1e-4));
        }

        // Verify RollCenterHeightM responds directly to H.TrackHalfM (not hardcoded 0.85 m).
        FCornerGeometry Narrow = FVehicleGeometry::MakeGT3().FrontLeft;
        FCornerGeometry Wide = Narrow;
        Narrow.Hardpoints.TrackHalfM = 0.72;
        Wide.Hardpoints.TrackHalfM = 0.96;
        const double RcNarrow = Narrow.Static().RollCenterHeightM;
        const double RcWide = Wide.Static().RollCenterHeightM;
        TestTrue(FString::Printf(TEXT("P2-4 RollCenterHeightM depends on H.TrackHalfM (narrow=%.5fm vs wide=%.5fm)"),
                RcNarrow, RcWide),
            FMath::Abs(RcWide - RcNarrow) > 0.005);
    }

    // =========================================================================
    // 5. [P2-5] Per-Car Contact Patch Half-Width Wired into QueryFootprint
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bContactFootprint = true;
            VS.bUnsprungDynamics = false;
            TourUltra::FBattery Pack;
            TourContact::FControls Ctrl;
            TourContact::FResult Res;
            double CapturedHW[4] = {};
            int32 CallIdx = 0;
            TourContact::SolveClassifiedFootprint(
                MakeStaticBody(Entry, Prof, 25.0), Ctrl, Pack, 1.0 / 960.0, 1,
                [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                Res, &VS,
                [](const TourContact::FPoint&) { return 0; },
                [&](const FVector& Center, const FVector& LongAxis, const FVector& LatAxis,
                    double HalfLengthM, double HalfWidthM, TourContactGeometry::FFootprint& Out)
                {
                    if (CallIdx < 4) CapturedHW[CallIdx++] = HalfWidthM;
                    TourContact::GenericFootprintQuery(Center, LongAxis, LatAxis, HalfLengthM, HalfWidthM,
                        [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                        [](const TourContact::FPoint&) { return 0; }, Out);
                });

            const double ExpectedF = 0.5 * Entry.FrontTireWidthM;
            const double ExpectedR = 0.5 * Entry.RearTireWidthM;
            TestTrue(FString::Printf(TEXT("P2-5 %s QueryFootprint PatchHW F=%.4fm R=%.4fm matches per-car tread width"),
                    Entry.Id, CapturedHW[0], CapturedHW[2]),
                FMath::IsNearlyEqual(CapturedHW[0], ExpectedF, 1e-6) &&
                FMath::IsNearlyEqual(CapturedHW[1], ExpectedF, 1e-6) &&
                FMath::IsNearlyEqual(CapturedHW[2], ExpectedR, 1e-6) &&
                FMath::IsNearlyEqual(CapturedHW[3], ExpectedR, 1e-6));
        }
    }

    // =========================================================================
    // 6. [P2-6] FAeroMap::ForVehicle Exact Physical CP & Weathervane Stability
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
            const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(Prof);
            TourAero::FAeroState St = TourAero::LevelState(65.0, Map);
            St.YawRad = 0.08;
            const TourAero::FAeroOutput Out = TourAero::Evaluate(St, Map);
            const double ExpectedCp = Out.CopFromFrontM - Map.CgFromFrontAxleM;
            TestTrue(FString::Printf(TEXT("P2-6 %s CpBehindCgM=%.4fm == Cop-Cg and weathervane stable (Mz=%.1f Nm)"),
                    Entry.Id, Out.CpBehindCgM, Out.YawMomentNm),
                FMath::IsNearlyEqual(Out.CpBehindCgM, ExpectedCp, 1e-9) &&
                Out.CpBehindCgM > 0.05 &&
                Out.SideForceN < 0.0 &&
                Out.YawMomentNm > 0.0);
        }
    }

    // =========================================================================
    // 7. [P2-7] Unified 960 Hz FFB Rim Torque Matches FeedbackFromFrontAxle + CarSpec.SteeringRatio
    // =========================================================================
    {
        double RimTorqueByCar[6] = {};
        for (int32 I = 0; I < 6; ++I)
        {
            const ETourVehicleId Id = AllCars[I];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bSteeringActive = true;
            VS.bPhysicsCompat = false;
            VS.bUnsprungDynamics = false;
            TourUltra::FBattery Pack;
            TourContact::FControls Ctrl;
            Ctrl.Steer = 4.0;
            TourContact::FResult Res;
            TourContact::SolveClassified(
                MakeStaticBody(Entry, Prof, 40.0), Ctrl, Pack, 1.0 / 960.0, 1,
                [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                Res, &VS, [](const TourContact::FPoint&) { return 0; });

            const auto& SuspLut = Prof.bGT3()
                ? TourContact::GetSuspensionLutForVehicle(Id)
                : TourContact::GetSuspensionLut();
            TourSteering::FSteerGeometry ExpectedGeo;
            ExpectedGeo.WheelbaseM = Prof.FrontAxleM + Prof.RearAxleM;
            ExpectedGeo.TrackM = Prof.bGT3() ? Prof.TrackM : 1.70;
            ExpectedGeo.SteeringRatio = Entry.SteeringRatio;
            ExpectedGeo.MechanicalTrailM = 0.5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
            ExpectedGeo.ScrubRadiusM = 0.5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);
            TourSteering::FAxleSteerForces Axle;
            Axle.LeftFxN = Res.Power.Wheel[0].LongitudinalN();
            Axle.LeftFyN = Res.Power.Wheel[0].LateralN;
            Axle.LeftAlignTorqueNm = Res.Power.Wheel[0].AlignTorqueNm;
            Axle.RightFxN = Res.Power.Wheel[1].LongitudinalN();
            Axle.RightFyN = Res.Power.Wheel[1].LateralN;
            Axle.RightAlignTorqueNm = Res.Power.Wheel[1].AlignTorqueNm;
            Axle.MeanSlipAngleRad = 0.5 * (Res.Tires[0].SlipAngleRad + Res.Tires[1].SlipAngleRad);
            const TourSteering::FEpsParams Eps = TourSteering::FEpsParams::ForVehicle(Id);
            const auto ExpectedFfb = TourSteering::FeedbackFromFrontAxle(Axle, ExpectedGeo, 40.0, Eps);

            RimTorqueByCar[I] = FMath::Abs(Res.Power.SteeringWheelTorqueNm);
            TestTrue(FString::Printf(TEXT("P2-7 %s 960 Hz FFB (%.3f Nm, norm=%.3f) matches FeedbackFromFrontAxle (ratio=%.1f)"),
                    Entry.Id, Res.Power.SteeringWheelTorqueNm, Res.Power.FfbNormalized, Entry.SteeringRatio),
                FMath::IsNearlyEqual(Res.Power.SteeringWheelTorqueNm, ExpectedFfb.SteeringWheelTorqueNm, 1e-6) &&
                FMath::IsNearlyEqual(Res.Power.FfbNormalized, ExpectedFfb.FfbNormalized, 1e-6) &&
                RimTorqueByCar[I] > 0.5);
        }
    }

    // =========================================================================
    // 8. [P2-8] StopGamepadHaptics / FHapticsState::Reset Clears Crash Rumble
    // =========================================================================
    {
        TourHaptics::FHapticsConfig Cfg;
        Cfg.bEnabled = true;
        Cfg.MasterGain = 1.0;
        TourHaptics::FHapticsState State;
        TourHaptics::FHapticsInput CrashIn;
        CrashIn.SpeedMps = 35.0;
        CrashIn.Contacts = 4;
        CrashIn.CollisionEvent.bValid = true;
        CrashIn.CollisionEvent.LocalDeltaVMps = FVector(-10.0, -5.0, 0.0);
        CrashIn.CollisionEvent.LocalPointM = FVector(1.5, +0.9, 0.0);
        CrashIn.CollisionEvent.ClosingVnMps = 10.0;
        CrashIn.CollisionEvent.Material = static_cast<uint8>(TourCollisionModel::ECollisionSurface::ConcreteWall);
        const TourHaptics::FHapticsOutput CrashOut = TourHaptics::Step(CrashIn, 1.0 / 60.0, Cfg, State);
        TestTrue(TEXT("P2-8 crash excites strong gamepad haptics before ReturnToGrid reset"),
            CrashOut.RightLarge > 0.30 || CrashOut.LeftLarge > 0.30);

        // ReturnToGrid calls StopGamepadHaptics() -> State.Reset().
        State.Reset();
        TourHaptics::FHapticsInput GridIn;
        GridIn.SpeedMps = 0.0;
        GridIn.Contacts = 4;
        const TourHaptics::FHapticsOutput GridOut = TourHaptics::Step(GridIn, 1.0 / 60.0, Cfg, State);
        TestTrue(TEXT("P2-8 after ReturnToGrid haptics reset, grid output is exact zero"),
            GridOut.IsZero());
    }

    // =========================================================================
    // 9. [P2-9] FRacingDriver::Plan Preserves AI 4.0 DriverDNA Across Re-Plan
    // =========================================================================
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute SilverRoute;
        SilverRoute.InitFromSurvey(SilverSurvey);

        TourUltra::FVehicleState HurVS;
        HurVS.ApplyProfile(MakeProfile(GetVehicleSpec(ETourVehicleId::HuracanGt3)));
        TourDrive::FVehicleEnvelope Env;
        Env.UseGT3(1.0, HurVS);

        const TourAI::FDriverDNA VLineLateBrakerDNA =
            TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::ApexHunter);
        const TourAI::FDriverDNA ULineSmoothDNA =
            TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::PrecisionPace);

        TourDrive::FRacingDriver RacerA, RacerB;
        RacerA.Plan(SilverRoute, Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced, &VLineLateBrakerDNA);
        RacerB.Plan(SilverRoute, Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced, &ULineSmoothDNA);

        double MaxLineDiffM = 0.0;
        const int32 SampleCount = FMath::Min(RacerA.SharedPlan.Samples.Num(), RacerB.SharedPlan.Samples.Num());
        for (int32 K = 0; K < SampleCount; ++K)
        {
            MaxLineDiffM = FMath::Max(MaxLineDiffM,
                FMath::Abs(RacerA.SharedPlan.Samples[K].LateralOffsetM - RacerB.SharedPlan.Samples[K].LateralOffsetM));
        }
        TestTrue(FString::Printf(TEXT("P2-9 DriverDNA preserves distinct V-line vs U-line trajectory & braking profile (maxLineDiff=%.3fm, brakeUse %.3f vs %.3f)"),
                MaxLineDiffM, RacerA.Profile.BrakeUse, RacerB.Profile.BrakeUse),
            MaxLineDiffM > 0.25 &&
            FMath::Abs(RacerA.Profile.TrailBrakeBlend - RacerB.Profile.TrailBrakeBlend) > 0.02);
    }

    // =========================================================================
    // 10. [P2-10] Unilateral Unsprung Airborne Gate + MF6.2 Dynamic Peak Slip Haptics
    // =========================================================================
    {
        // 10a. Pure geometric air-gap gate verification:
        //      - Grounded (UnsprungTireLoadN > 0) -> 1.0
        //      - Zero force but tire still compressed against road (HubZ - RoadZ <= StaticDefl) -> 1.0
        //      - Zero force AND hub separated >= StaticDefl + UnsprungAirGapFullM -> 0.0
        //      - Smooth C1 blend strictly inside (0, UnsprungAirGapFullM).
        const double RefK = TourVehicle::Unsprung::TireRateNPerM;
        const double RefStaticN = 3200.0;
        const double StaticDeflM = RefStaticN / RefK; // ~14.5 mm
        TestEqual(TEXT("P2-10a gate grounded (>0 N) == 1.0"),
            TourContact::ComputeUnsprungContactGate(500.0, 0.0, 0.0, RefStaticN, RefK), 1.0, 1e-12);
        TestEqual(TEXT("P2-10a gate rebound without air gap == 1.0"),
            TourContact::ComputeUnsprungContactGate(0.0, 0.010, 0.0, RefStaticN, RefK), 1.0, 1e-12);
        TestEqual(TEXT("P2-10a gate true airborne hop (>= StaticDefl + 5 mm) == 0.0"),
            TourContact::ComputeUnsprungContactGate(0.0, StaticDeflM + 0.010, 0.0, RefStaticN, RefK), 0.0, 1e-12);
        const double MidGate = TourContact::ComputeUnsprungContactGate(
            0.0, StaticDeflM + 0.5 * TourContact::UnsprungAirGapFullM, 0.0, RefStaticN, RefK);
        TestTrue(TEXT("P2-10a gate strictly smooth in (0, 1) inside 5 mm air-gap transition band"),
            MidGate > 0.1 && MidGate < 0.9);

        // 10b. 960 Hz SolveClassifiedFootprint unilateral hop test:
        //      initialize grounded on a +0.08 m plateau, then step onto Z = 0.0 m while chassis
        //      stays within 0.62 m (Samples[I].Supported == true) -> UnsprungTireLoadN == 0.0 -> LoadAll[I] == 0.0!
        const FVehicleEntry& HurEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const TourUltra::FVehicleProfile HurProf = MakeProfile(HurEntry);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(HurProf);
        VS.bUnsprungDynamics = true;
        TourContact::FBody Body = MakeStaticBody(HurEntry, HurProf, 45.0, 0.08);
        TourUltra::FBattery Pack;
        TourContact::FControls Ctrl;
        TourContact::FResult ResInit, ResDrop;

        TourContact::SolveClassified(
            Body, Ctrl, Pack, 1.0 / 960.0, 1,
            [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.08; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            ResInit, &VS, [](const TourContact::FPoint&) { return 0; });

        // Drop road suddenly by 80 mm (still within 120 mm droop -> Supported == true, but tire loses unilateral contact!).
        TourContact::SolveClassified(
            Body, Ctrl, Pack, 1.0 / 960.0, 1,
            [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            ResDrop, &VS, [](const TourContact::FPoint&) { return 0; });

        TestTrue(TEXT("P2-10b sharp 80 mm drop yields UnsprungTireLoadN==0 -> LoadAll gated to 0 N with valid ledger"),
            VS.UnsprungTireLoadN[0] == 0.0 &&
            ResDrop.Tires[0].LoadN == 0.0 &&
            ResDrop.Tires[1].LoadN == 0.0 &&
            ResDrop.Ledger.Validate());

        // 10c. MF6.2 dynamic load-dependent peak slip angle for haptics.
        const double StaticRefRad = FMath::DegreesToRadians(8.3);
        const double Mf62DynRad = TourHaptics::ResolveFrontPeakSlipAngleRad(true, 6.4, 7.6, 1500.0, 4500.0, StaticRefRad);
        const double ExpectedWeightedRad = FMath::DegreesToRadians((1500.0 * 6.4 + 4500.0 * 7.6) / 6000.0);
        const double LegacyFallbackRad = TourHaptics::ResolveFrontPeakSlipAngleRad(false, 6.4, 7.6, 1500.0, 4500.0, StaticRefRad);
        TestEqual(TEXT("P2-10c MF6.2 haptics peak slip uses load-weighted front-axle dynamic alpha_peak"),
            Mf62DynRad, ExpectedWeightedRad, 1e-6);
        TestEqual(TEXT("P2-10c non-MF6.2 haptics falls back cleanly to static PeakSlipAngle"),
            LegacyFallbackRad, StaticRefRad, 1e-6);
    }

    // =========================================================================
    // 11. [P2-11] Legacy Hardcodes & Defensive Hardening
    // =========================================================================
    {
        // 11a. Reverse-roll standstill brake torque scales by vehicle brake hardware spec (not hardcoded 4500/2500).
        const TourUltra::FVehicleProfile P992Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::Porsche992Gt3R));
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(P992Prof);
        VS.Gear = 1; VS.PendingGear = 1;
        const double ExpectedFrontHwNm = TourBrakeHardware::FullPedalTorqueNm(VS.BrakeControllerConfig.Hardware, true);
        const double ExpectedRearHwNm = TourBrakeHardware::FullPedalTorqueNm(VS.BrakeControllerConfig.Hardware, false);
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = 12000.0; // ample load so 50% pedal reverse-roll brake torque is unclipped
            C[I].SpeedMps = -0.60; // rolling backward in 1st gear -> triggers reverse-roll hill-hold
            C[I].Asphalt = true;
        }
        TourUltra::FBattery Pack;
        constexpr double TestBrakePedal = 0.5;
        const TourUltra::FOutput OutRoll = TourUltra::Step(C, -0.60, 0.0, TestBrakePedal, Pack, &VS, 1.0 / 960.0);
        const double MeasuredFrontNm = FMath::Abs(OutRoll.Wheel[0].BrakeN) * P992Prof.WheelRadiusForCorner(0);
        const double MeasuredRearNm = FMath::Abs(OutRoll.Wheel[2].BrakeN) * P992Prof.WheelRadiusForCorner(2);
        TestTrue(FString::Printf(TEXT("P2-11a reverse-roll hill-hold uses per-car hardware spec F=%.1f (exp %.1f), R=%.1f (exp %.1f) Nm"),
                MeasuredFrontNm, TestBrakePedal * ExpectedFrontHwNm, MeasuredRearNm, TestBrakePedal * ExpectedRearHwNm),
            FMath::IsNearlyEqual(MeasuredFrontNm, TestBrakePedal * ExpectedFrontHwNm, 25.0) &&
            FMath::IsNearlyEqual(MeasuredRearNm, TestBrakePedal * ExpectedRearHwNm, 25.0) &&
            FMath::Abs(ExpectedRearHwNm - 2500.0) > 200.0);

        // 11b. Staggered RearWheelRadiusM != WheelRadiusM changes rear WheelOmega cleanly.
        TourUltra::FVehicleProfile StagProf = P992Prof;
        StagProf.WheelRadiusM = 0.340;
        StagProf.RearWheelRadiusM = 0.360;
        TourUltra::FVehicleState StagVS;
        StagVS.ApplyProfile(StagProf);
        StagVS.bWheelDynamics = true;
        TourUltra::FContact SC[4];
        for (int32 I = 0; I < 4; ++I) { SC[I].LoadN = 3200.0; SC[I].SpeedMps = 36.0; SC[I].Asphalt = true; }
        TourUltra::Step(SC, 36.0, 0.0, 0.0, Pack, &StagVS, 1.0 / 960.0);
        TestTrue(TEXT("P2-11b staggered RearWheelRadiusM produces distinct front vs rear WheelOmega at identical ground speed"),
            FMath::IsNearlyEqual(StagVS.WheelOmega[0], 36.0 / 0.340, 0.5) &&
            FMath::IsNearlyEqual(StagVS.WheelOmega[2], 36.0 / 0.360, 0.5));

        // 11c. SU7 underbody floor contact produces non-zero pitch-restoring TorqueFloor closed in Ledger.
        const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
        const TourUltra::FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
        TourUltra::FVehicleState Su7VS;
        Su7VS.ApplyProfile(Su7Prof);
        Su7VS.bSurfaceActive = true;
        Su7VS.bUnsprungDynamics = false;
        TourContact::FBody LowSu7 = MakeStaticBody(Su7Entry, Su7Prof, 50.0, 0.0);
        LowSu7.X.Z = 0.405; // +95 mm compression -> RideProxy = 5 mm < 25 mm clearance -> bottoming!
        LowSu7.R = FQuat(FVector::RightVector, FMath::DegreesToRadians(1.5)); // nose-down dive -> FrontForce > RearForce
        TourContact::FResult Su7FloorRes;
        TourContact::FControls Ctrl;
        TourContact::SolveClassified(
            LowSu7, Ctrl, Pack, 1.0 / 960.0, 1,
            [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            Su7FloorRes, &Su7VS, [](const TourContact::FPoint&) { return 0; });
        TestTrue(TEXT("P2-11c SU7 bottoming applies non-zero TorqueFloor closed in Ledger.Validate()"),
            Su7FloorRes.Ledger.Floor.Z > 100.0 &&
            Su7FloorRes.Ledger.TorqueFloor.Size() > 50.0 &&
            Su7FloorRes.Ledger.Validate());

        // 11d. Named BrakeCueCalibration CG constants match exact physical formula for SU7 & GT3.
        TestEqual(TEXT("P2-11d BrakeCueCalibration::Gt3BrakingDiveCgDropM == 0.04 m"),
            TourBrakePlanner::BrakeCueCalibration::Gt3BrakingDiveCgDropM, 0.04, 1e-12);
        TestEqual(TEXT("P2-11d BrakeCueCalibration::MinCueCgHeightM == 0.25 m"),
            TourBrakePlanner::BrakeCueCalibration::MinCueCgHeightM, 0.25, 1e-12);

        // 11e. FRacingDriver::Drive with RoadEdge == INDEX_NONE on Suzuka's 60 deg Figure-8 crossover
        //      uses Project3D(PositionZCm) to disambiguate overpass vs underpass deck!
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        TourDrive::FRoute SuzRoute;
        SuzRoute.InitFromSurvey(SuzSurvey);
        TourDrive::FVehicleEnvelope SuzEnv;
        SuzEnv.UseGT3(1.0, VS);
        TourDrive::FRacingDriver SuzRacer;
        SuzRacer.Plan(SuzRoute, SuzEnv, 0.0, TourDrive::EAIDifficulty::High);

        const int32 OverIdx = SuzSurvey->SampleIndex(0.5 * (SuzSurvey->Crossover.OverpassStartM + SuzSurvey->Crossover.OverpassEndM) * 100.0);
        const int32 UnderIdx = SuzSurvey->SampleIndex(0.5 * (SuzSurvey->Crossover.UnderpassStartM + SuzSurvey->Crossover.UnderpassEndM) * 100.0);
        const FVector OverPt = SuzSurvey->Line[OverIdx];
        const FVector UnderPt = SuzSurvey->Line[UnderIdx];
        // Compute exact crossover XY intersection approximation using the underpass point's XY with both deck Z heights.
        const FVector2D OverFwd = SuzRoute.Project3D(OverPt, OverIdx).Tangent;
        const FVector2D UnderFwd = SuzRoute.Project3D(UnderPt, UnderIdx).Tangent;

        float StOver = 0.f, ThOver = 0.f, BrOver = 0.f;
        double KphOver = 0.0;
        SuzRacer.Drive(1.0 / 60.0, INDEX_NONE, FVector2D(OverPt.X, OverPt.Y), OverFwd, OverFwd * 45.0,
            0.0, 0.0, 111.3, 265.0, 26.0, StOver, ThOver, BrOver, KphOver, false, OverPt.Z + 50.0);
        const double OverTargetKph = KphOver;

        float StUnder = 0.f, ThUnder = 0.f, BrUnder = 0.f;
        double KphUnder = 0.0;
        SuzRacer.Drive(1.0 / 60.0, INDEX_NONE, FVector2D(UnderPt.X, UnderPt.Y), UnderFwd, UnderFwd * 45.0,
            0.0, 0.0, 111.3, 265.0, 26.0, StUnder, ThUnder, BrUnder, KphUnder, false, UnderPt.Z + 50.0);

        const auto ProjOver = SuzRacer.Line.Project3D(FVector(OverPt.X, OverPt.Y, OverPt.Z + 50.0), INDEX_NONE);
        const auto ProjUnder = SuzRacer.Line.Project3D(FVector(UnderPt.X, UnderPt.Y, UnderPt.Z + 50.0), INDEX_NONE);
        TestTrue(TEXT("P2-11e FRacingDriver::Drive(INDEX_NONE, PositionZCm) disambiguates Suzuka overpass vs underpass cleanly"),
            FMath::IsFinite(StOver) && FMath::IsFinite(OverTargetKph) && OverTargetKph > 50.0 &&
            FMath::IsFinite(StUnder) && FMath::IsFinite(KphUnder) && KphUnder > 50.0 &&
            FMath::Abs(ProjOver.Along - ProjUnder.Along) > 50000.0);
    }

    // =========================================================================
    // 12. Unified 6 Cars x 4 Circuits Matrix Audit (All Wave A + Wave B Invariants)
    // =========================================================================
    {
        // 12a. Cross-car invariants across all 6 vehicles.
        for (const ETourVehicleId Id : AllCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);

            // Live mid-race settings edit preserves dynamic state on ALL 6 cars.
            TourSettings::FTourSettings BaseCfg, LiveCfg;
            TourSettings::ResetToDefaults(BaseCfg);
            LiveCfg = BaseCfg;
            LiveCfg.TcLevel = TourSettings::TcLevelToScalar(TourSettings::ETcLevel::High);
            LiveCfg.bManualShiftMode = true;

            TourUltra::FVehicleState LiveVS;
            LiveVS.Profile = Prof;
            TourSettings::InitializePhysics(BaseCfg, LiveVS);
            LiveVS.Gear = 4;
            LiveVS.PendingGear = 4;
            LiveVS.EngineRpm = 6200.0;
            LiveVS.TurboBoostNorm = Prof.bTurbocharged ? 0.75 : 0.0;
            LiveVS.WheelOmega[2] = 165.0;
            LiveVS.WheelDynInitialized[2] = true;
            LiveVS.BrakeControllerState.Thermal[0].DiscBulkC = 420.0;
            TourSettings::UpdateLivePhysicsSettings(LiveCfg, LiveVS);
            TestTrue(FString::Printf(TEXT("Matrix6x3 %s live settings edit preserves Gear/RPM/Boost/Omega/Temps"), Entry.Id),
                LiveVS.Gear == 4 &&
                FMath::IsNearlyEqual(LiveVS.EngineRpm, 6200.0, 1e-9) &&
                FMath::IsNearlyEqual(LiveVS.WheelOmega[2], 165.0, 1e-9) &&
                FMath::IsNearlyEqual(LiveVS.BrakeControllerState.Thermal[0].DiscBulkC, 420.0, 1e-9));

            // 16-vertex chamfered hull invariants on ALL 6 cars.
            const TArray<FVector> HullVerts = TourCollisionModel::BuildChamferedHullVertices(Entry.ChamferedHullSpec);
            TestEqual(FString::Printf(TEXT("Matrix6x3 %s chamfered hull == 16 vertices"), Entry.Id),
                HullVerts.Num(), TourCollisionModel::ChamferedHullVertexCount);

            if (Prof.bGT3())
            {
                // GT3 Reverse-gear standstill launch on ALL 5 GT3s (1D longitudinal integration).
                TourUltra::FVehicleState RevVS;
                RevVS.ApplyProfile(Prof);
                RevVS.bManualShiftMode = true;
                RevVS.bWheelDynamics = true;
                RevVS.Gear = -1;
                RevVS.PendingGear = -1;
                RevVS.EngineRpm = Prof.IdleRpm + 2500.0;
                TourUltra::FBattery RevPack;
                TourUltra::FOutput RevOut;
                double RevSpeedMps = 0.0;
                constexpr double RevDt = 1.0 / 240.0;
                for (int32 S = 0; S < 120; ++S)
                {
                    TourUltra::FContact RevC[4];
                    for (int32 K = 0; K < 4; ++K) { RevC[K].LoadN = 3200.0; RevC[K].SpeedMps = RevSpeedMps; RevC[K].Asphalt = true; }
                    RevOut = TourUltra::Step(RevC, RevSpeedMps, 1.0, 0.0, RevPack, &RevVS, RevDt);
                    const double NetFx = RevOut.Wheel[0].Fx + RevOut.Wheel[1].Fx + RevOut.Wheel[2].Fx + RevOut.Wheel[3].Fx;
                    RevSpeedMps += (NetFx / FMath::Max(500.0, Prof.MassKg)) * RevDt;
                }
                TestTrue(FString::Printf(TEXT("Matrix6x3 %s GT3 Reverse standstill launch produces negative DriveN (%.0f N), Speed (%.2f m/s) & WheelOmega (%.2f)"),
                        Entry.Id, RevOut.Wheel[2].DriveN, RevSpeedMps, RevVS.WheelOmega[2]),
                    RevVS.Gear == -1 && RevOut.Wheel[2].DriveN < -500.0 && RevSpeedMps < -0.5 && RevVS.WheelOmega[2] < -1.0);

                // GT3 vented cast-iron rotor mass (11-16 kg front vs legacy 30.7 kg bug) & Master.FrontShare == Ebd.BaseFrontShare.
                const auto BrakeCfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);
                const double FrontDiscKg = BrakeCfg.Hardware.Front.Disc.MassKg();
                TestTrue(FString::Printf(TEXT("Matrix6x3 %s vented cast-iron rotor=%.2f kg & Master.FrontShare==Ebd (%.3f)"),
                        Entry.Id, FrontDiscKg, BrakeCfg.Hardware.Master.FrontShare),
                    FrontDiscKg >= 10.5 && FrontDiscKg <= 16.0 &&
                    FMath::IsNearlyEqual(BrakeCfg.Hardware.Master.FrontShare, BrakeCfg.Ebd.BaseFrontShare, 1e-6));
            }
        }

        // 12b. Full 6 Cars x 4 Circuits (24-cell) 3D route + 960 Hz solver matrix!
        int32 CellsPassed = 0;
        for (const TourTrackRegistry::ETourCircuitId CircuitId : AllCircuits)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
            TourDrive::FRoute Route;
            Route.InitFromSurvey(Survey);
            TestTrue(TEXT("Matrix6x3 circuit route length > 5.0 km"), Route.Length > 500000.0);

            // Sample a representative high-grade / elevated point on each circuit.
            int32 PeakGradeIdx = 0;
            double BestAbsGrade = -1.0;
            for (int32 K = 0; K < Route.Grades.Num(); ++K)
            {
                const double AbsG = FMath::Abs(Route.Grades[K]);
                if (AbsG > BestAbsGrade) { BestAbsGrade = AbsG; PeakGradeIdx = K; }
            }
            const FVector TrackPtCm = Survey->Line[PeakGradeIdx];
            const double Grade = Route.Grades[PeakGradeIdx];
            const FVector SlopeNormal = FVector(-Grade, 0.0, 1.0).GetSafeNormal();
            const double TrackZM = TrackPtCm.Z * 0.01;
            const auto Proj = Route.Project3D(FVector(TrackPtCm.X, TrackPtCm.Y, TrackPtCm.Z + 50.0), INDEX_NONE);
            TestTrue(TEXT("Matrix6x3 circuit Project3D resolves sample point within 50 cm"), Proj.Distance < 50.0);

            for (const ETourVehicleId CarId : AllCars)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(CarId);
                const TourUltra::FVehicleProfile Prof = MakeProfile(Entry);
                TourUltra::FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bAeroGT = true;
                VS.bUnsprungDynamics = true;
                VS.bSteeringActive = true;
                VS.bSurfaceActive = true;
                TourContact::FBody Body = MakeStaticBody(Entry, Prof, 50.0, TrackZM);
                Body.R = FQuat::FindBetweenNormals(FVector::UpVector, SlopeNormal);
                Body.V = Body.R.GetForwardVector() * 50.0;
                TourUltra::FBattery Pack;
                TourContact::FControls Ctrl;
                Ctrl.Pedal = 0.5;
                Ctrl.Steer = 1.5;
                TourContact::FResult Res;
                auto SlopedPlane = [TrackZM, Grade](const FVector& P, double& Beyond)
                {
                    Beyond = -1.0;
                    return TrackZM + Grade * P.X;
                };
                TourContact::SolveClassified(
                    Body, Ctrl, Pack, 1.0 / 120.0, 8, SlopedPlane,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                    Res, &VS, [](const TourContact::FPoint&) { return 0; });

                const bool bCellOk = Res.Ledger.Validate(1e-5)
                    && FMath::IsFinite(Res.Force.X) && FMath::IsFinite(Res.Force.Y) && FMath::IsFinite(Res.Force.Z)
                    && FMath::IsFinite(Res.Torque.X) && FMath::IsFinite(Res.Torque.Y) && FMath::IsFinite(Res.Torque.Z)
                    && FMath::IsFinite(Res.Power.SteeringWheelTorqueNm)
                    && Res.Tires[0].LoadN > 0.0 && Res.Tires[2].LoadN > 0.0;
                TestTrue(FString::Printf(TEXT("Matrix6x3 cell (%s x Circuit %d, grade=%.1f%%) 960 Hz valid & finite"),
                        Entry.Id, int32(CircuitId), Grade * 100.0),
                    bCellOk);
                if (bCellOk) ++CellsPassed;
            }
        }
        Print(FString::Printf(TEXT("6x4 matrix verified: %d/24 (Car x Circuit) cells PASS"), CellsPassed));
        TestEqual(TEXT("All 24/24 (6 Cars x 4 Circuits) matrix cells passed"), CellsPassed, 24);

        // 12c. Suzuka crossover candidate headroom (>300 tris) & bridge shoulder != Grass.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        const double MidBridgeCm = 0.5 * (SuzSurvey->Crossover.OverpassStartM + SuzSurvey->Crossover.OverpassEndM) * 100.0;
        const int32 BridgeRow = SuzSurvey->SampleIndex(MidBridgeCm);
        const double BridgeHW = SuzSurvey->Width(BridgeRow);
        const FVector ShoulderPt = TourCircuit::SuzukaRoadOffsetSurface(*SuzSurvey, BridgeRow, BridgeHW + 85.0);
        const int32 ShoulderKind = TourContactSim::ClassifyTrackSurface(
            *SuzSurvey, nullptr, ShoulderPt.X, ShoulderPt.Y, MidBridgeCm, BridgeHW + 85.0, BridgeHW, 85.0);
        TestEqual(TEXT("Matrix6x3 Suzuka overpass bridge shoulder classifies as PavedRunoff (never Grass)"),
            ShoulderKind, int32(TourTire::ESurface::PavedRunoff));
    }

    return true;
}

#endif
