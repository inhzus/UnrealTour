#include "Camera/TourChaseCamera.h"
#include "Vehicle/TourVehicleTypes.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCameraGt7AccChecks, "UnrealTour.Camera.Gt7AccUpgrade",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourCameraGt7AccChecks::RunTest(const FString&)
{
    constexpr double HudTopY = 927.0 / 1080.0; // 85.833% (unified 768x126 bottom HUD at 1920x1080)
    const ETourVehicleId Vehicles[3] = {
        ETourVehicleId::Su7Ultra,
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R
    };
    const TCHAR* VehicleNames[3] = {
        TEXT("SU7Ultra"),
        TEXT("HuracanGt3"),
        TEXT("Porsche992Gt3R")
    };
    const double ExpectedHoodGndM[3] = { 1.29, 1.10, 1.12 };

    for (int32 VIdx = 0; VIdx < 3; ++VIdx)
    {
        const ETourVehicleId VehId = Vehicles[VIdx];
        const TCHAR* Name = VehicleNames[VIdx];

        // 1. Close Chase framing at rest (0 km/h) and high speed (240 km/h)
        FTourChaseCamera Cam;
        Cam.SetVehicle(VehId);
        Cam.View = FTourChaseCamera::EView::Close;
        Cam.Reset();
        Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);

        const double ArmIdleM = -Cam.Offset.X * 0.01;
        const double ZgndIdleM = (Cam.Offset.Z + 50.0) * 0.01;
        const double OverTopIdleDeg = Cam.ComputeOverTopElevationDeg();
        const double BumperYIdle = Cam.ComputeBumperScreenY();
        const double HudGapIdlePx = (HudTopY - BumperYIdle) * 1080.0;
        const double HorizonYIdle = Cam.ComputeHorizonScreenY();
        const double BandIdle = Cam.ComputeForwardTrackBand();

        UE_LOG(LogTemp, Display,
            TEXT("TOUR CAM GT7/ACC [%s Close@0kph] arm=%.2fm zgnd=%.2fm hfov=%.1f pitch=%.2fdeg overTop=%.2fdeg hor=%.1f%% band=%.1f%% bumperY=%.2f%% (hudGap=+%.1fpx)"),
            Name, ArmIdleM, ZgndIdleM, Cam.Fov, Cam.Aim.Pitch, OverTopIdleDeg,
            HorizonYIdle * 100.0, BandIdle * 100.0, BumperYIdle * 100.0, HudGapIdlePx);

        TestTrue(FString::Printf(TEXT("%s Close arm in GT7/ACC [4.6, 5.8] m"), Name),
            ArmIdleM >= 4.6 && ArmIdleM <= 5.8);
        TestTrue(FString::Printf(TEXT("%s Close over-roof/over-wing elevation in [8.0, 11.5] deg"), Name),
            OverTopIdleDeg >= 8.0 && OverTopIdleDeg <= 11.5);
        TestTrue(FString::Printf(TEXT("%s Close HFOV in [70, 78] deg"), Name),
            Cam.Fov >= 70.0 && Cam.Fov <= 78.0);
        TestTrue(FString::Printf(TEXT("%s Close true-VFOV pitch locks rear bumper cleanly above HUD (y <= 84.5%%, >= +15 px)"), Name),
            BumperYIdle <= 0.845 && HudGapIdlePx >= 15.0);

        // Settle at 240 km/h (66.67 m/s)
        for (int32 K = 0; K < 180; ++K)
        {
            Cam.Update(1.0 / 60.0, FVector(240.0 / 3.6, 0.0, 0.0), 0.0, 0.0, 0.0);
        }
        const double ArmFastM = -Cam.Offset.X * 0.01;
        const double OverTopFastDeg = Cam.ComputeOverTopElevationDeg();
        const double BumperYFast = Cam.ComputeBumperScreenY();
        TestTrue(FString::Printf(TEXT("%s Close@240kph arm pulls in slightly within [4.6, 5.8] m"), Name),
            ArmFastM < ArmIdleM && ArmFastM >= 4.6 && ArmFastM <= 5.8);
        TestTrue(FString::Printf(TEXT("%s Close@240kph over-top elevation in [8.0, 11.5] deg"), Name),
            OverTopFastDeg >= 8.0 && OverTopFastDeg <= 11.5);
        TestTrue(FString::Printf(TEXT("%s Close@240kph bumper stays locked cleanly above HUD (y <= 84.5%%)"), Name),
            BumperYFast <= 0.845);

        // Hard braking (-1.4 g) must never clip into rear bumper or wing
        for (int32 K = 0; K < 30; ++K)
        {
            const double V = FMath::Max(10.0, (240.0 / 3.6) - 1.4 * 9.81 * (double(K + 1) / 60.0));
            Cam.Update(1.0 / 60.0, FVector(V, 0.0, 0.0), 0.0, 0.0, 0.0);
        }
        const double ClearanceBehindBumperCm = -Cam.Offset.X + Cam.VehicleRig.RearBumperXCm;
        TestTrue(FString::Printf(TEXT("%s Hard -1.4g braking keeps safe clearance behind rear bumper (>= 220 cm)"), Name),
            ClearanceBehindBumperCm >= Cam.Tuning.MinArmBehindBumperCm - 1e-3);

        // 2. Bug fix #2: HeightOffsetCm +40 cm and -30 cm applied BEFORE bumper-anchor pitch
        Cam.Reset();
        FTourChaseCamera::FContext CtxHigh;
        CtxHigh.HeightOffsetCm = 40.0;
        Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0, {}, CtxHigh);
        const double OverTopHighDeg = Cam.ComputeOverTopElevationDeg();
        const double BumperYHigh = Cam.ComputeBumperScreenY();
        TestTrue(FString::Printf(TEXT("%s HeightOffsetCm=+40cm elevates sightline over roof/wing"), Name),
            OverTopHighDeg > OverTopIdleDeg + 2.5);
        TestTrue(FString::Printf(TEXT("%s HeightOffsetCm=+40cm NEVER pushes car into HUD (y <= 84.5%%)"), Name),
            BumperYHigh <= 0.845 && (HudTopY - BumperYHigh) * 1080.0 >= 15.0);

        // Verify live paused ReapplySettingsOffsets matches Update() exactly
        FTourChaseCamera PreviewCam;
        PreviewCam.SetVehicle(VehId);
        PreviewCam.View = FTourChaseCamera::EView::Close;
        PreviewCam.Reset();
        PreviewCam.ReapplySettingsOffsets(40.0, 6.0);
        FTourChaseCamera::FContext CtxBoth;
        CtxBoth.HeightOffsetCm = 40.0;
        CtxBoth.FovOffsetDeg = 6.0;
        Cam.Reset();
        Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0, {}, CtxBoth);
        TestTrue(FString::Printf(TEXT("%s ReapplySettingsOffsets matches Update() with +40cm/+6deg"), Name),
            PreviewCam.Offset.Equals(Cam.Offset, 0.01) &&
            FMath::IsNearlyEqual(PreviewCam.Aim.Pitch, Cam.Aim.Pitch, 0.01) &&
            FMath::IsNearlyEqual(PreviewCam.Fov, Cam.Fov, 0.01) &&
            PreviewCam.ComputeBumperScreenY() <= 0.845);

        // 3. Far Chase framing: wider arm [6.0, 6.8] m, higher mount, +25 px above HUD
        Cam.View = FTourChaseCamera::EView::Far;
        Cam.Reset();
        Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);
        const double ArmFarM = -Cam.Offset.X * 0.01;
        const double ZgndFarM = (Cam.Offset.Z + 50.0) * 0.01;
        const double BumperYFar = Cam.ComputeBumperScreenY();
        const double HudGapFarPx = (HudTopY - BumperYFar) * 1080.0;
        TestTrue(FString::Printf(TEXT("%s Far arm in [6.0, 6.8] m and +0.30..0.40 m higher than Close"), Name),
            ArmFarM >= 6.0 && ArmFarM <= 6.8 &&
            (ZgndFarM - ZgndIdleM) >= 0.28 && (ZgndFarM - ZgndIdleM) <= 0.42);
        TestTrue(FString::Printf(TEXT("%s Far bumper sits >= +24 px above HUD"), Name),
            BumperYFar <= 0.840 && HudGapFarPx >= 24.0);

        // 4. Hood Cam: exact per-car cowl height, -2.5 deg pitch, 66-74 deg HFOV
        Cam.View = FTourChaseCamera::EView::Hood;
        Cam.Reset();
        Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);
        const double HoodGndM = (Cam.Offset.Z + 50.0) * 0.01;
        TestTrue(FString::Printf(TEXT("%s Hood cowl height matches %.2f m, pitch -2.5 deg, HFOV 66 deg"), Name, ExpectedHoodGndM[VIdx]),
            FMath::IsNearlyEqual(HoodGndM, ExpectedHoodGndM[VIdx], 0.005) &&
            FMath::IsNearlyEqual(Cam.Aim.Pitch, -2.5, 0.05) &&
            FMath::IsNearlyEqual(Cam.Fov, 66.0, 0.05));
        for (int32 K = 0; K < 180; ++K)
        {
            Cam.Update(1.0 / 60.0, FVector(240.0 / 3.6, 0.0, 0.0), 0.0, 0.0, 0.0);
        }
        TestTrue(FString::Printf(TEXT("%s Hood HFOV widens cleanly to 74 deg at 240 km/h"), Name),
            Cam.Fov >= 73.8 && Cam.Fov <= 74.05);
    }

    // 5. Critically-damped 70% road-slope pitch follower (4.0 rad/s) on Spa Eau Rouge (+16.8% grade)
    const double EauRougeGrade = 0.168;
    const double ExpectedEauRougeFollowDeg = FMath::RadiansToDegrees(FMath::Atan(EauRougeGrade)) * 0.70; // ~6.675 deg
    double MinSettledAt1s = 1e9, MaxSettledAt1s = -1e9;
    for (int32 Hz : { 30, 60, 120 })
    {
        FTourChaseCamera SlopeCam;
        SlopeCam.SetVehicle(ETourVehicleId::Porsche992Gt3R);
        SlopeCam.View = FTourChaseCamera::EView::Close;
        SlopeCam.Reset();
        SlopeCam.Update(1.0 / double(Hz), FVector::ZeroVector, 0.0, 0.0, 0.0);
        const double FlatPitch = SlopeCam.Aim.Pitch;

        FTourChaseCamera::FContext UphillCtx;
        UphillCtx.RoadGrade = EauRougeGrade;
        double PeakFollow = 0.0;
        double FollowAt1s = 0.0;
        const int32 TotalSteps = 3 * Hz;
        for (int32 K = 0; K < TotalSteps; ++K)
        {
            SlopeCam.Update(1.0 / double(Hz), FVector(50.0, 0.0, 0.0), 0.0, 0.0, 0.0, {}, UphillCtx);
            PeakFollow = FMath::Max(PeakFollow, SlopeCam.SlopePitchDeg);
            if (K == Hz - 1) FollowAt1s = SlopeCam.SlopePitchDeg;
        }
        MinSettledAt1s = FMath::Min(MinSettledAt1s, FollowAt1s);
        MaxSettledAt1s = FMath::Max(MaxSettledAt1s, FollowAt1s);

        TestTrue(FString::Printf(TEXT("Spa +16.8%% slope follower @%dHz converges to 70%% (~%.2f deg) with zero overshoot"), Hz, ExpectedEauRougeFollowDeg),
            FMath::IsNearlyEqual(SlopeCam.SlopePitchDeg, ExpectedEauRougeFollowDeg, 0.05) &&
            PeakFollow <= ExpectedEauRougeFollowDeg + 0.05 &&
            SlopeCam.Aim.Pitch > FlatPitch + 5.5);

        // Sudden 1-frame extreme grade spike (kerb/bump outlier) must be clamped and heavily damped
        FTourChaseCamera::FContext SpikeCtx;
        SpikeCtx.RoadGrade = 0.80; // extreme 80% (~38.7 deg) impulse
        const double PreSpike = SlopeCam.SlopePitchDeg;
        SlopeCam.Update(1.0 / double(Hz), FVector(50.0, 0.0, 0.0), 0.0, 0.0, 1.0, {}, SpikeCtx);
        const double SpikeDelta = FMath::Abs(SlopeCam.SlopePitchDeg - PreSpike);
        TestTrue(FString::Printf(TEXT("Single-frame extreme grade impulse @%dHz never jolts camera (< 0.25 deg)"), Hz),
            SpikeDelta < 0.25);
    }
    TestTrue(TEXT("Road-slope follower 1s response is frame-rate invariant across 30/60/120 Hz"),
        (MaxSettledAt1s - MinSettledAt1s) < 0.15);

    // Downhill (-10% grade) follows cleanly negative
    {
        FTourChaseCamera DownCam;
        DownCam.SetVehicle(ETourVehicleId::HuracanGt3);
        DownCam.Reset();
        FTourChaseCamera::FContext DownCtx;
        DownCtx.RoadGrade = -0.10;
        for (int32 K = 0; K < 180; ++K)
        {
            DownCam.Update(1.0 / 60.0, FVector(50.0, 0.0, 0.0), 0.0, 0.0, 0.0, {}, DownCtx);
        }
        const double ExpectedDownDeg = FMath::RadiansToDegrees(FMath::Atan(-0.10)) * 0.70;
        TestTrue(TEXT("Downhill -10% grade settles to 70% negative pitch follow"),
            FMath::IsNearlyEqual(DownCam.SlopePitchDeg, ExpectedDownDeg, 0.05));
    }

    return true;
}
#endif
