#include "Camera/TourChaseCamera.h"
#include "Menu/TourLocalization.h"
#include "TourSettings.h"
#include "Vehicle/TourVehicleTypes.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCameraGt7AccChecks, "UnrealTour.Camera.Gt7AccUpgrade",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourCameraGt7AccChecks::RunTest(const FString&)
{
    constexpr double HudTopY = 927.0 / 1080.0; // 85.833% (unified 768x126 bottom HUD at 1920x1080)
    constexpr int32 NumVehicles = 6;
    const ETourVehicleId Vehicles[NumVehicles] = {
        ETourVehicleId::Su7Ultra,
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3
    };
    const TCHAR* VehicleNames[NumVehicles] = {
        TEXT("SU7Ultra"),
        TEXT("HuracanGt3"),
        TEXT("Porsche992Gt3R"),
        TEXT("MercedesAmgGt3Evo"),
        TEXT("BmwM4Gt3"),
        TEXT("McLaren720SGt3")
    };
    const double ExpectedHoodGndM[NumVehicles] = { 1.29, 1.10, 1.12, 1.10, 1.10, 1.10 };

    double ClosePitchDeg[NumVehicles] = {};
    double CloseHorizonY[NumVehicles] = {};
    double CloseCarHeight[NumVehicles] = {};
    double CloseBumperGapM[NumVehicles] = {};
    double CloseOverTopIdleDeg[NumVehicles] = {};
    double CloseOverTopFastDeg[NumVehicles] = {};
    double FarPitchDeg[NumVehicles] = {};
    double FarHorizonY[NumVehicles] = {};
    double FarCarHeight[NumVehicles] = {};
    double FarOverTopDeg[NumVehicles] = {};

    for (int32 VIdx = 0; VIdx < NumVehicles; ++VIdx)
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
        const double BumperGapIdleM = (-Cam.Offset.X + Cam.VehicleRig.RearBumperXCm) * 0.01;
        const double ZgndIdleM = (Cam.Offset.Z + 50.0) * 0.01;
        const double OverTopIdleDeg = Cam.ComputeOverTopElevationDeg();
        const double BumperYIdle = Cam.ComputeBumperScreenY();
        const double TopYIdle = Cam.ComputeTopSilhouetteScreenY();
        const double CarHeightIdle = BumperYIdle - TopYIdle;
        const double HudGapIdlePx = (HudTopY - BumperYIdle) * 1080.0;
        const double HorizonYIdle = Cam.ComputeHorizonScreenY();
        const double BandIdle = Cam.ComputeForwardTrackBand();

        ClosePitchDeg[VIdx] = Cam.Aim.Pitch;
        CloseHorizonY[VIdx] = HorizonYIdle;
        CloseCarHeight[VIdx] = CarHeightIdle;
        CloseBumperGapM[VIdx] = BumperGapIdleM;
        CloseOverTopIdleDeg[VIdx] = OverTopIdleDeg;

        UE_LOG(LogTemp, Display,
            TEXT("TOUR CAM GT7/ACC [%s Close@0kph] arm=%.2fm gap=%.2fm zgnd=%.2fm hfov=%.1f pitch=%.2fdeg overTop=%.2fdeg hor=%.1f%% carH=%.1f%% band=%.1f%% bumperY=%.2f%% (hudGap=+%.1fpx)"),
            Name, ArmIdleM, BumperGapIdleM, ZgndIdleM, Cam.Fov, Cam.Aim.Pitch, OverTopIdleDeg,
            HorizonYIdle * 100.0, CarHeightIdle * 100.0, BandIdle * 100.0, BumperYIdle * 100.0, HudGapIdlePx);

        TestTrue(FString::Printf(TEXT("%s Close bumper-to-lens gap in GT7/ACC [3.3, 4.1] m and CG arm in [5.2, 6.5] m"), Name),
            BumperGapIdleM >= 3.3 && BumperGapIdleM <= 4.1 &&
            ArmIdleM >= 5.2 && ArmIdleM <= 6.5);
        TestTrue(FString::Printf(TEXT("%s Close over-roof/over-wing elevation in [8.0, 11.5] deg"), Name),
            OverTopIdleDeg >= 8.0 && OverTopIdleDeg <= 11.5);
        TestTrue(FString::Printf(TEXT("%s Close HFOV in [70, 78] deg"), Name),
            Cam.Fov >= 70.0 && Cam.Fov <= 78.0);
        TestTrue(FString::Printf(TEXT("%s Close true-VFOV pitch locks rear bumper cleanly above HUD (y <= 84.5%%, >= +19 px)"), Name),
            BumperYIdle <= 0.845 && HudGapIdlePx >= 19.0);

        // Settle at 240 km/h (66.67 m/s)
        for (int32 K = 0; K < 180; ++K)
        {
            Cam.Update(1.0 / 60.0, FVector(240.0 / 3.6, 0.0, 0.0), 0.0, 0.0, 0.0);
        }
        const double ArmFastM = -Cam.Offset.X * 0.01;
        const double BumperGapFastM = (-Cam.Offset.X + Cam.VehicleRig.RearBumperXCm) * 0.01;
        const double OverTopFastDeg = Cam.ComputeOverTopElevationDeg();
        const double BumperYFast = Cam.ComputeBumperScreenY();
        CloseOverTopFastDeg[VIdx] = OverTopFastDeg;
        TestTrue(FString::Printf(TEXT("%s Close@240kph arm pulls in slightly within bumper gap [3.2, 4.0] m and CG arm [5.1, 6.4] m"), Name),
            ArmFastM < ArmIdleM &&
            BumperGapFastM >= 3.2 && BumperGapFastM <= 4.0 &&
            ArmFastM >= 5.1 && ArmFastM <= 6.4);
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

        // 3. Far Chase framing: wider bumper gap [4.3, 5.0] m, CG arm [6.2, 7.5] m, higher mount, +25 px above HUD
        Cam.View = FTourChaseCamera::EView::Far;
        Cam.Reset();
        Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);
        const double ArmFarM = -Cam.Offset.X * 0.01;
        const double BumperGapFarM = (-Cam.Offset.X + Cam.VehicleRig.RearBumperXCm) * 0.01;
        const double ZgndFarM = (Cam.Offset.Z + 50.0) * 0.01;
        const double BumperYFar = Cam.ComputeBumperScreenY();
        const double TopYFar = Cam.ComputeTopSilhouetteScreenY();
        const double HudGapFarPx = (HudTopY - BumperYFar) * 1080.0;
        FarPitchDeg[VIdx] = Cam.Aim.Pitch;
        FarHorizonY[VIdx] = Cam.ComputeHorizonScreenY();
        FarCarHeight[VIdx] = BumperYFar - TopYFar;
        FarOverTopDeg[VIdx] = Cam.ComputeOverTopElevationDeg();
        TestTrue(FString::Printf(TEXT("%s Far bumper gap in [4.3, 5.0] m, CG arm in [6.2, 7.5] m, and +0.30..0.42 m higher than Close"), Name),
            BumperGapFarM >= 4.3 && BumperGapFarM <= 5.0 &&
            ArmFarM >= 6.2 && ArmFarM <= 7.5 &&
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

    // 4b. Item 234: SU7 Ultra Close & Far Chase framing parity with Huracan GT3 & Porsche 992 GT3 R
    {
        const FTourChaseCamera::FVehicleRig Su7 = FTourChaseCamera::FVehicleRig::Su7Ultra();
        const FTourChaseCamera::FVehicleRig Huracan = FTourChaseCamera::FVehicleRig::HuracanGt3();
        const FTourChaseCamera::FVehicleRig Porsche = FTourChaseCamera::FVehicleRig::Porsche992Gt3R();

        // Named SI/cm SU7 constants + untouched GT3 & Hood rigs
        TestTrue(TEXT("SU7 Ultra named chase constants match Item 234 spec (640/186 Close, 730/224 Far)"),
            FMath::IsNearlyEqual(Su7.CloseArmCm, 640.0, 1e-6) &&
            FMath::IsNearlyEqual(Su7.CloseHeightCm, 186.0, 1e-6) &&
            FMath::IsNearlyEqual(Su7.FarArmCm, 730.0, 1e-6) &&
            FMath::IsNearlyEqual(Su7.FarHeightCm, 224.0, 1e-6) &&
            FMath::IsNearlyEqual(Su7.HoodXCm, 86.0, 1e-6) &&
            FMath::IsNearlyEqual(Su7.HoodZCm, 79.0, 1e-6));
        TestTrue(TEXT("Huracan GT3 & Porsche 992 GT3 R chase rigs remain unaltered"),
            FMath::IsNearlyEqual(Huracan.CloseArmCm, 545.0, 1e-6) &&
            FMath::IsNearlyEqual(Huracan.CloseHeightCm, 152.0, 1e-6) &&
            FMath::IsNearlyEqual(Huracan.FarArmCm, 645.0, 1e-6) &&
            FMath::IsNearlyEqual(Huracan.FarHeightCm, 188.0, 1e-6) &&
            FMath::IsNearlyEqual(Porsche.CloseArmCm, 555.0, 1e-6) &&
            FMath::IsNearlyEqual(Porsche.CloseHeightCm, 158.0, 1e-6) &&
            FMath::IsNearlyEqual(Porsche.FarArmCm, 655.0, 1e-6) &&
            FMath::IsNearlyEqual(Porsche.FarHeightCm, 194.0, 1e-6));

        // SU7 Close Chase parity with Huracan (index 1) & 992 (index 2)
        const double Gt3PitchAvg = 0.5 * (ClosePitchDeg[1] + ClosePitchDeg[2]);
        const double Gt3HorizonAvg = 0.5 * (CloseHorizonY[1] + CloseHorizonY[2]);
        const double Gt3CarHeightAvg = 0.5 * (CloseCarHeight[1] + CloseCarHeight[2]);
        TestTrue(TEXT("SU7 Close Chase pitch (-13.64 deg) matches GT3 framing within 0.5 deg"),
            FMath::IsNearlyEqual(ClosePitchDeg[0], -13.64, 0.10) &&
            FMath::Abs(ClosePitchDeg[0] - Gt3PitchAvg) <= 0.50);
        TestTrue(TEXT("SU7 Close Chase horizon Y (~21.9%) matches GT3 horizon (21.6-22.9%) within 1.0%"),
            FMath::IsNearlyEqual(CloseHorizonY[0], 0.219, 0.005) &&
            FMath::Abs(CloseHorizonY[0] - Gt3HorizonAvg) <= 0.010);
        TestTrue(TEXT("SU7 Close Chase car height (~45.0%) matches GT3 car height (43.3-44.6%) within 1.5%"),
            FMath::IsNearlyEqual(CloseCarHeight[0], 0.450, 0.008) &&
            FMath::Abs(CloseCarHeight[0] - Gt3CarHeightAvg) <= 0.015);
        TestTrue(TEXT("SU7 Close Chase bumper gap is 3.90 m and over-roof sightline >= 8.0 deg at 0 & 240 km/h"),
            FMath::IsNearlyEqual(CloseBumperGapM[0], 3.90, 0.01) &&
            CloseOverTopIdleDeg[0] >= 8.0 && CloseOverTopFastDeg[0] >= 8.5);

        // SU7 Far Chase verification
        TestTrue(TEXT("SU7 Far Chase achieves pitch ~-12.64 deg, horizon ~24.0%, car height ~38.4%, over-roof ~10.16 deg"),
            FMath::IsNearlyEqual(FarPitchDeg[0], -12.64, 0.10) &&
            FMath::IsNearlyEqual(FarHorizonY[0], 0.240, 0.005) &&
            FMath::IsNearlyEqual(FarCarHeight[0], 0.384, 0.008) &&
            FMath::IsNearlyEqual(FarOverTopDeg[0], 10.16, 0.15));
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCameraGamepadCycleViewChecks, "UnrealTour.Camera.GamepadCycleView",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourCameraGamepadCycleViewChecks::RunTest(const FString&)
{
    // 1. Keyboard V and Gamepad View/Back (Gamepad_Special_Left) both trigger camera cycling.
    TestTrue(TEXT("Keyboard V is wired for in-game camera cycling"),
        FTourChaseCamera::IsCycleViewKey(EKeys::V));
    TestTrue(TEXT("Gamepad_Special_Left (View/Back/Share) is wired for in-game camera cycling"),
        FTourChaseCamera::IsCycleViewKey(EKeys::Gamepad_Special_Left));

    // 2. Zero conflicts with Pause, Recovery, Inspect, Look Back, Gear Shift / Spectate Car Switch, or Menu controls.
    const FKey ReservedInGameKeys[] = {
        EKeys::Gamepad_Special_Right,     // Pause / Settings close
        EKeys::Gamepad_FaceButton_Top,    // Track Recovery (Y)
        EKeys::Gamepad_FaceButton_Right,  // Inspect toggle (B)
        EKeys::Gamepad_RightThumbstick,   // Look Back (R3)
        EKeys::Gamepad_LeftShoulder,      // Downshift / Spectate Prev Car (LB)
        EKeys::Gamepad_RightShoulder,     // Upshift / Spectate Next Car (RB)
        EKeys::Gamepad_FaceButton_Bottom, // Menu Accept (A)
        EKeys::Gamepad_FaceButton_Left,   // Settings Reset (X)
        EKeys::Escape,
        EKeys::F1
    };
    for (const FKey& OtherKey : ReservedInGameKeys)
    {
        TestFalse(FString::Printf(TEXT("Camera cycle binding does not conflict with %s"), *OtherKey.ToString()),
            FTourChaseCamera::IsCycleViewKey(OtherKey));
    }

    // 3. Overlay & mode gating: active in Drive/Race/Spectate, blocked in Pause/Settings/Inspect/inactive.
    TestTrue(TEXT("Gamepad_Special_Left cycles view during active Drive/Race/Spectate"),
        FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true));
    TestTrue(TEXT("Keyboard V cycles view during active Drive/Race/Spectate"),
        FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, true, false));
    TestFalse(TEXT("Camera cycle is blocked while Pause/Settings overlay is open"),
        FTourChaseCamera::ShouldCycleViewOnInput(true, false, true, true, true));
    TestFalse(TEXT("Camera cycle is blocked while Inspect orbit mode is active"),
        FTourChaseCamera::ShouldCycleViewOnInput(false, true, true, true, true));
    TestFalse(TEXT("Camera cycle is blocked when neither Drive nor Spectate/AutoDrive is active"),
        FTourChaseCamera::ShouldCycleViewOnInput(false, false, false, true, true));
    TestFalse(TEXT("No cycle occurs when neither key is pressed"),
        FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, false));

    // 4. Full cycle loop via Gamepad_Special_Left: Close -> Far -> Hood -> Roof -> Onboard -> Bumper -> Close.
    FTourChaseCamera Cam;
    Cam.SetVehicle(ETourVehicleId::Su7Ultra);
    Cam.Reset();
    TestEqual(TEXT("Starts in Close Chase"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Close));
    if (FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true)) Cam.CycleView();
    TestEqual(TEXT("1st View/Back press switches to Far Chase"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Far));
    if (FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true)) Cam.CycleView();
    TestEqual(TEXT("2nd View/Back press switches to Hood Cam"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Hood));
    if (FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true)) Cam.CycleView();
    TestEqual(TEXT("3rd View/Back press switches to Roof Pod"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Roof));
    if (FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true)) Cam.CycleView();
    TestEqual(TEXT("4th View/Back press switches to Roll-Cage Onboard"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Onboard));
    if (FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true)) Cam.CycleView();
    TestEqual(TEXT("5th View/Back press switches to Bumper Cam"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Bumper));
    if (FTourChaseCamera::ShouldCycleViewOnInput(false, false, true, false, true)) Cam.CycleView();
    TestEqual(TEXT("6th View/Back press wraps back to Close Chase"), static_cast<uint8>(Cam.View), static_cast<uint8>(FTourChaseCamera::EView::Close));

    // 5. Settings Driving Camera description reflects both V and gamepad View in EN & zh-CN.
    const ETourLanguage PrevLang = TourLoc::GetLanguage();
    TourLoc::SetLanguage(ETourLanguage::English);
    const FString EnDesc = TourSettings::OptionDescription(TourSettings::ESettingId::CameraView);
    TestTrue(TEXT("EN Driving Camera description mentions V and gamepad View"),
        EnDesc.Contains(TEXT("V")) && EnDesc.Contains(TEXT("View")));
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    const FString ZhDesc = TourSettings::OptionDescription(TourSettings::ESettingId::CameraView);
    TestTrue(TEXT("zh-CN Driving Camera description mentions V and gamepad View"),
        ZhDesc.Contains(TEXT("V")) && ZhDesc.Contains(TEXT("View")));
    TourLoc::SetLanguage(PrevLang);

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCameraCollisionJoltChecks, "UnrealTour.Camera.CollisionJolt",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourCameraCollisionJoltChecks::RunTest(const FString&)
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

    // 1. Named SI/cm constant provenance checks.
    TestTrue(TEXT("Collision shock oscillator & shudder constants match Wave 2B spec"),
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockMinDeltaVMps, 0.45, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockSmoothMinMps, 0.50, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockSmoothMaxMps, 14.0, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockOmegaNRadS, 28.0, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockZeta, 0.72, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockMaxPunchCm, 14.0, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockMinAngleDeg, 0.60, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockMaxAngleDeg, 3.20, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockShudderFreq1Hz, 22.0, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockShudderFreq2Hz, 37.0, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockShudderTauS, 0.16, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockShudderMinCm, 0.30, 1e-9) &&
        FMath::IsNearlyEqual(FTourChaseCamera::CollisionShockShudderMaxCm, 1.80, 1e-9) &&
        FTourChaseCamera::CollisionShockMaxBumperScreenY < HudTopY);

    // 2. Zero impact & sub-threshold (< 0.45 m/s) produce 0.0 shock and bit-identical clean driving framing.
    for (int32 Hz : { 30, 60, 120 })
    {
        FTourChaseCamera CleanCam;
        FTourChaseCamera SubThreshCam;
        CleanCam.SetVehicle(ETourVehicleId::HuracanGt3);
        SubThreshCam.SetVehicle(ETourVehicleId::HuracanGt3);
        CleanCam.Reset();
        SubThreshCam.Reset();

        const double Dt = 1.0 / double(Hz);
        bool bBitIdentical = true;
        for (int32 Step = 0; Step < Hz; ++Step)
        {
            if (Step == 2) SubThreshCam.NotifyCollision(FVector::ZeroVector, 0.0);
            if (Step == 4) SubThreshCam.NotifyCollision(FVector(-0.20, 0.10, 0.0), -1.0);
            if (Step == 6) SubThreshCam.NotifyCollision(FVector(0.0, 0.449, 0.0), 1.0);
            if (Step == 8) SubThreshCam.NotifyCollision(FVector(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0), 0.0);

            const FVector Vel(45.0, 0.0, 0.0);
            CleanCam.Update(Dt, Vel, 0.0, 10.0, 0.0);
            SubThreshCam.Update(Dt, Vel, 0.0, 10.0, 0.0);

            if (SubThreshCam.IsCollisionShockActive() ||
                !SubThreshCam.ShockOffsetCm.IsZero() ||
                SubThreshCam.ShockPitchDeg != 0.0 ||
                SubThreshCam.ShockRollDeg != 0.0 ||
                SubThreshCam.Offset != CleanCam.Offset ||
                SubThreshCam.Aim != CleanCam.Aim ||
                SubThreshCam.Fov != CleanCam.Fov)
            {
                bBitIdentical = false;
                break;
            }
        }
        TestTrue(FString::Printf(TEXT("Sub-threshold (<0.45 m/s) & clean driving @%dHz are 100%% bit-identical with 0.0 shock"), Hz),
            bBitIdentical);
    }

    // 3. Moderate & heavy frontal/rear/left/right impacts across 30/60/120 Hz.
    struct FImpactCase
    {
        const TCHAR* Name;
        FVector LocalDeltaVMps;
        double SideSign;
        double ExpectedPunchXSign; // +1, -1, or 0
        double ExpectedPunchYSign; // +1, -1, or 0
        double ExpectedPitchSign;  // +1, -1, or 0
        double ExpectedRollSign;   // +1, -1, or 0
        bool bHeavy;
    };
    const FImpactCase Cases[] = {
        { TEXT("ModerateFrontal"), FVector(-6.0,  0.0, 0.0),  0.0,  1.0,  0.0, -1.0,  0.0, false },
        { TEXT("HeavyFrontal"),    FVector(-14.0, 0.0, 0.0),  0.0,  1.0,  0.0, -1.0,  0.0, true  },
        { TEXT("ModerateRear"),    FVector( 6.0,  0.0, 0.0),  0.0, -1.0,  0.0,  1.0,  0.0, false },
        { TEXT("HeavyRear"),       FVector( 14.0, 0.0, 0.0),  0.0, -1.0,  0.0,  1.0,  0.0, true  },
        { TEXT("ModerateLeft"),    FVector( 0.0,  6.0, 0.0), -1.0,  0.0, -1.0,  0.0, -1.0, false },
        { TEXT("HeavyLeft"),       FVector( 0.0, 14.0, 0.0), -1.0,  0.0, -1.0,  0.0, -1.0, true  },
        { TEXT("ModerateRight"),   FVector( 0.0, -6.0, 0.0),  1.0,  0.0,  1.0,  0.0,  1.0, false },
        { TEXT("HeavyRight"),      FVector( 0.0, -14.0,0.0),  1.0,  0.0,  1.0,  0.0,  1.0, true  },
    };

    double HeavyLeftPeakY = 0.0, HeavyRightPeakY = 0.0;
    double HeavyLeftPeakRoll = 0.0, HeavyRightPeakRoll = 0.0;

    for (const FImpactCase& Case : Cases)
    {
        for (int32 Hz : { 30, 60, 120 })
        {
            FTourChaseCamera Cam;
            FTourChaseCamera CleanRef;
            Cam.SetVehicle(ETourVehicleId::Su7Ultra);
            CleanRef.SetVehicle(ETourVehicleId::Su7Ultra);
            Cam.View = FTourChaseCamera::EView::Close;
            CleanRef.View = FTourChaseCamera::EView::Close;
            Cam.Reset();
            CleanRef.Reset();

            const double Dt = 1.0 / double(Hz);
            const FVector SteadyVel(40.0, 0.0, 0.0);
            // Settle baseline driving springs before impact.
            for (int32 K = 0; K < Hz; ++K)
            {
                Cam.Update(Dt, SteadyVel, 0.0, 0.0, 0.0);
                CleanRef.Update(Dt, SteadyVel, 0.0, 0.0, 0.0);
            }

            Cam.NotifyCollision(Case.LocalDeltaVMps, Case.SideSign);
            TestTrue(FString::Printf(TEXT("%s @%dHz activates collision shock"), Case.Name, Hz),
                Cam.IsCollisionShockActive());

            double PeakOffsetCm = 0.0;
            double PeakPitchAbsDeg = 0.0;
            double PeakRollAbsDeg = 0.0;
            double SignedPeakX = 0.0, SignedPeakY = 0.0;
            double SignedPeakPitch = 0.0, SignedPeakRoll = 0.0;
            double MaxBumperY = 0.0;
            double MinClearanceBehindBumperCm = 1.0e9;

            double OffsetAt06s = 0.0;
            double AngleAt06s = 0.0;
            const int32 Step06s = FMath::RoundToInt32(0.60 * double(Hz));
            const int32 TotalSteps = Hz; // 1.0 s total

            for (int32 Step = 1; Step <= TotalSteps; ++Step)
            {
                Cam.Update(Dt, SteadyVel, 0.0, 0.0, 0.0);
                CleanRef.Update(Dt, SteadyVel, 0.0, 0.0, 0.0);

                const double OffsetMag = Cam.ShockOffsetCm.Size();
                const double AngleMag = FMath::Sqrt(
                    Cam.ShockPitchDeg * Cam.ShockPitchDeg + Cam.ShockRollDeg * Cam.ShockRollDeg);
                PeakOffsetCm = FMath::Max(PeakOffsetCm, OffsetMag);
                PeakPitchAbsDeg = FMath::Max(PeakPitchAbsDeg, FMath::Abs(Cam.ShockPitchDeg));
                PeakRollAbsDeg = FMath::Max(PeakRollAbsDeg, FMath::Abs(Cam.ShockRollDeg));
                if (FMath::Abs(Cam.ShockOffsetCm.X) > FMath::Abs(SignedPeakX)) SignedPeakX = Cam.ShockOffsetCm.X;
                if (FMath::Abs(Cam.ShockOffsetCm.Y) > FMath::Abs(SignedPeakY)) SignedPeakY = Cam.ShockOffsetCm.Y;
                if (FMath::Abs(Cam.ShockPitchDeg) > FMath::Abs(SignedPeakPitch)) SignedPeakPitch = Cam.ShockPitchDeg;
                if (FMath::Abs(Cam.ShockRollDeg) > FMath::Abs(SignedPeakRoll)) SignedPeakRoll = Cam.ShockRollDeg;

                MaxBumperY = FMath::Max(MaxBumperY, Cam.ComputeBumperScreenY());
                const double ClearanceCm = -Cam.Offset.X + Cam.VehicleRig.RearBumperXCm;
                MinClearanceBehindBumperCm = FMath::Min(MinClearanceBehindBumperCm, ClearanceCm);

                if (Step == Step06s)
                {
                    OffsetAt06s = OffsetMag;
                    AngleAt06s = AngleMag;
                }
            }

            if (Hz == 60)
            {
                if (FCString::Strcmp(Case.Name, TEXT("HeavyLeft")) == 0)
                {
                    HeavyLeftPeakY = SignedPeakY;
                    HeavyLeftPeakRoll = SignedPeakRoll;
                }
                else if (FCString::Strcmp(Case.Name, TEXT("HeavyRight")) == 0)
                {
                    HeavyRightPeakY = SignedPeakY;
                    HeavyRightPeakRoll = SignedPeakRoll;
                }
            }

            const double PeakAngleCombined = FMath::Max(PeakPitchAbsDeg, PeakRollAbsDeg);
            const double MinExpectedPunchCm = Case.bHeavy ? 10.0 : 3.0;
            TestTrue(FString::Printf(TEXT("%s @%dHz bounded translational punch [%.1f, 14.0] cm (got %.2f cm)"),
                Case.Name, Hz, MinExpectedPunchCm, PeakOffsetCm),
                PeakOffsetCm >= MinExpectedPunchCm && PeakOffsetCm <= FTourChaseCamera::CollisionShockMaxPunchCm + 1e-6);
            TestTrue(FString::Printf(TEXT("%s @%dHz bounded pitch/roll <= 3.2 deg (pitch=%.2f, roll=%.2f)"),
                Case.Name, Hz, PeakPitchAbsDeg, PeakRollAbsDeg),
                PeakAngleCombined >= 0.55 &&
                PeakPitchAbsDeg <= FTourChaseCamera::CollisionShockMaxAngleDeg + 1e-6 &&
                PeakRollAbsDeg <= FTourChaseCamera::CollisionShockMaxAngleDeg + 1e-6);

            if (Case.ExpectedPunchXSign != 0.0)
            {
                TestTrue(FString::Printf(TEXT("%s @%dHz longitudinal punch direction matches impact"), Case.Name, Hz),
                    SignedPeakX * Case.ExpectedPunchXSign > 2.5);
            }
            if (Case.ExpectedPunchYSign != 0.0)
            {
                TestTrue(FString::Printf(TEXT("%s @%dHz lateral punch direction matches impact"), Case.Name, Hz),
                    SignedPeakY * Case.ExpectedPunchYSign > 2.5);
            }
            if (Case.ExpectedPitchSign != 0.0)
            {
                TestTrue(FString::Printf(TEXT("%s @%dHz pitch knock direction matches impact"), Case.Name, Hz),
                    SignedPeakPitch * Case.ExpectedPitchSign > 0.5);
            }
            else
            {
                TestTrue(FString::Printf(TEXT("%s @%dHz pure side hit produces zero unwanted pitch"), Case.Name, Hz),
                    PeakPitchAbsDeg <= 0.15);
            }
            if (Case.ExpectedRollSign != 0.0)
            {
                TestTrue(FString::Printf(TEXT("%s @%dHz roll knock direction matches impact"), Case.Name, Hz),
                    SignedPeakRoll * Case.ExpectedRollSign > 0.5);
            }
            else
            {
                TestTrue(FString::Printf(TEXT("%s @%dHz centered fore/aft hit produces zero unwanted roll"), Case.Name, Hz),
                    PeakRollAbsDeg <= 1e-6);
            }

            TestTrue(FString::Printf(TEXT("%s @%dHz settles below 1%% within 0.6 s (off=%.5f/%.2f, ang=%.5f/%.2f)"),
                Case.Name, Hz, OffsetAt06s, PeakOffsetCm, AngleAt06s, PeakAngleCombined),
                OffsetAt06s <= PeakOffsetCm * 0.01 &&
                AngleAt06s <= PeakAngleCombined * 0.01);
            TestTrue(FString::Printf(TEXT("%s @%dHz auto-zeroes completely by 1.0 s with zero lingering jitter"), Case.Name, Hz),
                !Cam.IsCollisionShockActive() &&
                Cam.ShockOffsetCm.IsZero() &&
                Cam.ShockPitchDeg == 0.0 &&
                Cam.ShockRollDeg == 0.0 &&
                Cam.Offset.Equals(CleanRef.Offset, 1e-6) &&
                Cam.Aim.Equals(CleanRef.Aim, 1e-6));
            TestTrue(FString::Printf(TEXT("%s @%dHz strictly preserves bottom HUD clearance (maxBumperY=%.4f < %.4f)"),
                Case.Name, Hz, MaxBumperY, HudTopY),
                MaxBumperY <= FTourChaseCamera::CollisionShockMaxBumperScreenY + 1e-5 &&
                MaxBumperY < HudTopY);
            TestTrue(FString::Printf(TEXT("%s @%dHz strictly preserves MinArmBehindBumperCm (min=%.2f cm)"),
                Case.Name, Hz, MinClearanceBehindBumperCm),
                MinClearanceBehindBumperCm >= Cam.Tuning.MinArmBehindBumperCm - 1e-3);
        }
    }

    TestTrue(TEXT("Left and right heavy impacts produce symmetric opposite roll knock"),
        FMath::IsNearlyEqual(HeavyLeftPeakRoll, -HeavyRightPeakRoll, 1e-4) &&
        HeavyLeftPeakRoll < -2.5 && HeavyRightPeakRoll > 2.5 &&
        HeavyLeftPeakY < -10.0 && HeavyRightPeakY > 10.0);

    // 4. Rapid repeated multi-frame impacts remain strictly bounded (<= 14 cm, <= 3.2 deg).
    {
        FTourChaseCamera MultiCam;
        MultiCam.SetVehicle(ETourVehicleId::HuracanGt3);
        MultiCam.Reset();
        double PeakOff = 0.0, PeakAng = 0.0;
        for (int32 K = 0; K < 30; ++K)
        {
            if (K < 5)
            {
                MultiCam.NotifyCollision(FVector(-12.0, 8.0, 0.0), -1.0);
            }
            MultiCam.Update(1.0 / 60.0, FVector(30.0, 0.0, 0.0), 0.0, 0.0, 0.0);
            PeakOff = FMath::Max(PeakOff, MultiCam.ShockOffsetCm.Size());
            PeakAng = FMath::Max(PeakAng, FMath::Max(FMath::Abs(MultiCam.ShockPitchDeg), FMath::Abs(MultiCam.ShockRollDeg)));
        }
        TestTrue(TEXT("Repeated multi-frame impacts never exceed 14 cm punch or 3.2 deg knock"),
            PeakOff <= FTourChaseCamera::CollisionShockMaxPunchCm + 1e-6 &&
            PeakAng <= FTourChaseCamera::CollisionShockMaxAngleDeg + 1e-6);
    }

    // 5. All 3 vehicles: hard -1.4g braking + heavy frontal crash preserves MinArmBehindBumperCm,
    //    rear crash preserves HUD clearance, and Hood Cam scales cleanly without hood-mesh clipping.
    for (int32 VIdx = 0; VIdx < 3; ++VIdx)
    {
        const ETourVehicleId VehId = Vehicles[VIdx];
        const TCHAR* Name = VehicleNames[VIdx];

        // 5a. Close & Far Chase under simultaneous -1.4g braking + heavy frontal crash + rear crash
        for (FTourChaseCamera::EView ChaseView : { FTourChaseCamera::EView::Close, FTourChaseCamera::EView::Far })
        {
            FTourChaseCamera Cam;
            Cam.SetVehicle(VehId);
            Cam.View = ChaseView;
            Cam.Reset();
            // Settle at 240 km/h first before hard -1.4g braking into a barrier.
            for (int32 K = 0; K < 180; ++K)
            {
                Cam.Update(1.0 / 60.0, FVector(240.0 / 3.6, 0.0, 0.0), 0.0, 0.0, 0.0);
            }
            for (int32 K = 0; K < 30; ++K)
            {
                const double V = FMath::Max(10.0, (240.0 / 3.6) - 1.4 * 9.81 * (double(K + 1) / 60.0));
                if (K == 15) Cam.NotifyCollision(FVector(-18.0, 0.0, 0.0), 0.0);
                Cam.Update(1.0 / 60.0, FVector(V, 0.0, 0.0), 0.0, 0.0, 0.0);
                const double ClearanceCm = -Cam.Offset.X + Cam.VehicleRig.RearBumperXCm;
                TestTrue(FString::Printf(TEXT("%s chase view %d hard braking + crash keeps MinArmBehindBumperCm"),
                    Name, int32(ChaseView)),
                    ClearanceCm >= Cam.Tuning.MinArmBehindBumperCm - 1e-3);
                if (K >= 15)
                {
                    TestTrue(FString::Printf(TEXT("%s chase view %d hard braking + crash keeps HUD clearance"),
                        Name, int32(ChaseView)),
                        Cam.ComputeBumperScreenY() <= FTourChaseCamera::CollisionShockMaxBumperScreenY + 1e-5 &&
                        Cam.ComputeBumperScreenY() < HudTopY);
                }
            }

            // Heavy rear-end shunt (upward pitch shock) must NEVER push rear bumper into bottom HUD.
            Cam.Reset();
            Cam.Update(1.0 / 60.0, FVector(30.0, 0.0, 0.0), 0.0, 0.0, 0.0);
            Cam.NotifyCollision(FVector(16.0, 0.0, 0.0), 0.0);
            for (int32 K = 0; K < 40; ++K)
            {
                Cam.Update(1.0 / 60.0, FVector(30.0, 0.0, 0.0), 0.0, 0.0, 0.0);
                TestTrue(FString::Printf(TEXT("%s chase view %d heavy rear shunt preserves HUD clearance"),
                    Name, int32(ChaseView)),
                    Cam.ComputeBumperScreenY() <= FTourChaseCamera::CollisionShockMaxBumperScreenY + 1e-5 &&
                    Cam.ComputeBumperScreenY() < HudTopY);
            }
        }

        // 5b. Hood Cam: subtle planted shock, zero hood-mesh downward clipping, clean settle <= 0.6s
        FTourChaseCamera HoodCam;
        HoodCam.SetVehicle(VehId);
        HoodCam.View = FTourChaseCamera::EView::Hood;
        HoodCam.Reset();
        HoodCam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
        const double BaselineHoodZ = HoodCam.Offset.Z;

        // Heavy diagonal + upward chassis DeltaV (tries to push camera downward relative to cowl)
        HoodCam.NotifyCollision(FVector(-14.0, 10.0, 8.0), -1.0);
        double HoodPeakOff = 0.0, HoodPeakAng = 0.0, HoodMinZ = 1.0e9;
        double HoodOffAt06s = 0.0, HoodAngAt06s = 0.0;
        for (int32 Step = 1; Step <= 60; ++Step)
        {
            HoodCam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
            const double OffMag = HoodCam.ShockOffsetCm.Size();
            const double AngMag = FMath::Max(FMath::Abs(HoodCam.ShockPitchDeg), FMath::Abs(HoodCam.ShockRollDeg));
            HoodPeakOff = FMath::Max(HoodPeakOff, OffMag);
            HoodPeakAng = FMath::Max(HoodPeakAng, AngMag);
            HoodMinZ = FMath::Min(HoodMinZ, HoodCam.Offset.Z);
            if (Step == 36) // 0.60 s at 60 Hz
            {
                HoodOffAt06s = OffMag;
                HoodAngAt06s = AngMag;
            }
        }
        const double MaxHoodPunch = FTourChaseCamera::CollisionShockMaxPunchCm * FTourChaseCamera::CollisionShockHoodPunchScale;
        const double MaxHoodAngle = FTourChaseCamera::CollisionShockMaxAngleDeg * FTourChaseCamera::CollisionShockHoodAngleScale;
        TestTrue(FString::Printf(TEXT("%s Hood Cam shock is subtle & planted (off=%.2f<=%.2f cm, ang=%.2f<=%.2f deg)"),
            Name, HoodPeakOff, MaxHoodPunch, HoodPeakAng, MaxHoodAngle),
            HoodPeakOff > 0.8 && HoodPeakOff <= MaxHoodPunch + 1e-6 &&
            HoodPeakAng > 0.5 && HoodPeakAng <= MaxHoodAngle + 1e-6);
        TestTrue(FString::Printf(TEXT("%s Hood Cam never clips downward into hood mesh (minZ=%.2f >= %.2f)"),
            Name, HoodMinZ, BaselineHoodZ - FTourChaseCamera::CollisionShockHoodMaxDownCm - 0.5),
            HoodMinZ >= BaselineHoodZ - FTourChaseCamera::CollisionShockHoodMaxDownCm - 0.5);
        TestTrue(FString::Printf(TEXT("%s Hood Cam settles <1%% within 0.6s and auto-zeroes by 1.0s"), Name),
            HoodOffAt06s <= HoodPeakOff * 0.01 &&
            HoodAngAt06s <= HoodPeakAng * 0.01 &&
            !HoodCam.IsCollisionShockActive());
    }

    // 6. Bridge soffit ceiling clamp protects underpass camera even during active upward collision shock.
    {
        TourCircuit::FCrossoverZone Underpass;
        Underpass.bActive = true;
        Underpass.UnderpassStartM = 2000.0;
        Underpass.UnderpassEndM = 2060.0;
        Underpass.OverpassSoffitZCm = 240.0; // low underpass soffit (2.40 m above actor origin)
        Underpass.AabbCm = FBox2D(FVector2D(-5000.0, -5000.0), FVector2D(5000.0, 5000.0));

        FTourChaseCamera BridgeCam;
        BridgeCam.SetVehicle(ETourVehicleId::Su7Ultra);
        BridgeCam.View = FTourChaseCamera::EView::Far; // Z = 224 cm
        BridgeCam.Reset();
        BridgeCam.NotifyCollision(FVector(0.0, 0.0, -14.0), 0.0); // upward camera shock
        BridgeCam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);

        FVector CamWorldPos = FVector(0.0, 0.0, 0.0) + BridgeCam.Offset;
        const bool bClamped = FTourChaseCamera::ClampBridgeSoffitCeiling(Underpass, 2030.0, CamWorldPos);
        const double MaxAllowedZ = Underpass.OverpassSoffitZCm - FTourChaseCamera::UnderpassSoffitMarginCm;
        TestTrue(TEXT("ClampBridgeSoffitCeiling clamps shocked Far Chase camera cleanly below overpass soffit"),
            bClamped && CamWorldPos.Z <= MaxAllowedZ + 1e-6);
    }

    // 7. Reset(), CycleView(), SetVehicle(), and external View change cleanly zero all shock state.
    {
        FTourChaseCamera Cam;
        Cam.SetVehicle(ETourVehicleId::Su7Ultra);
        Cam.Reset();
        Cam.NotifyCollision(FVector(-12.0, 6.0, 0.0), -1.0);
        Cam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
        TestTrue(TEXT("Shock active before Reset()"), Cam.IsCollisionShockActive() && Cam.ShockOffsetCm.Size() > 1.0);
        Cam.Reset();
        TestTrue(TEXT("Reset() zeroes all shock state immediately"),
            !Cam.IsCollisionShockActive() && Cam.ShockOffsetCm.IsZero() &&
            Cam.ShockPitchDeg == 0.0 && Cam.ShockRollDeg == 0.0);

        Cam.NotifyCollision(FVector(-12.0, 6.0, 0.0), -1.0);
        Cam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
        Cam.CycleView();
        TestTrue(TEXT("CycleView() zeroes all shock state"),
            !Cam.IsCollisionShockActive() && Cam.ShockOffsetCm.IsZero() &&
            Cam.ShockPitchDeg == 0.0 && Cam.ShockRollDeg == 0.0);

        Cam.NotifyCollision(FVector(-12.0, 6.0, 0.0), -1.0);
        Cam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
        Cam.SetVehicle(ETourVehicleId::Porsche992Gt3R);
        TestTrue(TEXT("SetVehicle() change zeroes all shock state"),
            !Cam.IsCollisionShockActive() && Cam.ShockOffsetCm.IsZero() &&
            Cam.ShockPitchDeg == 0.0 && Cam.ShockRollDeg == 0.0);

        Cam.NotifyCollision(FVector(-12.0, 6.0, 0.0), -1.0);
        Cam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
        Cam.View = FTourChaseCamera::EView::Close; // external Settings view switch
        Cam.Update(1.0 / 60.0, FVector(40.0, 0.0, 0.0), 0.0, 0.0, 0.0);
        TestTrue(TEXT("External View switch zeroes all shock state"),
            !Cam.IsCollisionShockActive() && Cam.ShockOffsetCm.IsZero() &&
            Cam.ShockPitchDeg == 0.0 && Cam.ShockRollDeg == 0.0);
    }

    return true;
}
#endif
