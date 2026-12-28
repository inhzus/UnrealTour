#include "../TourMode.h"
#include "../Menu/TourMenuStage.h"
#include "../Rendering/TourLookDev.h"
#include "../Track/CircuitLayout.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "UnrealClient.h"

namespace TourModeCameraInternal
{
    // Catch fencing has no camera collision. Project the end of the boom
    // onto the same barrier profile used to build the circuit. Pull the lens
    // inward about the cabin and widen it to keep the car framed.
    void ClearFence(FTourChaseCamera& Rig, const TourDrive::FRoute& Route, int32 Near,
                    const FVector& Car, double Heading)
    {
        const FVector2D Car2D(Car.X, Car.Y);
        const FVector2D Boom = FVector2D(Rig.Offset).GetRotated(Heading);
        const auto End = Route.Project3D(FVector(Car2D.X + Boom.X, Car2D.Y + Boom.Y, Car.Z), Near);
        const FVector2D Right(-End.Tangent.Y, End.Tangent.X);
        const double Across = Boom | Right;
        const int32 Side = Across > 0 ? 1 : 0;
        const double Room = Route.WallAtEdge(End.Edge, Side) - 90.
            - FMath::Sign(Across) * ((Car2D - End.Point) | Right);
        if (FMath::Abs(Across) <= FMath::Max(1., Room)) return;
        const double Scale = FMath::Clamp(Room / FMath::Abs(Across), .30, 1.);
        Rig.Offset = FMath::Lerp(FVector(0, 0, 30), Rig.Offset, Scale);
        Rig.Fov = FMath::Min(104., 2. * FMath::RadiansToDegrees(FMath::Atan(FMath::Tan(
            FMath::DegreesToRadians(Rig.Fov * .5)) / Scale)));
    }
}

void ATourDriver::ApplyMenuCamera()
{
    if (!MenuStage) return;
    float Aspect = 16.f / 9.f;
    if (GEngine && GEngine->GameViewport && GEngine->GameViewport->Viewport)
    {
        const FIntPoint Size = GEngine->GameViewport->Viewport->GetSizeXY();
        if (Size.X > 0 && Size.Y > 0) Aspect = float(Size.X) / float(Size.Y);
    }
    const bool bTrackShowcase = (MenuPage == TourMenu::EPage::Track);
    const bool bHighAltitudeOverview = bTrackShowcase && (Menu.MapView == TourMenu::EMapView::TopDown);
    MenuStage->SetShowroomVisible(!bTrackShowcase);
    MenuStage->SetShowroomCameraMode(MenuPage == TourMenu::EPage::Vehicle);
    const bool bShowcaseChanged = !MenuTrackShowcaseState.IsSet() || MenuTrackShowcaseState.GetValue() != bTrackShowcase;
    const bool bOverviewAtmosChanged = !MenuTrackOverviewAtmosphereState.IsSet() || MenuTrackOverviewAtmosphereState.GetValue() != bHighAltitudeOverview;
    const bool bCircuitViewCut = bTrackShowcase && MenuStage->ConsumeCameraCutRequest();
    if (bShowcaseChanged)
    {
        MenuTrackShowcaseState = bTrackShowcase;
        if (Circuit) Circuit->SetTrackRenderingVisible(bTrackShowcase);
        FTourLookDev::ApplyAtmospherePostProcess(
            Camera->PostProcessSettings,
            bTrackShowcase ? TourLookDev::EPostProcessContext::CircuitShowcase : TourLookDev::EPostProcessContext::Showroom,
            ActiveAtmosphere, ActiveTrackId(), Settings.bClouds);
        FTourLookDev::SetShowroomHeroRendering(!bTrackShowcase);
    }
    if (bShowcaseChanged || bOverviewAtmosChanged)
    {
        MenuTrackOverviewAtmosphereState = bHighAltitudeOverview;
        FTourLookDev::SetCircuitShowcaseAtmosphere(GetWorld(), bTrackShowcase, bHighAltitudeOverview);
    }
    if (bShowcaseChanged || bCircuitViewCut)
    {
        if (APlayerController* PC = Cast<APlayerController>(GetController()))
        {
            if (PC->PlayerCameraManager)
            {
                PC->PlayerCameraManager->SetGameCameraCutThisFrame();
            }
        }
    }
    if (bTrackShowcase)
    {
        FVector Location; FRotator Rotation; float Fov = 48.f;
        MenuStage->SetCircuitAspectRatio(Aspect);
        MenuStage->GetCircuitCameraView(Aspect, Location, Rotation, Fov);
        Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
        Camera->SetAutoCalculateOrthoPlanes(true);
        Camera->SetUpdateOrthoPlanes(true);
        Camera->SetWorldLocationAndRotation(Location, Rotation);
        Camera->SetFieldOfView(Fov);
        return;
    }
    const FTransform& Hero = MenuStage->GetShowroomView();
    Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
    Camera->SetWorldLocationAndRotation(Hero.GetLocation(), Hero.GetRotation());
    Camera->SetFieldOfView(2.f * FMath::RadiansToDegrees(FMath::Atan(.303f * FMath::Max(1.f, Aspect / 1.778f))));
    Camera->PostProcessSettings.DepthOfFieldFocalDistance = MenuStage->GetShowroomFocalDistance();
}

void ATourDriver::CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult)
{
    if (bMenu)
    {
        ApplyMenuCamera();
        Super::CalcCamera(DeltaTime, OutResult);
        OutResult.AspectRatioAxisConstraint = (MenuPage == TourMenu::EPage::Track)
            ? AspectRatio_MaintainYFOV : AspectRatio_MaintainXFOV;
        return;
    }
    // Compose after physics, using the final heading of the focused car. The chase boom must not
    // amplify suspension pitch and roll or trail the car by one physics step.
    if (!bPhoto && !bInspect)
    {
        const ATourDriver* Focus = GetFocusedCar();
        const FRotator Heading(0, Focus->GetActorRotation().Yaw, 0);
        // Ensure per-vehicle rig and user Settings offsets (HeightOffsetCm, FovOffsetDeg, CameraView)
        // are always reflected live — even on frame 0 or while paused inside the Settings menu —
        // with HeightOffsetCm and FovOffsetDeg applied BEFORE bumper-anchor pitch calculation.
        const bool bVehicleChanged = (Chase.VehicleRig.VehicleId != Focus->Vehicle().Model);
        if (bVehicleChanged) Chase.SetVehicle(Focus->Vehicle().Model);
        if (bVehicleChanged || !Chase.bHasUpdated ||
            Chase.AppliedView != Chase.View ||
            !FMath::IsNearlyEqual(Chase.AppliedHeightOffsetCm, Settings.HeightOffsetCm, 1e-4) ||
            !FMath::IsNearlyEqual(Chase.AppliedFovOffsetDeg, Settings.FovOffsetDeg, 1e-4))
        {
            Chase.ReapplySettingsOffsets(Settings.HeightOffsetCm, Settings.FovOffsetDeg);
        }
        FVector CamWorldPos = Focus->GetActorLocation() + Heading.RotateVector(Chase.Offset);
        if (Route.Survey.IsValid() && Route.Survey->Crossover.bActive)
        {
            const double FocusStationM = Focus->Lap.Previous * 0.01;
            FTourChaseCamera::ClampBridgeSoffitCeiling(Route.Survey->Crossover, FocusStationM, CamWorldPos);
        }
        Camera->SetWorldLocationAndRotation(CamWorldPos, Heading + Chase.Aim);
        Camera->SetFieldOfView(FMath::Clamp(float(Chase.Fov), 35.f, 110.f));
    }
    Super::CalcCamera(DeltaTime, OutResult);
    if (!bPhoto && !bInspect) OutResult.AspectRatioAxisConstraint = AspectRatio_MaintainYFOV;
}

void ATourDriver::UpdateChaseCamera(APlayerController* PC, float Dt, bool Live, double Kerb, const TourDrive::FProjection& Road)
{
    const auto Down = [PC, Live](FKey Key) { return Live && PC->IsInputKeyDown(Key) ? 1.f : 0.f; };
    const auto Axis = [PC, Live](FKey Key) { return Live ? PC->GetInputAnalogKeyState(Key) : 0.f; };

    const bool bFinishAutoCam = FinishPresentation.IsAutoCooldownActive() && (FinishPresentation.CameraSweepAlpha > 1.e-4f);
    FTourLookInput Look;
    if (Live && !bInspect && !bFinishAutoCam)
    {
        using EGlance = FTourLookInput::EGlance;
        if (Down(EKeys::C) || Down(EKeys::Gamepad_RightThumbstick)) Look.Glance = EGlance::Rear;
        else if (Down(EKeys::Q)) Look.Glance = EGlance::Left;
        else if (Down(EKeys::E)) Look.Glance = EGlance::Right;
        Look.Stick = FVector2D(Axis(EKeys::Gamepad_RightX), Axis(EKeys::Gamepad_RightY));
    }
    const bool CanOrbit = !bInspect && !bFinishAutoCam && (Live || IsInteractiveAutoDrive());
    if (CanOrbit && PC->IsInputKeyDown(EKeys::RightMouseButton) && PC->PlayerInput)
    {
        Look.bDragging = true;
        Look.MouseDelta = FVector2D(PC->PlayerInput->GetRawKeyValue(EKeys::MouseX),
                                    PC->PlayerInput->GetRawKeyValue(EKeys::MouseY));
    }
    LastKerb = Kerb;
    const ATourDriver* FocusCar = GetFocusedCar();
    const bool bWatchingSelf = (FocusCar == this);
    const FVector FocusPos = FocusCar->GetActorLocation();
    const FVector FocusVel = FocusCar->Chassis->GetPhysicsLinearVelocity() * .01;
    const double FocusYaw = FocusCar->GetActorRotation().Yaw;
    const double FocusYawRateDeg = FocusCar->Chassis->GetPhysicsAngularVelocityInDegrees().Z;
    const double FocusKerb = FocusCar->LastKerb;
    const TourDrive::FProjection FocusRoad = bWatchingSelf ? Road : Route.Project3D(FocusPos, FocusCar->LastRoadEdge);
    const int32 FocusEdge = FocusRoad.Edge;
    const double FocusYawRad = FMath::DegreesToRadians(FocusYaw);
    const FVector2D CarFwd2D(FMath::Cos(FocusYawRad), FMath::Sin(FocusYawRad));
    const double HeadingAlign = FVector2D::DotProduct(CarFwd2D, FocusRoad.Tangent);
    const double SignedRoadGrade = Route.GradeAt(FocusRoad.Along) * HeadingAlign;

    Chase.SetVehicle(FocusCar->Vehicle().Model);
    // Wave 2B: Feed lock-free PT->GT collision telemetry into the chase/hood shock oscillator.
    if (!bInspect)
    {
        const FTourCollisionEvent& CollisionEvent = FocusCar->GetLastCollisionEvent();
        if (CollisionEvent.bValid &&
            CollisionEvent.LocalDeltaVMps.Size() >= FTourChaseCamera::CollisionShockMinDeltaVMps)
        {
            const double LateralSideSign = FMath::Sign(CollisionEvent.LocalPointM.Y);
            Chase.NotifyCollision(CollisionEvent.LocalDeltaVMps, LateralSideSign);
        }
    }
    FTourChaseCamera::FContext CamContext;
    CamContext.HeightOffsetCm = Settings.HeightOffsetCm;
    CamContext.FovOffsetDeg = Settings.FovOffsetDeg;
    CamContext.RoadGrade = SignedRoadGrade;
    CamContext.FinishSweepAlpha = double(FinishPresentation.CameraSweepAlpha);
    CamContext.FinishOrbitDeg = double(FinishPresentation.CameraOrbitDeg);
    CamContext.FinishExtraArmCm = TourRace::FinishConstants::CameraExtraArmCm;
    CamContext.FinishExtraHeightCm = TourRace::FinishConstants::CameraExtraHeightCm;
    CamContext.FinishTargetFovDeg = TourRace::FinishConstants::CameraTargetFovDeg;
    Chase.Update(Dt, FocusVel, FocusYaw, FocusYawRateDeg, FocusKerb, Look, CamContext);
    if (!bStraight && ((CanOrbit && Chase.IsOrbiting()) || Chase.IsFinishSweepActive()))
        TourModeCameraInternal::ClearFence(Chase, Route, FocusEdge, FocusPos, FocusYaw);
    if (Chase.bGlanceCut && PC->PlayerCameraManager)
        PC->PlayerCameraManager->SetGameCameraCutThisFrame();
}

void ATourDriver::UpdateInspectAndPhotoCamera(APlayerController* PC, float Dt, bool Live,
    bool bReference, bool bKerbGrassPhotos, bool bCircuitPhotos)
{
    if (bInspect && !bPhoto)
    {
        const auto Down = [PC, Live](FKey Key) { return Live && PC->IsInputKeyDown(Key) ? 1.f : 0.f; };
        const auto Axis = [PC, Live](FKey Key) { return Live ? PC->GetInputAnalogKeyState(Key) : 0.f; };
        const auto Stick = [](float X) { return FMath::Sign(X) * FMath::Max(0.f, (FMath::Abs(X) - .11f) / .89f); };
        Azimuth += Dt * 100 * (Stick(Axis(EKeys::Gamepad_RightX)) + Down(EKeys::Right) - Down(EKeys::Left));
        Elevation = FMath::Clamp(Elevation + Dt * 48 * (Stick(Axis(EKeys::Gamepad_RightY)) + Down(EKeys::Up) - Down(EKeys::Down)), 3.f, 78.f);
        Distance = FMath::Clamp(Distance + Dt * 380 * (Down(EKeys::PageDown) - Down(EKeys::PageUp)), 395.f, 1700.f);
    }
    if (!bCircuitPhotos && !bKerbGrassPhotos && (bPhoto || bInspect))
    {
        const ATourDriver* FocusCar = GetFocusedCar();
        const FVector InspectPos = FocusCar->GetActorLocation();
        const FVector InspectFwd = FocusCar->GetActorForwardVector();
        const FRotator Aim(-Elevation, FocusCar->GetActorRotation().Yaw + Azimuth, 0);
        // The GT3 chassis origin sits at its CG, 34.5 cm behind the body's
        // geometric midpoint, so shift orbit/photo targets forward to frame it.
        const double BodyCentreShift = FocusCar->Vehicle().BodyCentreCm;
        double TargetZ = bPhoto && PhotoStage >= 12 && PhotoStage < 14 ? -24. : bPhoto && PhotoStage >= 6 ? 17. : 50.;
        double TargetX = BodyCentreShift;
        if (bReference && PhotoStage >= 6 && PhotoStage < 12)
        {
            TargetZ = PhotoStage < 8 ? 21. : PhotoStage < 10 ? 36. : 9.;
            if (PhotoStage < 10) TargetX = BodyCentreShift + (PhotoStage < 8 ? -4. : 5.);
        }
        const FVector Focus = InspectPos + InspectFwd * TargetX + FVector(0, 0, TargetZ);
        Camera->SetWorldLocationAndRotation(Focus - Aim.Vector() * Distance, Aim);
    }
}
