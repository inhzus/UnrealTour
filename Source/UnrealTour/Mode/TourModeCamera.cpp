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
                    const FVector2D& Car, double Heading)
    {
        const FVector2D Boom = FVector2D(Rig.Offset).GetRotated(Heading);
        const auto End = Route.Project(Car + Boom, Near);
        const FVector2D Right(-End.Tangent.Y, End.Tangent.X);
        const double Across = Boom | Right;
        const int32 Side = Across > 0 ? 1 : 0;
        const double Room = Route.WallAtEdge(End.Edge, Side) - 90.
            - FMath::Sign(Across) * ((Car - End.Point) | Right);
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
    MenuStage->SetShowroomVisible(!bTrackShowcase);
    const bool bShowcaseChanged = !MenuTrackShowcaseState.IsSet() || MenuTrackShowcaseState.GetValue() != bTrackShowcase;
    const bool bCircuitViewCut = bTrackShowcase && MenuStage->ConsumeCameraCutRequest();
    if (bShowcaseChanged)
    {
        MenuTrackShowcaseState = bTrackShowcase;
        if (Circuit) Circuit->SetTrackRenderingVisible(bTrackShowcase);
        if (bTrackShowcase) FTourLookDev::ConfigureCircuitShowcasePostProcess(Camera->PostProcessSettings);
        else FTourLookDev::ConfigureShowroomPostProcess(Camera->PostProcessSettings);
        FTourLookDev::SetCircuitShowcaseAtmosphere(GetWorld(), bTrackShowcase);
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
    // Compose after physics, using the final heading of the focused car. The long boom must not
    // amplify suspension pitch and roll or trail the car by one physics step.
    if (!bPhoto && !bInspect)
    {
        const ATourDriver* Focus = GetFocusedCar();
        const FRotator Heading(0, Focus->GetActorRotation().Yaw, 0);
        FVector Mount = Chase.Offset;
        if (Focus->Body && Chase.View == FTourChaseCamera::EView::Hood)
            Mount.Z += Focus->Body->RearSightlineLift() * FMath::SmoothStep(95., 155., FMath::Abs(Chase.Aim.Yaw));
        // The GT3 car is shorter and lower than the SU7; pull the boom in to keep similar framing.
        Mount *= Focus->Vehicle().CameraScale;
        Mount.Z += float(Settings.HeightOffsetCm);
        Camera->SetWorldLocationAndRotation(Focus->GetActorLocation() + Heading.RotateVector(Mount), Heading + Chase.Aim);
        Camera->SetFieldOfView(FMath::Clamp(float(Chase.Fov + Settings.FovOffsetDeg), 35.f, 110.f));
    }
    Super::CalcCamera(DeltaTime, OutResult);
    if (!bPhoto && !bInspect) OutResult.AspectRatioAxisConstraint = AspectRatio_MaintainYFOV;
}

void ATourDriver::UpdateChaseCamera(APlayerController* PC, float Dt, bool Live, double Kerb, const TourDrive::FProjection& Road)
{
    const auto Down = [PC, Live](FKey Key) { return Live && PC->IsInputKeyDown(Key) ? 1.f : 0.f; };
    const auto Axis = [PC, Live](FKey Key) { return Live ? PC->GetInputAnalogKeyState(Key) : 0.f; };

    FTourLookInput Look;
    if (Live && !bInspect)
    {
        using EGlance = FTourLookInput::EGlance;
        if (Down(EKeys::C) || Down(EKeys::Gamepad_RightThumbstick)) Look.Glance = EGlance::Rear;
        else if (Down(EKeys::Q)) Look.Glance = EGlance::Left;
        else if (Down(EKeys::E)) Look.Glance = EGlance::Right;
        Look.Stick = FVector2D(Axis(EKeys::Gamepad_RightX), Axis(EKeys::Gamepad_RightY));
    }
    const bool CanOrbit = !bInspect && (Live || IsInteractiveAutoDrive());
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
    const int32 FocusEdge = bWatchingSelf ? Road.Edge : Route.Project(FVector2D(FocusPos)).Edge;
    Chase.Update(Dt, FocusVel, FocusYaw, FocusYawRateDeg, FocusKerb, Look);
    if (CanOrbit && !bStraight && Chase.IsOrbiting())
        TourModeCameraInternal::ClearFence(Chase, Route, FocusEdge, FVector2D(FocusPos), FocusYaw);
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
