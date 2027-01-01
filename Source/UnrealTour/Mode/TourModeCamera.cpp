#include "../TourMode.h"
#include "../Menu/TourMenuStage.h"
#include "../Rendering/TourCameraOptics.h"
#include "../Rendering/TourVramBudget.h"
#include "../Rendering/TourLookDev.h"
#include "../Rendering/TourWeatherSubsystem.h"
#include "../Track/CircuitLayout.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "CollisionQueryParams.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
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

    bool IsStabilityOrFrozenSession()
    {
        const TCHAR* CmdLine = FCommandLine::Get();
        return CmdLine && (FParse::Param(CmdLine, TEXT("TourStability")) || FParse::Param(CmdLine, TEXT("TourSequence")));
    }

    TourCameraOptics::ECameraOpticalMode MapTvShotToOpticalMode(ETourTvShotType ShotType)
    {
        switch (ShotType)
        {
        case ETourTvShotType::FrontApproach: return TourCameraOptics::ECameraOpticalMode::TvFrontApproach;
        case ETourTvShotType::ApexPan:       return TourCameraOptics::ECameraOpticalMode::TvApexPan;
        case ETourTvShotType::RearReceding:  return TourCameraOptics::ECameraOpticalMode::TvRearReceding;
        case ETourTvShotType::ElevatedSweep: return TourCameraOptics::ECameraOpticalMode::TvElevatedSweep;
        case ETourTvShotType::LowKerb:       return TourCameraOptics::ECameraOpticalMode::TvLowKerb;
        default:                             return TourCameraOptics::ECameraOpticalMode::TvApexPan;
        }
    }

    TourCameraOptics::ECameraOpticalMode MapChaseViewToOpticalMode(FTourChaseCamera::EView View)
    {
        switch (View)
        {
        case FTourChaseCamera::EView::Far:     return TourCameraOptics::ECameraOpticalMode::ChaseFar;
        case FTourChaseCamera::EView::Hood:    return TourCameraOptics::ECameraOpticalMode::Hood;
        case FTourChaseCamera::EView::Roof:    return TourCameraOptics::ECameraOpticalMode::Roof;
        case FTourChaseCamera::EView::Onboard: return TourCameraOptics::ECameraOpticalMode::Onboard;
        case FTourChaseCamera::EView::Bumper:  return TourCameraOptics::ECameraOpticalMode::Bumper;
        case FTourChaseCamera::EView::Close:
        default:                               return TourCameraOptics::ECameraOpticalMode::ChaseClose;
        }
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
    FVector CircuitLocation = FVector::ZeroVector;
    FRotator CircuitRotation = FRotator::ZeroRotator;
    float CircuitFov = 48.f;
    if (bTrackShowcase)
    {
        MenuStage->SetCircuitAspectRatio(Aspect);
        MenuStage->GetCircuitCameraView(Aspect, CircuitLocation, CircuitRotation, CircuitFov);
    }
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
    if (bShowcaseChanged || bOverviewAtmosChanged || (bHighAltitudeOverview && bCircuitViewCut))
    {
        MenuTrackOverviewAtmosphereState = bHighAltitudeOverview;
        FTourLookDev::SetCircuitShowcaseAtmosphere(
            GetWorld(), bTrackShowcase, bHighAltitudeOverview,
            bTrackShowcase ? static_cast<float>(CircuitLocation.Z) : -1.0f);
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
        Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
        Camera->SetAutoCalculateOrthoPlanes(true);
        Camera->SetUpdateOrthoPlanes(true);
        Camera->SetWorldLocationAndRotation(CircuitLocation, CircuitRotation);
        Camera->SetFieldOfView(CircuitFov);
        if (UWorld* World = GetWorld())
        {
            if (UTourWeatherSubsystem* WxSub = World->GetSubsystem<UTourWeatherSubsystem>())
            {
                WxSub->NotifyCameraFrame(
                    CircuitLocation, CircuitFov, bShowcaseChanged || bCircuitViewCut,
                    /*bInShowroom=*/false, /*bInCircuitShowcase=*/true, bHighAltitudeOverview,
                    /*bIsHoodView=*/false, /*bIsTvBroadcast=*/false, /*bTvNearLowRig=*/false);
            }
        }
        return;
    }
    const FTransform& Hero = MenuStage->GetShowroomView();
    Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
    Camera->SetWorldLocationAndRotation(Hero.GetLocation(), Hero.GetRotation());
    const float ShowroomFov = 2.f * FMath::RadiansToDegrees(FMath::Atan(.303f * FMath::Max(1.f, Aspect / 1.778f)));
    Camera->SetFieldOfView(ShowroomFov);
    Camera->PostProcessSettings.DepthOfFieldFocalDistance = MenuStage->GetShowroomFocalDistance();
    if (UWorld* World = GetWorld())
    {
        if (UTourWeatherSubsystem* WxSub = World->GetSubsystem<UTourWeatherSubsystem>())
        {
            WxSub->NotifyCameraFrame(
                Hero.GetLocation(), ShowroomFov, bShowcaseChanged,
                /*bInShowroom=*/true, /*bInCircuitShowcase=*/false, /*bTopDownShowcase=*/false,
                /*bIsHoodView=*/false, /*bIsTvBroadcast=*/false, /*bTvNearLowRig=*/false);
        }
    }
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
    if (!bPhoto && !bInspect && IsTvBroadcastCameraActive())
    {
        FTourTvDirectorOutput TvOut = TvDirector.GetLastOutput();
        bool bFreshFallbackUpdate = false;
        if (!TvOut.bValid)
        {
            const ATourDriver* Focus = GetFocusedCar();
            const FVector FocusPos = Focus->GetActorLocation();
            const FVector FocusVel = Focus->Chassis ? (Focus->Chassis->GetPhysicsLinearVelocity() * .01) : FVector::ZeroVector;
            const TourDrive::FProjection FocusRoad = Route.Project3D(FocusPos, Focus->LastRoadEdge);
            FTourTvDirectorInput TvIn;
            TvIn.Dt = (DeltaTime > 0.f && FMath::IsFinite(DeltaTime)) ? double(DeltaTime) : (1.0 / 60.0);
            TvIn.Focus.CarIndex = FocusCarIndex;
            TvIn.Focus.WorldPosCm = FocusPos;
            TvIn.Focus.WorldVelMps = FocusVel;
            TvIn.Focus.WorldForward = Focus->GetActorForwardVector();
            TvIn.Focus.StationM = FocusRoad.Along * 0.01;
            TvIn.Focus.SpeedMps = FocusVel.Size2D();
            TvIn.Focus.RoofHeightM = FTourChaseCamera::FVehicleRig::ForVehicle(Focus->Vehicle().Model).MaxTopGroundZCm() * 0.01;
            TvIn.Focus.RacecraftState = Focus->CurrentRacecraftState;
            TvIn.bStandingStartHold = IsStartHoldActive();
            TvOut = TvDirector.Update(TvIn);
            bFreshFallbackUpdate = true;
        }
        if (TvOut.bValid)
        {
            if (TvOut.bCameraCutThisFrame)
            {
                if (bFreshFallbackUpdate)
                {
                    ++TvCameraCutId;
                }
                if (APlayerController* PC = Cast<APlayerController>(GetController()))
                {
                    if (PC->PlayerCameraManager)
                    {
                        PC->PlayerCameraManager->SetGameCameraCutThisFrame();
                    }
                }
            }
            Camera->SetWorldLocationAndRotation(TvOut.CamWorldPosCm, TvOut.CamWorldRot);
            const float TvFov = FMath::Clamp(TvOut.HorizontalFovDeg, 24.f, 60.f);
            Camera->SetFieldOfView(TvFov);
            const ATourDriver* Focus = GetFocusedCar();
            const float FocusDistCm = Focus ? float(FVector::Dist(TvOut.CamWorldPosCm, Focus->GetActorLocation())) : 0.f;
            const float FocusSpeedMps = Focus ? FMath::Max(0.f, float(Focus->Speed) * (1.f / 3.6f)) : 0.f;
            const bool bFrozen = bPauseWorldActive || TourModeCameraInternal::IsStabilityOrFrozenSession() || (DeltaTime <= 0.f);
            const TourLookDev::FTourAtmosphereRecipe& ActiveRecipe =
                CameraAtmosphereRecipeCache.Resolve(ActiveTrackId(), ActiveAtmosphere, Settings.bClouds);
            UWorld* TvWorld = GetWorld();
            UTourWeatherSubsystem* TvWxSub = TvWorld ? TvWorld->GetSubsystem<UTourWeatherSubsystem>() : nullptr;
            const float TvBaseBloom = TvWxSub
                ? TvWxSub->ResolveLiveOnTrackBloomIntensity(ActiveRecipe.OnTrackBloomIntensity)
                : ActiveRecipe.OnTrackBloomIntensity;
            const int32 ActiveFgMult = FTourLookDev::GetActiveUpscalingState().FrameGenMultiplier;
            const TourCameraOptics::FCameraOpticalProfile TvProfile = TourCameraOptics::ResolveCameraOpticalProfile(
                TourModeCameraInternal::MapTvShotToOpticalMode(TvOut.ActiveShotType),
                TvFov,
                FocusDistCm,
                FocusSpeedMps,
                bFrozen,
                Settings.Quality,
                ActiveFgMult,
                TourVramBudget::DoesActiveTierAllowTelephotoDof());
            FTourLookDev::ApplyCameraOpticalProfile(Camera->PostProcessSettings, TvProfile, TvBaseBloom);
            if (TvWxSub)
            {
                const double DistToFocusCm = double(FocusDistCm > 0.f ? FocusDistCm : 1e9f);
                const bool bNearLowRig = (TvOut.ActiveShotType == ETourTvShotType::LowKerb
                    || TvOut.ActiveShotType == ETourTvShotType::RearReceding)
                    && (DistToFocusCm <= double(TourWeather::Constants::TvNearLowMaxDistCm));
                TvWxSub->NotifyCameraFrame(
                    TvOut.CamWorldPosCm, TvFov, TvOut.bCameraCutThisFrame,
                    /*bInShowroom=*/false, /*bInCircuitShowcase=*/false, /*bTopDownShowcase=*/false,
                    /*bIsHoodView=*/false, /*bIsTvBroadcast=*/true, bNearLowRig);
            }
        }
        Super::CalcCamera(DeltaTime, OutResult);
        OutResult.AspectRatioAxisConstraint = AspectRatio_MaintainYFOV;
        return;
    }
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
        if (Route.Survey.IsValid())
        {
            const double FocusStationM = Focus->Lap.Previous * 0.01;
            const double TrackLenM = Route.Survey->LengthCm * 0.01;
            if (Route.Survey->Crossover.bActive)
            {
                FTourChaseCamera::ClampBridgeSoffitCeiling(Route.Survey->Crossover, FocusStationM, CamWorldPos);
            }
            for (const TourCircuit::FOverheadStructureZone& Zone : Route.Survey->OverheadStructures)
            {
                FTourChaseCamera::ClampOverheadStructureCeiling(Zone, FocusStationM, CamWorldPos, TrackLenM);
            }
        }
        Camera->SetWorldLocationAndRotation(CamWorldPos, Heading + Chase.Aim);
        const float ChaseFov = FMath::Clamp(float(Chase.Fov), 35.f, 110.f);
        Camera->SetFieldOfView(ChaseFov);
        const float FocusDistCm = float(FVector::Dist(CamWorldPos, Focus->GetActorLocation()));
        const float FocusSpeedMps = FMath::Max(0.f, float(Focus->Speed) * (1.f / 3.6f));
        const bool bFrozen = bPauseWorldActive || TourModeCameraInternal::IsStabilityOrFrozenSession() || (DeltaTime <= 0.f);
        const TourLookDev::FTourAtmosphereRecipe& ActiveRecipe =
            CameraAtmosphereRecipeCache.Resolve(ActiveTrackId(), ActiveAtmosphere, Settings.bClouds);
        UWorld* ChaseWorld = GetWorld();
        UTourWeatherSubsystem* ChaseWxSub = ChaseWorld ? ChaseWorld->GetSubsystem<UTourWeatherSubsystem>() : nullptr;
        const float ChaseBaseBloom = ChaseWxSub
            ? ChaseWxSub->ResolveLiveOnTrackBloomIntensity(ActiveRecipe.OnTrackBloomIntensity)
            : ActiveRecipe.OnTrackBloomIntensity;
        const int32 ActiveFgMult = FTourLookDev::GetActiveUpscalingState().FrameGenMultiplier;
        const TourCameraOptics::FCameraOpticalProfile ChaseProfile = TourCameraOptics::ResolveCameraOpticalProfile(
            TourModeCameraInternal::MapChaseViewToOpticalMode(Chase.View),
            ChaseFov,
            FocusDistCm,
            FocusSpeedMps,
            bFrozen,
            Settings.Quality,
            ActiveFgMult);
        FTourLookDev::ApplyCameraOpticalProfile(Camera->PostProcessSettings, ChaseProfile, ChaseBaseBloom);
        if (ChaseWxSub)
        {
            const bool bIsOnboard = (Chase.View == FTourChaseCamera::EView::Onboard);
            const bool bMountedLensView = (Chase.View == FTourChaseCamera::EView::Hood
                || Chase.View == FTourChaseCamera::EView::Roof
                || Chase.View == FTourChaseCamera::EView::Bumper
                || bIsOnboard);
            ChaseWxSub->NotifyCameraFrame(
                CamWorldPos, ChaseFov, Chase.bGlanceCut,
                /*bInShowroom=*/false, /*bInCircuitShowcase=*/false, /*bTopDownShowcase=*/false,
                /*bIsHoodView=*/bMountedLensView,
                /*bIsTvBroadcast=*/false, /*bTvNearLowRig=*/false,
                /*bIsOnboardView=*/bIsOnboard);
        }
    }
    else
    {
        const TourCameraOptics::FCameraOpticalProfile FrozenProfile = TourCameraOptics::ResolveCameraOpticalProfile(
            TourCameraOptics::ECameraOpticalMode::FrozenCapture,
            Camera ? Camera->FieldOfView : 60.f,
            0.f, 0.f, true, Settings.Quality);
        FTourLookDev::ApplyCameraOpticalProfile(Camera->PostProcessSettings, FrozenProfile);
    }
    Super::CalcCamera(DeltaTime, OutResult);
    if (!bPhoto && !bInspect) OutResult.AspectRatioAxisConstraint = AspectRatio_MaintainYFOV;
}

FString ATourDriver::GetTvCameraHudLabel() const
{
    if (!IsTvBroadcastCameraActive()) return FString();
    return FTourTvDirector::FormatHudBadgeLabel(
        TvDirector.GetActiveHudZoneLabel(),
        TvDirector.IsAutoBattleEnabled(),
        TvDirector.IsManualOverrideHoldActive());
}

void ATourDriver::SetTvAutoBattleEnabled(bool bEnabled)
{
    if (!IsSpectatorSession() || !TvDirector.IsConfigured()) return;
    TvDirector.SetAutoBattleEnabled(bEnabled);
    UE_LOG(LogTemp, Display, TEXT("TOUR TV DIRECTOR autoBattle=%d focus=%d"),
        TvDirector.IsAutoBattleEnabled() ? 1 : 0, FocusCarIndex);
}

void ATourDriver::ToggleTvAutoBattle()
{
    SetTvAutoBattleEnabled(!TvDirector.IsAutoBattleEnabled());
}

void ATourDriver::SetTvBroadcastCameraActive(bool bActive)
{
    const bool bAllowed = bActive && IsSpectatorSession() && TvDirector.IsConfigured();
    if (bTvBroadcastCamera == bAllowed) return;
    bTvBroadcastCamera = bAllowed;
    bPendingTvForceCutNextRig = false;
    TvLosCheckAccumS = 0.0;
    bTvLastLosOccluded = false;
    if (bTvBroadcastCamera)
    {
        TvDirector.OnFocusCarChanged();
        TvAudioCutEnvelopeTimerS = 0.025;
        ++TvCameraCutId;
    }
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (PC->PlayerCameraManager)
        {
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        }
    }
}

void ATourDriver::CycleSpectateCameraView()
{
    if (!IsSpectatorSession())
    {
        Chase.CycleView();
        return;
    }
    // Spectate view cycle: TV Broadcast -> Close -> Far -> Hood -> Roof -> Onboard -> Bumper -> TV Broadcast.
    if (bTvBroadcastCamera)
    {
        Chase.View = FTourChaseCamera::EView::Close;
        Chase.Reset();
        SetTvBroadcastCameraActive(false);
    }
    else if (Chase.View == FTourChaseCamera::EView::Bumper)
    {
        Chase.View = FTourChaseCamera::EView::Close;
        SetTvBroadcastCameraActive(true);
    }
    else
    {
        Chase.CycleView();
    }
}

void ATourDriver::ForceNextTvCameraRig()
{
    if (IsTvBroadcastCameraActive())
    {
        bPendingTvForceCutNextRig = true;
    }
}

bool ATourDriver::CheckTvCameraLineOfSight(const FVector& CamPosCm, const FVector& TargetRoofCm) const
{
    UWorld* World = GetWorld();
    if (!World) return true;

    FCollisionQueryParams QueryParams(SCENE_QUERY_STAT(TourTvDirectorLos), /*bTraceComplex=*/false);
    QueryParams.AddIgnoredActor(this);
    if (IsValid(Body)) QueryParams.AddIgnoredActor(Body.Get());
    for (const TObjectPtr<ATourDriver>& CarPtr : RaceCars)
    {
        if (const ATourDriver* Car = CarPtr.Get())
        {
            QueryParams.AddIgnoredActor(Car);
            if (IsValid(Car->Body)) QueryParams.AddIgnoredActor(Car->Body.Get());
        }
    }
    if (IsValid(Circuit))
    {
        for (const TObjectPtr<UPrimitiveComponent>& PropComp : Circuit->GetKnockableProps())
        {
            if (IsValid(PropComp))
            {
                QueryParams.AddIgnoredComponent(PropComp.Get());
            }
        }
    }

    FHitResult Hit;
    const bool bBlocked = World->SweepSingleByChannel(
        Hit,
        CamPosCm,
        TargetRoofCm,
        FQuat::Identity,
        ECC_Visibility,
        FCollisionShape::MakeSphere(18.0f),
        QueryParams);
    return !bBlocked;
}

void ATourDriver::UpdateChaseCamera(APlayerController* PC, float Dt, bool Live, double Kerb, const TourDrive::FProjection& Road)
{
    if (TvAudioCutEnvelopeTimerS > 0.0 && Dt > 0.f && FMath::IsFinite(Dt))
    {
        TvAudioCutEnvelopeTimerS = FMath::Max(0.0, TvAudioCutEnvelopeTimerS - double(Dt));
    }

    if (IsTvBroadcastCameraActive())
    {
        LastKerb = Kerb;

        // Gather zero-allocation inline snapshots for all active cars so Auto-Battle Director
        // can evaluate BattleHeatScore across every pair before composing the camera frame.
        TArray<FTourTvCarSnapshot, TInlineAllocator<16>> AllCarSnaps;
        const bool bHasSurvey = Route.Survey.IsValid() && Route.Survey->LengthCm > 100.0;
        const int32 NumCars = RaceCars.Num();
        AllCarSnaps.Reserve(FMath::Max(1, NumCars));

        auto BuildCarSnap = [&](int32 CarIdx, const ATourDriver* Car) -> FTourTvCarSnapshot
        {
            FTourTvCarSnapshot Snap;
            Snap.CarIndex = CarIdx;
            if (!IsValid(Car)) return Snap;
            const FVector Pos = Car->GetActorLocation();
            const FVector Vel = Car->Chassis ? (Car->Chassis->GetPhysicsLinearVelocity() * .01) : FVector::ZeroVector;
            Snap.WorldPosCm = Pos;
            Snap.WorldVelMps = Vel;
            Snap.WorldForward = Car->GetActorForwardVector();
            if (CarTrackStates.IsValidIndex(CarIdx))
            {
                Snap.StationM = CarTrackStates[CarIdx].StationM;
                Snap.LateralM = CarTrackStates[CarIdx].LateralM;
            }
            else
            {
                const TourDrive::FProjection Proj = (Car == this) ? Road : Route.Project3D(Pos, Car->LastRoadEdge);
                const FVector2D Right2D(-Proj.Tangent.Y, Proj.Tangent.X);
                Snap.StationM = Proj.Along * 0.01;
                Snap.LateralM = FVector2D::DotProduct(FVector2D(Pos.X, Pos.Y) - Proj.Point, Right2D) * 0.01;
            }
            Snap.SpeedMps = Vel.Size2D();
            Snap.RoofHeightM = FTourChaseCamera::FVehicleRig::ForVehicle(Car->Vehicle().Model).MaxTopGroundZCm() * 0.01;
            Snap.RacecraftState = Car->CurrentRacecraftState;
            Snap.Rank = GetCarRank(CarIdx);
            Snap.bRecovering = Car->bRecovering;
            Snap.bRetiredOrFinished = Car->HasCarFinishedRace();
            if (bHasSurvey)
            {
                const int32 SIdx = Route.Survey->SampleIndex(Snap.StationM * 100.0);
                const double HalfW = Route.Survey->Width(SIdx) * 0.01;
                Snap.bOffTrack = Car->bWrongWay || (FMath::Abs(Snap.LateralM) > HalfW + 1.5);
            }
            else
            {
                Snap.bOffTrack = Car->bWrongWay;
            }
            return Snap;
        };

        if (NumCars > 0)
        {
            for (int32 I = 0; I < NumCars; ++I)
            {
                const ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car) || !Car->Chassis) continue;
                AllCarSnaps.Add(BuildCarSnap(I, Car));
            }
        }
        else
        {
            AllCarSnaps.Add(BuildCarSnap(0, this));
        }

        // Wave 2 Auto-Battle Director: evaluate all active pairs; switch focus car on clean cut
        // (respecting dwell lock, +25% challenger hysteresis, and 12s manual override cooldown).
        if (AllCarSnaps.Num() > 1)
        {
            const FTourTvAutoBattleDecision BattleDec = TvDirector.EvaluateAutoBattle(
                double(Dt), FocusCarIndex, AllCarSnaps, IsStartHoldActive());
            if (BattleDec.bShouldSwitchFocusCar
                && RaceCars.IsValidIndex(BattleDec.RecommendedFocusCarIndex)
                && BattleDec.RecommendedFocusCarIndex != FocusCarIndex)
            {
                SetFocusCar(BattleDec.RecommendedFocusCarIndex, /*bManualOverride=*/false);
            }
        }

        const ATourDriver* FocusCar = GetFocusedCar();
        const FVector FocusPos = FocusCar->GetActorLocation();

        FTourTvDirectorInput TvIn;
        TvIn.Dt = double(Dt);
        TvIn.bStandingStartHold = IsStartHoldActive();
        TvIn.bForceCutNextRig = bPendingTvForceCutNextRig;
        bPendingTvForceCutNextRig = false;

        bool bFoundFocusSnap = false;
        for (const FTourTvCarSnapshot& Snap : AllCarSnaps)
        {
            if (Snap.CarIndex == FocusCarIndex)
            {
                TvIn.Focus = Snap;
                bFoundFocusSnap = true;
            }
            else
            {
                TvIn.Rivals.Add(Snap);
            }
        }
        if (!bFoundFocusSnap)
        {
            TvIn.Focus = BuildCarSnap(FocusCarIndex, FocusCar);
        }

        // Layer-2 12-15 Hz ECC_Visibility 18 cm sphere sweep (every 70 ms) ignoring race cars & knockable props.
        const FTourTvDirectorOutput& PrevOut = TvDirector.GetLastOutput();
        if (PrevOut.bValid)
        {
            TvLosCheckAccumS += double(FMath::Max(0.f, Dt));
            if (TvLosCheckAccumS >= 0.070)
            {
                TvLosCheckAccumS = 0.0;
                const FVector TargetRoofCm = FocusPos + FVector(0.0, 0.0, 115.0);
                bTvLastLosOccluded = !CheckTvCameraLineOfSight(PrevOut.CamWorldPosCm, TargetRoofCm);
            }
        }
        else
        {
            TvLosCheckAccumS = 0.0;
            bTvLastLosOccluded = false;
        }
        TvIn.bCurrentRigOccluded = bTvLastLosOccluded;
        TvIn.LosPrecheck.UserData = const_cast<ATourDriver*>(this);
        TvIn.LosPrecheck.Fn = [](void* UserData, const FVector& CamPosCm, const FVector& TargetPosCm) -> bool
        {
            const ATourDriver* Self = static_cast<const ATourDriver*>(UserData);
            return Self ? Self->CheckTvCameraLineOfSight(CamPosCm, TargetPosCm) : true;
        };

        const FTourTvDirectorOutput TvOut = TvDirector.Update(TvIn);
        if (TvOut.bValid && TvOut.bCameraCutThisFrame)
        {
            TvLosCheckAccumS = 0.0;
            bTvLastLosOccluded = false;
            TvAudioCutEnvelopeTimerS = 0.025;
            ++TvCameraCutId;
            if (PC && PC->PlayerCameraManager)
            {
                PC->PlayerCameraManager->SetGameCameraCutThisFrame();
            }
        }
        if (ReplayTvDirectorHook && TvOut.bValid)
        {
            ReplayTvDirectorHook->OnTvDirectorSnapshot(TvDirector.GetTvDirectorSnapshot());
        }
        return;
    }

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
