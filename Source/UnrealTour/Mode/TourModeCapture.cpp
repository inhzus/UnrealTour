#include "TourVideoPipeCapture.h"
#include "../TourMode.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Menu/TourLocalization.h"
#include "../Rendering/TourExhaustBackfire.h"
#include "../Track/CircuitLayout.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"
#include "Widgets/SWindow.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "../TourGroundCheck.h"
#endif

namespace
{
    TUniquePtr<TourCapture::FAsyncVideoPipeCapturer> GOfflineVideoPipeCapturer;
    int32 GOfflineCaptureMaxFrames = 0;
}

bool ATourDriver::TickCaptureAndPhotoHooks(APlayerController* PC, float Dt,
    bool& bOutReference, bool& bOutKerbGrassPhotos, bool& bOutCircuitPhotos)
{
    bool bGridShotActive = false;
#if WITH_DEV_AUTOMATION_TESTS
    FString PhysicsDebugShotPath;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourPhysicsDebugShot="), PhysicsDebugShotPath, false) && !PhysicsDebugShotPath.IsEmpty())
    {
        static int32 PhysDebugShotStage = 0;
        static double PhysDebugShotAt = 0.0;
        if (!PhysicsDebugState.bOpen)
        {
            PhysicsDebugState.bOpen = true;
            PhysicsDebugState.bCompact = FParse::Param(FCommandLine::Get(), TEXT("TourPhysicsDebugCompact"));
        }
        const bool bWaitBrake = FParse::Param(FCommandLine::Get(), TEXT("TourPhysicsDebugShotWaitBrake"));
        const double LatG = Instruments.bHudAccelInit ? FMath::Abs(Instruments.HudLatG) : FMath::Abs(Instruments.LateralG);
        const bool bCornerReady = !bWaitBrake && Time >= 10.5 && Speed >= 130.0 && LatG >= 0.70;
        const bool bBrakeReady = bWaitBrake && Time >= 10.0 && BrakeInput >= 0.30f
            && (bGT3 || Powertrain.AeroBrakeDeploy >= 0.30);
        const bool bTimeoutFallback = Time >= (bWaitBrake ? 24.0 : 18.0);
        if (PhysDebugShotStage == 0 && (bCornerReady || bBrakeReady || bTimeoutFallback))
        {
            TourPhysicsDebug::UpdateOverlayState(PhysicsDebugState, 0.0, *this, /*bForceRefresh=*/true);
            const FString FullPath = FPaths::IsRelative(PhysicsDebugShotPath)
                ? (FPaths::ProjectDir() / PhysicsDebugShotPath)
                : PhysicsDebugShotPath;
            IFileManager::Get().MakeDirectory(*FPaths::GetPath(FullPath), true);
            FScreenshotRequest::RequestScreenshot(FullPath, true, false);
            const auto& Snap = PhysicsDebugState.Snapshot;
            UE_LOG(LogTemp, Display,
                TEXT("TOUR PHYSICS DEBUG SHOT %s car=%s time=%.2f kph=%.1f latG=%.2f downN=%.0f pwrKW=%.1f ffbNm=%.2f airBrk=%.0f%% regenNm=%.0f"),
                *FullPath, Vehicle().Id, Time, Snap.SpeedKph, Snap.AyG, Snap.DownforceTotalN,
                Snap.PowerKW, Snap.FfbRimTorqueNm, Snap.AirbrakeDeployPct, Snap.EvRegenTorqueNm);
            PhysDebugShotStage = 1;
            PhysDebugShotAt = Time;
        }
        else if (PhysDebugShotStage == 1 && (Time - PhysDebugShotAt) >= 0.6)
        {
            FPlatformMisc::RequestExit(false);
            return true;
        }
    }

    FString GantryShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourGantryShot="), GantryShotDir, false) && !GantryShotDir.IsEmpty())
    {
        static int32 GantryStage = 0;
        const FString OutDir = FPaths::IsRelative(GantryShotDir) ? (FPaths::ProjectDir() / GantryShotDir) : GantryShotDir;
        const TourTrackRegistry::ETourCircuitId CurTrackId = ActiveTrackId();
        const FString TrackSlug = TourTrackRegistry::NormalizeId(TourTrackRegistry::ById(CurTrackId).ShortName);

        auto CaptureGantryShot = [&](const FString& FileName)
        {
            IFileManager::Get().MakeDirectory(*OutDir, true);
            const FString FullPath = OutDir / FileName;
            FScreenshotRequest::RequestScreenshot(FullPath, true, false);
            const TourStartGantry::FStartGantryLightState GState =
                IsValid(Circuit) ? Circuit->GetStartLightsState() : TourStartGantry::FStartGantryLightState{};
            UE_LOG(LogTemp, Display,
                TEXT("TOUR GANTRY SHOT %s track=%s elapsed=%.2f raceElapsed=%.2f seqPhase=%d seqRed=%d gantryRed=%d gantryGreen=%d updates=%d"),
                *FullPath,
                *TourTrackRegistry::ById(CurTrackId).TrackId.ToString(),
                StartSequence.ElapsedS, StartSequence.RaceElapsedS,
                int32(StartSequence.Phase), StartSequence.LitRedLights,
                GState.LitRedPods, GState.bGreenLit ? 1 : 0,
                IsValid(Circuit) ? Circuit->GetStartLightUpdateCount() : -1);
        };

        const double SeqT = StartSequence.ElapsedS;
        if (CurTrackId == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
        {
            if (GantryStage == 0 && SeqT >= 2.0)
            {
                CaptureGantryShot(TEXT("01-silverstone-grid-off.png"));
                GantryStage = 1;
            }
            else if (GantryStage == 1 && SeqT >= 7.4)
            {
                CaptureGantryShot(TEXT("02-silverstone-red3.png"));
                GantryStage = 2;
            }
            else if (GantryStage == 2 && SeqT >= 9.4)
            {
                CaptureGantryShot(TEXT("03-silverstone-red5.png"));
                GantryStage = 3;
            }
            else if (GantryStage == 3 && SeqT >= 10.4)
            {
                CaptureGantryShot(TEXT("04-silverstone-green-go.png"));
                GantryStage = 4;
            }
            else if (GantryStage == 4 && SeqT >= 11.0)
            {
                FPlatformMisc::RequestExit(false);
            }
        }
        else
        {
            const FString Prefix = (CurTrackId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
                ? FString(TEXT("spa"))
                : ((CurTrackId == TourTrackRegistry::ETourCircuitId::MonzaGP) ? FString(TEXT("monza")) : TrackSlug);
            if (GantryStage == 0 && SeqT >= 9.4)
            {
                CaptureGantryShot(FString::Printf(TEXT("05-%s-red5.png"), *Prefix));
                GantryStage = 1;
            }
            else if (GantryStage == 1 && SeqT >= 10.4)
            {
                CaptureGantryShot(FString::Printf(TEXT("06-%s-green-go.png"), *Prefix));
                GantryStage = 2;
            }
            else if (GantryStage == 2 && SeqT >= 11.0)
            {
                FPlatformMisc::RequestExit(false);
            }
        }
    }

    FString ExhaustShotPath;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourExhaustShot="), ExhaustShotPath, false) && !ExhaustShotPath.IsEmpty())
    {
        // Deterministic offscreen 1080p visual proof for FIA GT3 exhaust backfire alignment,
        // blue-white -> amber thermal optics, diffuser/tarmac bounce, and Dusk vs Noon contrast.
        static int32 ExhaustStage = 0;
        static double ExhaustStageStart = 0.0;
        const FString FullPath = FPaths::IsRelative(ExhaustShotPath)
            ? (FPaths::ProjectDir() / ExhaustShotPath) : ExhaustShotPath;

        // Allow normal physics & wheel posing to run during the first 0.75 s so all 4 tires
        // settle 100% flush onto the asphalt at exact FIA ride height before freezing.
        if (Time < 0.75)
        {
            ExhaustStageStart = Time;
            return false;
        }

        if (Chassis)
        {
            Chassis->SetEnableGravity(false);
            Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
            Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        }
        if (Body)
        {
            // Keep brake lights at crisp low DRL so exhaust flash optics & tarmac bounce read cleanly.
            Body->SetBrakeIntensity(0.0f);
        }

        const FVector CarPos = GetActorLocation();
        const FVector CarFwd = GetActorForwardVector();
        const FVector CarRight = GetActorRightVector();
        const ETourVehicleId CarModel = Vehicle().Model;

        // Tailored broadcast framing per car to inspect exact real pipe-tip locations + sky/track context.
        FVector CamOffsetLocal(-525.0, 58.0, 96.0);
        FVector LookOffsetLocal(-155.0, 0.0, 8.0);
        float CamFov = 42.0f;
        if (CarModel == ETourVehicleId::Porsche992Gt3R)
        {
            CamOffsetLocal = FVector(-495.0, -52.0, 74.0);
            LookOffsetLocal = FVector(-185.0, 0.0, -10.0);
            CamFov = 40.0f;
        }
        else if (CarModel == ETourVehicleId::MercedesAmgGt3Evo)
        {
            // Low right-rear 3/4 view highlighting the right rocker-sill side-exit pipe ahead of rear wheel.
            CamOffsetLocal = FVector(-290.0, 325.0, 54.0);
            LookOffsetLocal = FVector(-25.0, 62.0, -14.0);
            CamFov = 42.0f;
        }
        else if (CarModel == ETourVehicleId::BmwM4Gt3)
        {
            // Low right-side 3/4 view highlighting the iconic single right front-fender exhaust behind FR wheel.
            CamOffsetLocal = FVector(-185.0, 345.0, 52.0);
            LookOffsetLocal = FVector(78.0, 62.0, -16.0);
            CamFov = 42.0f;
        }
        else if (CarModel == ETourVehicleId::McLaren720SGt3)
        {
            // Rear-3/4 chase view showing both high top-angled twin rear pipes & upward supersonic lances.
            CamOffsetLocal = FVector(-460.0, 128.0, 114.0);
            LookOffsetLocal = FVector(-165.0, 0.0, 16.0);
            CamFov = 41.0f;
        }

        const FVector CamPos = CarPos + CarFwd * CamOffsetLocal.X + CarRight * CamOffsetLocal.Y + FVector(0., 0., CamOffsetLocal.Z);
        const FVector LookTarget = CarPos + CarFwd * LookOffsetLocal.X + CarRight * LookOffsetLocal.Y + FVector(0., 0., LookOffsetLocal.Z);
        bInspect = true;
        bOutCircuitPhotos = true;
        Camera->SetWorldLocationAndRotation(CamPos, (LookTarget - CamPos).Rotation());
        Camera->SetFieldOfView(CamFov);

        // Hold detonation right at 20 ms mid-flash peak (vivid blue-white core + amber-orange tail + warm tarmac bounce)
        // so shader compiles cleanly during warmup and TSR converges crisply before screenshot capture.
        if (Body)
        {
            if (UTourExhaustBackfireComponent* Bf = Body->GetExhaustBackfireComponent())
            {
                const FVector CamLocal = Body->GetActorTransform().InverseTransformPosition(CamPos);
                Bf->AdvanceFrozenEvaluation(0.020f, TourExhaustBackfire::ETriggerKind::DownshiftAutoBlip, 1.05f, &CamLocal);
            }
        }

        const double Elapsed = Time - ExhaustStageStart;
        if (ExhaustStage == 0 && Elapsed >= 1.9)
        {
            IFileManager::Get().MakeDirectory(*FPaths::GetPath(FullPath), true);
            FScreenshotRequest::RequestScreenshot(FullPath, false, false);
            const UTourExhaustBackfireComponent* Bf = Body ? Body->GetExhaustBackfireComponent() : nullptr;
            const TourExhaustBackfire::FTourExhaustBackfireEval Ev = Bf ? Bf->GetLastEval() : TourExhaustBackfire::FTourExhaustBackfireEval{};
            UE_LOG(LogTemp, Display,
                TEXT("TOUR EXHAUST SHOT %s car=%s tod=%s weather=%s tips=%d coreRad=%.2f tailRad=%.2f bounceCd=%.2f len=%.2f"),
                *FullPath, Vehicle().Id,
                TourAtmosphere::ResolvedTimeOfDayId(ActiveAtmosphere.TimeOfDay),
                TourAtmosphere::WeatherId(ActiveAtmosphere.Weather),
                Bf ? Bf->GetSpec().TipCount : 0,
                Ev.CoreRadiance, Ev.TailRadiance, Ev.BounceLightCandelas, Ev.ActiveLengthNorm);
            ExhaustStage = 1;
            ExhaustStageStart = Time;
        }
        else if (ExhaustStage == 1 && Elapsed >= 0.7)
        {
            FPlatformMisc::RequestExit(false);
            return true;
        }
        return true;
    }

    FString TaillightAuditDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourTaillightAudit="), TaillightAuditDir, false) && !TaillightAuditDir.IsEmpty())
    {
        // Deterministic paired Brake=0 vs Brake=1 rear-view audit (Close + Distant >35 m tier)
        // for offscreen visual & pixel-RGB verification across all 3 vehicles (Item 236).
        static int32 AuditStage = 0;
        static double AuditStageStart = 0.0;
        const FString OutDir = FPaths::IsRelative(TaillightAuditDir)
            ? (FPaths::ProjectDir() / TaillightAuditDir) : TaillightAuditDir;
        const FString CarSlug = FString(Vehicle().Id).ToLower();

        // Keep car planted at Silverstone sunlit straight so all 4 shots share identical sun/exposure.
        if (Chassis)
        {
            Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
            Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        }

        const bool bDistantStage = (AuditStage >= 2);
        const bool bBrakingStage = (AuditStage == 1 || AuditStage == 3);
        if (Body)
        {
            Body->SetBrakeIntensity(bBrakingStage ? 1.0f : 0.0f);
        }

        const FVector CarPos = GetActorLocation();
        const FVector CarFwd = GetActorForwardVector();
        const FVector CarRight = GetActorRightVector();
        const double CamBackCm = bDistantStage ? 3800.0 : 460.0;
        const double CamRightCm = bDistantStage ? 160.0 : 40.0;
        const double CamUpCm = bDistantStage ? 210.0 : 48.0;
        const float CamFov = bDistantStage ? 11.5f : 38.0f;
        const FVector CamPos = CarPos - CarFwd * CamBackCm + CarRight * CamRightCm + FVector(0., 0., CamUpCm);
        const FVector LookTarget = CarPos - CarFwd * 120.0 + FVector(0., 0., 22.0);
        bInspect = true;
        bOutCircuitPhotos = true;
        Camera->SetWorldLocationAndRotation(CamPos, (LookTarget - CamPos).Rotation());
        Camera->SetFieldOfView(CamFov);

        const double Elapsed = Time - AuditStageStart;
        const double SettleSec = (AuditStage == 0) ? 1.8 : 1.1;
        if (AuditStage < 4 && Elapsed >= SettleSec)
        {
            static const TCHAR* StageNames[4] = {
                TEXT("close-brake0"), TEXT("close-brake1"),
                TEXT("distant28m-brake0"), TEXT("distant28m-brake1")
            };
            IFileManager::Get().MakeDirectory(*OutDir, true);
            const FString ShotPath = OutDir / FString::Printf(TEXT("%s-%s.png"), *CarSlug, StageNames[AuditStage]);
            FScreenshotRequest::RequestScreenshot(ShotPath, false, false);
            UE_LOG(LogTemp, Display,
                TEXT("TOUR TAILLIGHT AUDIT %s car=%s stage=%d brake=%.2f distCm=%.0f detailTier=%d"),
                *ShotPath, Vehicle().Id, AuditStage, Body ? Body->GetBrakeIntensity() : -1.f,
                CamBackCm, Body ? int32(Body->GetDetailTier()) : -1);
            ++AuditStage;
            AuditStageStart = Time;
        }
        else if (AuditStage >= 4 && Elapsed >= 0.6)
        {
            FPlatformMisc::RequestExit(false);
            return true;
        }
        return true;
    }

    FString GridShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourGridShot="), GridShotDir, false) && !GridShotDir.IsEmpty())
    {
        bGridShotActive = true;
        // Live GPU visual + telemetry verification of 8-car FIA grid box alignment
        // across initial spawn, R key reset, Y key reset, and Gamepad Y reset.
        static int32 GridStage = 0;
        static double StageStartTime = 0.0;
        static bool bGridFailed = false;
        const FString OutDir = FPaths::IsRelative(GridShotDir) ? (FPaths::ProjectDir() / GridShotDir) : GridShotDir;

        auto SetAerialGridCamera = [&](bool bCloseUp)
        {
            if (!Route.Survey.IsValid()) return;
            const auto& S = *Route.Survey;
            // Anchor camera above the starting grid straight in the track's own 3D frame
            // (works identically on flat Silverstone GP and 3D uphill Spa-Francorchamps).
            const double CamStationCm = bCloseUp ? -3100.0 : -8200.0;
            const double LookStationCm = bCloseUp ? -1600.0 : -3400.0;
            const double CamHeightCm = bCloseUp ? 1350.0 : 2800.0;
            const double CamLatCm = bCloseUp ? 120.0 : 0.0;
            const FVector CamPos = S.TransformAtStationCm(CamStationCm, CamLatCm, CamHeightCm).GetLocation();
            const FVector LookPos = S.TransformAtStationCm(LookStationCm, 0.0, 50.0).GetLocation();
            bInspect = true;
            bOutCircuitPhotos = true;
            Camera->SetWorldLocationAndRotation(CamPos, (LookPos - CamPos).Rotation());
            Camera->SetFieldOfView(bCloseUp ? 48.f : 52.f);
        };

        auto AuditGridCars = [&](const TCHAR* PhaseLabel) -> bool
        {
            if (!Route.Survey.IsValid()) return false;
            const auto& S = *Route.Survey;
            const int32 N = RaceCars.Num();
            TArray<FVector> Positions;
            double MinSepM = 1.e9;
            double MaxLatErrCm = 0.0;
            double MaxNoseErrCm = 0.0;
            double MaxSpeedKph = 0.0;
            bool bOk = (N >= 2);
            for (int32 I = 0; I < N; ++I)
            {
                ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car)) { bOk = false; continue; }
                const TourRace::FGridSlotSpec& Slot = Car->GetActiveGridSlot();
                const TourCircuit::FStartingGridBox Box = S.GetStartingGridBox(Slot.Identity.GridSlot);
                const FTransform BoxFrame = S.ComputeGridBoxFrontFrame(Slot.Identity.GridSlot, 0.45);
                const FVector Pos = Car->GetActorLocation();
                const FVector Fwd = Car->GetActorForwardVector();
                const double NoseCm = Car->Vehicle().ResolvedFrontNoseAheadCm();
                const FVector OrigLocal = BoxFrame.InverseTransformPosition(Pos);
                const FVector NoseLocal = BoxFrame.InverseTransformPosition(Pos + Fwd * NoseCm);
                const double VelKph = Car->Chassis ? Car->Chassis->GetPhysicsLinearVelocity().Size() * 0.036 : 0.0;
                const double LatErrCm = FMath::Abs(OrigLocal.Y);
                const double NoseErrCm = FMath::Abs(NoseLocal.X - (-Box.FrontClearanceCm));
                MaxLatErrCm = FMath::Max(MaxLatErrCm, LatErrCm);
                MaxNoseErrCm = FMath::Max(MaxNoseErrCm, NoseErrCm);
                MaxSpeedKph = FMath::Max(MaxSpeedKph, VelKph);
                for (const FVector& Prev : Positions)
                    MinSepM = FMath::Min(MinSepM, FVector::Dist2D(Prev, Pos) * 0.01);
                Positions.Add(Pos);
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR GRID AUDIT [%s] car=%d P%d veh=%s world=(%.1f,%.1f,%.1f) boxLatErr=%.2fcm noseX=%.2fcm(target=%.1fcm) vel=%.2fkph"),
                    PhaseLabel, I, Slot.Identity.GridSlot + 1, *Car->DriverIdentity.VehicleId,
                    Pos.X, Pos.Y, Pos.Z, LatErrCm, NoseLocal.X, -Box.FrontClearanceCm, VelKph);
                if (LatErrCm >= 5.0 || NoseLocal.X >= -0.5 * Box.LineThicknessCm || NoseErrCm >= 5.0 || VelKph > 1.0)
                    bOk = false;
            }
            if (MinSepM < 4.5) bOk = false;
            UE_LOG(LogTemp, Display,
                TEXT("TOUR GRID SUMMARY [%s] %s track=%s mode=%s cars=%d minSep=%.2fm maxLatErr=%.2fcm maxNoseErr=%.2fcm maxVel=%.2fkph startHold=%d"),
                PhaseLabel, bOk ? TEXT("PASS") : TEXT("FAIL"),
                *TourTrackRegistry::ById(ActiveTrackId()).TrackId.ToString(),
                *TourMenu::RaceModeId(ActiveRaceMode), N, MinSepM, MaxLatErrCm, MaxNoseErrCm, MaxSpeedKph,
                IsStartHoldActive() ? 1 : 0);
            if (!bOk) bGridFailed = true;
            return bOk;
        };

        auto ScatterCars = [&]()
        {
            for (int32 I = 0; I < RaceCars.Num(); ++I)
            {
                ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car) || !Car->Chassis) continue;
                const FVector Fwd = Car->GetActorForwardVector();
                const FVector Right = Car->GetActorRightVector();
                const FVector Shift = Fwd * (1400.0 + 300.0 * I) + Right * ((I % 2) ? -220.0 : 220.0);
                Car->SetActorLocation(Car->GetActorLocation() + Shift, false, nullptr, ETeleportType::TeleportPhysics);
                Car->Chassis->SetPhysicsLinearVelocity(Fwd * 1800.0 + Right * 150.0);
                Car->Chassis->SetPhysicsAngularVelocityInRadians(FVector(0.0, 0.0, 1.4));
            }
        };

        auto SendKey = [&](FKey Key, bool bDown)
        {
            if (!PC) return;
            const FInputDeviceId Dev = IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
            PC->InputKey(FInputKeyEventArgs(nullptr, Dev, Key,
                bDown ? IE_Pressed : IE_Released, bDown ? 1.f : 0.f,
                Key.IsGamepadKey(), FPlatformTime::Cycles64()));
        };

        const bool bUseCloseUp = (GridStage == 1);
        SetAerialGridCamera(bUseCloseUp);
        const double Elapsed = Time - StageStartTime;

        if (GridStage == 0 && Elapsed >= 1.2)
        {
            IFileManager::Get().MakeDirectory(*OutDir, true);
            AuditGridCars(TEXT("InitialSpawn"));
            FScreenshotRequest::RequestScreenshot(OutDir / TEXT("01-initial-overview.png"), false, false);
            GridStage = 1;
            StageStartTime = Time;
        }
        else if (GridStage == 1 && Elapsed >= 0.9)
        {
            FScreenshotRequest::RequestScreenshot(OutDir / TEXT("02-initial-closeup.png"), false, false);
            GridStage = 2;
            StageStartTime = Time;
        }
        else if (GridStage == 2 && Elapsed >= 0.6)
        {
            ScatterCars();
            GridStage = 3;
            StageStartTime = Time;
        }
        else if (GridStage == 3 && Elapsed >= 0.25)
        {
            SendKey(EKeys::R, true);
            GridStage = 4;
            StageStartTime = Time;
        }
        else if (GridStage == 4 && Elapsed >= 0.1)
        {
            SendKey(EKeys::R, false);
            GridStage = 5;
            StageStartTime = Time;
        }
        else if (GridStage == 5 && Elapsed >= 1.0)
        {
            AuditGridCars(TEXT("AfterKeyR"));
            FScreenshotRequest::RequestScreenshot(OutDir / TEXT("03-after-R-reset.png"), false, false);
            GridStage = 6;
            StageStartTime = Time;
        }
        else if (GridStage == 6 && Elapsed >= 0.6)
        {
            ScatterCars();
            GridStage = 7;
            StageStartTime = Time;
        }
        else if (GridStage == 7 && Elapsed >= 0.25)
        {
            SendKey(EKeys::Y, true);
            GridStage = 8;
            StageStartTime = Time;
        }
        else if (GridStage == 8 && Elapsed >= 0.1)
        {
            SendKey(EKeys::Y, false);
            GridStage = 9;
            StageStartTime = Time;
        }
        else if (GridStage == 9 && Elapsed >= 1.0)
        {
            AuditGridCars(TEXT("AfterKeyY"));
            FScreenshotRequest::RequestScreenshot(OutDir / TEXT("04-after-Y-reset.png"), false, false);
            GridStage = 10;
            StageStartTime = Time;
        }
        else if (GridStage == 10 && Elapsed >= 0.6)
        {
            ScatterCars();
            GridStage = 11;
            StageStartTime = Time;
        }
        else if (GridStage == 11 && Elapsed >= 0.25)
        {
            SendKey(EKeys::Gamepad_FaceButton_Top, true);
            GridStage = 12;
            StageStartTime = Time;
        }
        else if (GridStage == 12 && Elapsed >= 0.1)
        {
            SendKey(EKeys::Gamepad_FaceButton_Top, false);
            GridStage = 13;
            StageStartTime = Time;
        }
        else if (GridStage == 13 && Elapsed >= 1.0)
        {
            AuditGridCars(TEXT("AfterGamepadY"));
            GridStage = 14;
            StageStartTime = Time;
        }
        else if (GridStage == 14 && Elapsed >= 0.5)
        {
            FPlatformMisc::RequestExitWithStatus(false, bGridFailed ? 1 : 0);
            return true;
        }
    }

    FString PackShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourPackShotDir="), PackShotDir, false) && !PackShotDir.IsEmpty())
    {
        // Multi-timestamp chase-camera pack screenshot capture (1 boot -> N braking-zone PNGs).
        // Usage: -TourPackShotDir=Saved/AI3Diag/item300_before -TourPackShotPrefix=silverstone -TourPackShotTimes=38,65
        static bool bPackInit = false;
        static TArray<double> PackTimes;
        static int32 PackNextIdx = 0;
        static double PackLastShotTime = -1.0;
        static FString PackPrefix;
        if (!bPackInit)
        {
            bPackInit = true;
            FParse::Value(FCommandLine::Get(), TEXT("TourPackShotPrefix="), PackPrefix, false);
            if (PackPrefix.IsEmpty()) PackPrefix = TEXT("pack");
            FString TimesStr;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourPackShotTimes="), TimesStr, false))
            {
                TArray<FString> Parts;
                TimesStr.ParseIntoArray(Parts, TEXT(","), true);
                for (const FString& P : Parts)
                {
                    const double Val = FCString::Atod(*P);
                    if (Val > 0.0) PackTimes.Add(Val);
                }
            }
            if (PackTimes.IsEmpty()) PackTimes.Add(35.0);
        }
        if (PackNextIdx < PackTimes.Num() && Time >= PackTimes[PackNextIdx])
        {
            const FString OutDir = FPaths::IsRelative(PackShotDir) ? (FPaths::ProjectDir() / PackShotDir) : PackShotDir;
            IFileManager::Get().MakeDirectory(*OutDir, true);
            const FString FilePath = OutDir / FString::Printf(TEXT("%s_t%03d.png"), *PackPrefix, int32(FMath::RoundToInt(PackTimes[PackNextIdx])));
            FScreenshotRequest::RequestScreenshot(FilePath, true, false);
            const ATourDriver* Focus = GetFocusedCar();
            UE_LOG(LogTemp, Display, TEXT("TOUR PACK SHOT %s time=%.2f focus=%d kph=%.1f rcState=%d"),
                *FilePath, Time, FocusCarIndex, Focus ? Focus->Speed : Speed,
                Focus ? int32(Focus->CurrentRacecraftState) : 0);
            PackLastShotTime = Time;
            ++PackNextIdx;
        }
        if (PackNextIdx >= PackTimes.Num() && PackLastShotTime > 0.0 && Time >= PackLastShotTime + 0.7)
        {
            FPlatformMisc::RequestExit(false);
            return true;
        }
    }

    FString RadarShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourRadarShot="), RadarShotDir, false) && !RadarShotDir.IsEmpty())
    {
        // Deterministic 3-shot 1080p in-race visual proof for Bot Item 318 (GT7 Proximity Radar):
        //   0: radar_rear_approach.png     (approaching + closing rear rivals -> white/amber markers + rear arc)
        //   1: radar_side_by_side_alert.png (3-wide pack battle -> vivid GT7 red markers + Left/Right/Rear red arcs)
        //   2: radar_clean_air_hidden.png   (clean air -> radar smoothly faded to alpha=0, zero HUD clutter)
        static int32 RadarStage = 0;
        static double RadarStageStart = -1.0;
        static bool bRadarShotTaken = false;
        static bool bRadarInit = false;

        if (!bRadarInit)
        {
            bRadarInit = true;
            StartSequence.Reset(false);
            Settings.SetHudProfile(TourSettings::EHudProfile::Full);
            Settings.bShowProximityRadar = true;
            Settings.PerfOverlay = TourSettings::EPerfOverlayMode::Compact;
            RadarStageStart = Time;
        }

        const FString OutDir = FPaths::IsRelative(RadarShotDir)
            ? (FPaths::ProjectDir() / RadarShotDir) : RadarShotDir;

        // Keep cars rolling cleanly down sunlit Hangar Straight at ~175 km/h with exact relative offsets.
        const double StageElapsed = FMath::Max(0.0, Time - RadarStageStart);
        const double BaseStationM = 4020.0 + FMath::Fmod(Time * 48.0, 420.0);
        auto PlaceOnStraight = [&](ATourDriver* Target, double OffsetFwdM, double OffsetRightM, double SpeedKph)
        {
            if (!IsValid(Target) || !Route.Survey.IsValid()) return;
            const double D = FMath::Fmod((BaseStationM + OffsetFwdM) * 100.0 + Route.Length, Route.Length);
            const FVector2D Center2D = Route.At(D);
            const FVector2D Fwd2D = (Route.At(D + 200.0) - Route.At(D - 200.0)).GetSafeNormal();
            const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
            const double LatCm = OffsetRightM * 100.0;
            const double Camber = Route.CamberAt(D);
            const double Z = Route.ElevationAt(D) - LatCm * FMath::Tan(Camber) + 51.0;
            const FVector Pos(Center2D + Right2D * LatCm, Z);
            const FVector Fwd3(Fwd2D.X, Fwd2D.Y, 0.0);
            Target->SetActorLocationAndRotation(Pos, Fwd3.Rotation(), false, nullptr, ETeleportType::TeleportPhysics);
            Target->LastRoadEdge = INDEX_NONE;
            const FVector VelCmps = Fwd3 * (SpeedKph / 0.036);
            if (Target->Chassis)
            {
                Target->Chassis->SetPhysicsLinearVelocity(VelCmps);
                Target->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
            }
            Target->Speed = SpeedKph;
            Target->ThrottleInput = 0.72f;
            Target->BrakeInput = 0.0f;
            Target->TireState.Gear = 4;
            Target->TireState.EngineRpm = 6850.0;
            Target->Instruments.bHasValidSample = true;
            Target->Instruments.SampleStaleS = 0.0;
            Target->Instruments.SignedSpeedKph = SpeedKph;
            Target->Instruments.Gear = 4;
            Target->Instruments.Rpm = 6850.0;
        };

        PlaceOnStraight(this, 0.0, 0.0, 178.0);
        if (RadarStage == 0)
        {
            // Rear approach: one approaching car (15.5 m behind -> crisp white) + one closing car (7.6 m behind -> amber + rear arc).
            if (ATourDriver* R1 = GetRaceCar(1)) PlaceOnStraight(R1, -15.5,  0.6, 192.0);
            if (ATourDriver* R2 = GetRaceCar(2)) PlaceOnStraight(R2,  -7.6, -1.5, 186.0);
            if (ATourDriver* R3 = GetRaceCar(3)) PlaceOnStraight(R3, -65.0,  2.0, 175.0);
            if (ATourDriver* R4 = GetRaceCar(4)) PlaceOnStraight(R4, -85.0, -2.0, 175.0);
        }
        else if (RadarStage == 1)
        {
            // Side-by-side pack battle: Left overlap + Right overlap + tight rear tailgater + approaching car.
            if (ATourDriver* R1 = GetRaceCar(1)) PlaceOnStraight(R1,  -0.4, -3.1, 180.0);
            if (ATourDriver* R2 = GetRaceCar(2)) PlaceOnStraight(R2,   1.4,  3.2, 179.0);
            if (ATourDriver* R3 = GetRaceCar(3)) PlaceOnStraight(R3,  -5.6, -0.2, 184.0);
            if (ATourDriver* R4 = GetRaceCar(4)) PlaceOnStraight(R4, -14.5,  2.6, 182.0);
        }
        else
        {
            // Clean air: all rivals far behind -> radar completes hysteresis hold + 0.55 s fade-out to alpha=0.
            for (int32 I = 1; I < GetRaceCarCount(); ++I)
            {
                if (ATourDriver* Ri = GetRaceCar(I)) PlaceOnStraight(Ri, -80.0 - 20.0 * double(I), 0.0, 170.0);
            }
        }

        UpdateProximityRadar(Dt);

        const double SettleS = (RadarStage == 0) ? 1.4 : (RadarStage == 1 ? 0.85 : 1.25);
        static const TCHAR* RadarShotNames[3] = {
            TEXT("radar_rear_approach.png"),
            TEXT("radar_side_by_side_alert.png"),
            TEXT("radar_clean_air_hidden.png")
        };

        if (RadarStage < 3 && !bRadarShotTaken && StageElapsed >= SettleS)
        {
            bRadarShotTaken = true;
            IFileManager::Get().MakeDirectory(*OutDir, true);
            const FString FullPath = OutDir / RadarShotNames[RadarStage];
            FScreenshotRequest::RequestScreenshot(FullPath, true, false);
            UE_LOG(LogTemp, Display,
                TEXT("TOUR RADAR SHOT %s stage=%d alpha=%.3f engaged=%d blips=%d left=%d(%.2f) right=%d(%.2f) rear=%d(%.2f)"),
                *FullPath, RadarStage, ProximityRadar.Alpha, ProximityRadar.bEngaged ? 1 : 0,
                ProximityRadar.Blips.Num(),
                int32(ProximityRadar.LeftArc.DisplayTier), ProximityRadar.LeftArc.SmoothedIntensity,
                int32(ProximityRadar.RightArc.DisplayTier), ProximityRadar.RightArc.SmoothedIntensity,
                int32(ProximityRadar.RearArc.DisplayTier), ProximityRadar.RearArc.SmoothedIntensity);
        }
        else if (bRadarShotTaken && StageElapsed >= SettleS + 0.45)
        {
            ++RadarStage;
            bRadarShotTaken = false;
            RadarStageStart = Time;
            if (RadarStage >= 3)
            {
                FPlatformMisc::RequestExit(false);
                return true;
            }
        }
    }

    FString FinishShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourFinishShot="), FinishShotDir, false) && !FinishShotDir.IsEmpty())
    {
        // Deterministic 3-shot 1080p offscreen visual proof for Bot Item 335 (Option C Finish Sequence):
        //   01_glory_crossing_banner.png      (zh-CN UI language active -> English CHECKERED FLAG · P1 + [ENTER] SKIP, zero BRAKE cue, zero Chinese on HUD)
        //   02_cooldown_sweep_clean_cinema.png (3/4 glory pull-back camera + completely faded driving HUD)
        //   03_results_live_track_overlay.png  (bilingual zh-CN Results card over live cooldown track, zero HUD bleed)
        static bool bFinishShotInit = false;
        static bool bFinishTriggered = false;
        static int32 FinishShotStage = 0;
        static double FinishShotDoneAt = -1.0;

        if (!bFinishShotInit)
        {
            bFinishShotInit = true;
            StartSequence.Reset(false);
            Settings.SetHudProfile(TourSettings::EHudProfile::Full);
            Settings.bManualCooldownLap = false;
            Settings.PerfOverlay = TourSettings::EPerfOverlayMode::Off;
            if (PerfOverlay) PerfOverlay->SetEnabled(false);
            ActiveRaceMode = TourMenu::ERaceMode::Race;
            ActiveLapGoal = 3;
            bAutoDrive = false;
            // Force Simplified Chinese UI language to visually prove both hard rules simultaneously:
            //   (1) 100% English-only in-race HUD (banner + skip prompt + gauges)
            //   (2) Bilingual zh-CN Post-Race Results overlay
            TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
            TourInput::SetActiveDevice(ETourInputDevice::KeyboardMouse);
        }

        const FString OutDir = FPaths::IsRelative(FinishShotDir)
            ? (FPaths::ProjectDir() / FinishShotDir) : FinishShotDir;

        if (!bFinishTriggered && Time >= 1.2 && Route.Survey.IsValid())
        {
            bFinishTriggered = true;
            auto PlaceRolling = [&](ATourDriver* Target, double StationM, double LateralM, double Kph, int32 CompletedLaps, bool bFinishedCar, double RawTimeS)
            {
                if (!IsValid(Target)) return;
                const double D = FMath::Fmod(StationM * 100.0 + Route.Length, Route.Length);
                const FVector2D Center2D = Route.At(D);
                const FVector2D Fwd2D = (Route.At(D + 200.0) - Route.At(D - 200.0)).GetSafeNormal();
                const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
                const double LatCm = LateralM * 100.0;
                const double Camber = Route.CamberAt(D);
                const double Z = Route.ElevationAt(D) - LatCm * FMath::Tan(Camber) + 51.0;
                const FVector Pos(Center2D + Right2D * LatCm, Z);
                const FVector Fwd3(Fwd2D.X, Fwd2D.Y, 0.0);
                Target->SetActorLocationAndRotation(Pos, Fwd3.Rotation(), false, nullptr, ETeleportType::TeleportPhysics);
                Target->LastRoadEdge = INDEX_NONE;
                if (Target->Chassis)
                {
                    Target->Chassis->SetPhysicsLinearVelocity(Fwd3 * (Kph / 0.036));
                    Target->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
                }
                Target->Speed = Kph;
                Target->Lap.Count = CompletedLaps;
                Target->Lap.Progress = D;
                Target->Lap.Best = 121.418 + double(Target->DriverIdentity.CarIndex) * 0.45;
                Target->Lap.Last = Target->Lap.Best + 0.210;
                Target->Lap.bValid = true;
                Target->bCarFinishedRace = bFinishedCar;
                Target->CarRawFinishTimeS = RawTimeS;
                Target->TireState.Gear = 4;
                Target->TireState.EngineRpm = 6850.0;
                Target->Instruments.Gear = 4;
                Target->Instruments.Rpm = 6850.0;
                Target->Instruments.bHasValidSample = true;
                Target->Instruments.SampleStaleS = 0.0;
            };

            // Seed race clock to realistic 3-lap finish elapsed time (6:06.842) so crossing AI rivals record realistic gaps!
            StartSequence.RaceElapsedS = 366.842;
            // Place Player crossing Silverstone start/finish straight in P1 at 208 km/h, with pack chasing behind.
            PlaceRolling(this, 55.0, 0.0, 208.0, ActiveLapGoal, true, 366.842);
            for (int32 I = 1; I < GetRaceCarCount(); ++I)
            {
                if (ATourDriver* Ri = GetRaceCar(I))
                {
                    const double BackM = 28.0 + double(I) * 26.0;
                    const double LatM = (I % 2 == 0) ? -2.4 : 2.4;
                    PlaceRolling(Ri, 55.0 - BackM, LatM, 200.0 - double(I) * 2.0, ActiveLapGoal - 1, false, 0.0);
                }
            }
            SavedPreFinishCameraView = Chase.View;
            bHasSavedPreFinishCameraView = true;

            // Trigger the real deterministic state machine (UpdateRaceFinishState advances all 4 phases live!).
            TourRace::FFinishStepInput TrigIn;
            TrigIn.bTriggerCrossing = true;
            TrigIn.bSpectateMode = false;
            TrigIn.bManualCooldownLap = false;
            TrigIn.CrossingRank = 1;
            TrigIn.CrossingRaceElapsedS = 366.842;
            TourRace::StepFinishPresentation(FinishPresentation, 0.016, TrigIn);
            RaceFinishPhase = TourRace::ERaceFinishPhase::CheckeredBanner;
            CheckeredBannerRank = 1;
            CheckeredBannerElapsedS = 0.0;
        }

        if (bFinishTriggered)
        {
            // Deliberately assert an active BRAKE cue to visually prove HUD suppression (!IsFinishSequenceActive()).
            Cue.bBrake = true;
            Cue.Turn = 1;
            Cue.TargetKph = 185.0;
            Cue.MarginM = -6.0;
            Cue.DistanceToCornerM = 45.0;

            const double FinT = FinishPresentation.TotalElapsedS;
            if (FinishShotStage == 0 && FinT >= 1.15)
            {
                FinishShotStage = 1;
                IFileManager::Get().MakeDirectory(*OutDir, true);
                const FString Path01 = OutDir / TEXT("01_glory_crossing_banner.png");
                FScreenshotRequest::RequestScreenshot(Path01, true, false);
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR FINISH SHOT 01 %s t=%.2f phase=%d hudA=%.2f banA=%.2f skipA=%.2f camSweep=%.2f kph=%.1f"),
                    *Path01, FinT, int32(FinishPresentation.Phase), FinishPresentation.DrivingHudAlpha,
                    FinishPresentation.BannerAlpha, FinishPresentation.SkipHintAlpha, FinishPresentation.CameraSweepAlpha, Speed);
            }
            else if (FinishShotStage == 1 && FinT >= 3.92)
            {
                FinishShotStage = 2;
                IFileManager::Get().MakeDirectory(*OutDir, true);
                const FString Path02 = OutDir / TEXT("02_cooldown_sweep_clean_cinema.png");
                FScreenshotRequest::RequestScreenshot(Path02, true, false);
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR FINISH SHOT 02 %s t=%.2f phase=%d hudA=%.2f banA=%.2f camSweep=%.2f orbit=%.1f fov=%.1f kph=%.1f"),
                    *Path02, FinT, int32(FinishPresentation.Phase), FinishPresentation.DrivingHudAlpha,
                    FinishPresentation.BannerAlpha, FinishPresentation.CameraSweepAlpha, FinishPresentation.CameraOrbitDeg,
                    Chase.Fov, Speed);
            }
            else if (FinishShotStage == 2 && FinishPresentation.Phase == TourRace::EFinishPresentationPhase::ResultsLive && FinishPresentation.PhaseElapsedS >= 0.45)
            {
                FinishShotStage = 3;
                FinishShotDoneAt = Time;
                IFileManager::Get().MakeDirectory(*OutDir, true);
                const FString Path03 = OutDir / TEXT("03_results_live_track_overlay.png");
                FScreenshotRequest::RequestScreenshot(Path03, true, false);
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR FINISH SHOT 03 %s t=%.2f phase=%d hudA=%.2f scrimA=%.2f cardA=%.2f slideY=%.1f paused=%d duck=%.2f lpf=%.2f kph=%.1f"),
                    *Path03, FinT, int32(FinishPresentation.Phase), FinishPresentation.DrivingHudAlpha,
                    FinishPresentation.ResultsScrimAlpha, FinishPresentation.ResultsCardAlpha, FinishPresentation.ResultsSlideYPx,
                    IsPauseWorldActive() ? 1 : 0, FinishPresentation.AudioDuckGain, FinishPresentation.AudioLpfAlpha, Speed);
            }
            else if (FinishShotStage == 3 && FinishShotDoneAt > 0.0 && Time >= FinishShotDoneAt + 0.6)
            {
                FPlatformMisc::RequestExit(false);
                return true;
            }
        }
    }

    FString TvCamShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourTvCamShot="), TvCamShotDir, false) && !TvCamShotDir.IsEmpty())
    {
        // Deterministic 2-shot-per-circuit 1080p offscreen visual proof for Bot Item 365 (TV Director Wave 1):
        // Uses the REAL live Spectate AI pack, REAL FTourTvDirector rig selection & 2-car battle framing,
        // REAL Layer-2 ECC_Visibility LOS sweep, REAL TSR CameraCut, and REAL English-only TV CAM badge.
        struct FTvShotSpec
        {
            const TCHAR* FileName;
            double FocusStationM;
            double SpeedKph;
            double SettleS;
        };

        static bool bTvShotInit = false;
        static int32 TvShotStage = 0;
        static double TvStageStartTime = 0.0;
        static bool bTvStagePlaced = false;
        static bool bTvShotRequested = false;

        if (!bTvShotInit)
        {
            bTvShotInit = true;
            StartSequence.Reset(false);
            Settings.SetHudProfile(TourSettings::EHudProfile::Full);
            Settings.PerfOverlay = TourSettings::EPerfOverlayMode::Off;
            if (PerfOverlay) PerfOverlay->SetEnabled(false);
            bTvBroadcastCamera = true;
            TvDirector.OnFocusCarChanged();
            TvStageStartTime = Time;
        }

        const TourTrackRegistry::ETourCircuitId CurTrackId = ActiveTrackId();
        TArray<FTvShotSpec, TInlineAllocator<4>> Shots;
        if (CurTrackId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
        {
            Shots.Add({ TEXT("03_spa_eau_rouge_approach.png"), 755.0, 195.0, 0.85 });
            Shots.Add({ TEXT("04_spa_raidillon_elevated.png"), 925.0, 185.0, 0.90 });
        }
        else if (CurTrackId == TourTrackRegistry::ETourCircuitId::SuzukaGP)
        {
            Shots.Add({ TEXT("05_suzuka_underpass_portal.png"), 2265.0, 155.0, 0.95 });
            Shots.Add({ TEXT("06_suzuka_crossover_130r.png"),   4645.0, 210.0, 0.90 });
        }
        else if (CurTrackId == TourTrackRegistry::ETourCircuitId::MonzaGP)
        {
            Shots.Add({ TEXT("monza_tv_rettifilo_pack.png"),       415.0, 250.0, 0.85 });
            Shots.Add({ TEXT("monza_tv_serraglio_portal.png"),    3235.0, 265.0, 0.90 });
            Shots.Add({ TEXT("monza_tv_curva_grande_canopy.png"),  795.0, 245.0, 0.95 });
        }
        else
        {
            Shots.Add({ TEXT("01_silverstone_front_approach.png"), 40.0,   205.0, 1.00 });
            Shots.Add({ TEXT("02_silverstone_becketts_sweep.png"), 3665.0, 175.0, 0.95 });
        }

        const int32 NumShots = Shots.Num();
        if (TvShotStage < NumShots && !bTvStagePlaced && Route.Survey.IsValid())
        {
            bTvStagePlaced = true;
            bTvShotRequested = false;
            TvStageStartTime = Time;

            auto PlacePackCar = [&](ATourDriver* Target, double StationM, double LatM, double SpeedKph)
            {
                if (!IsValid(Target) || !Route.Survey.IsValid()) return;
                const double D = FMath::Fmod(StationM * 100.0 + Route.Length, Route.Length);
                const FTransform Tx = Route.Survey->TransformAtStationCm(D, LatM * 100.0, 51.0);
                const FVector Fwd = Tx.GetRotation().GetForwardVector();
                Target->SetActorLocationAndRotation(Tx.GetLocation(), Tx.GetRotation().Rotator(),
                    false, nullptr, ETeleportType::TeleportPhysics);
                Target->LastRoadEdge = INDEX_NONE;
                Target->Lap.Previous = D;
                if (Target->Chassis)
                {
                    Target->Chassis->SetPhysicsLinearVelocity(Fwd * (SpeedKph / 0.036));
                    Target->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
                }
                if (Target->ContactSim) Target->ContactSim->Invalidate();
                Target->Speed = SpeedKph;
            };

            const FTvShotSpec& Spec = Shots[TvShotStage];
            // Place Focus car + close battle pack (< 15 m rival offset) so both solo & 2-car framing shine.
            PlacePackCar(GetFocusedCarMutable(), Spec.FocusStationM, -1.6, Spec.SpeedKph);
            int32 RivalSlot = 0;
            for (int32 I = 0; I < RaceCars.Num(); ++I)
            {
                ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car) || Car == GetFocusedCarMutable()) continue;
                const double BackM = (RivalSlot == 0) ? -9.5 : (-19.0 - 11.0 * double(RivalSlot));
                const double LatM = (RivalSlot % 2 == 0) ? +2.1 : -2.2;
                PlacePackCar(Car, Spec.FocusStationM + BackM, LatM, Spec.SpeedKph * 0.99);
                ++RivalSlot;
            }
            TvDirector.OnFocusCarChanged();
            TvLosCheckAccumS = 0.0;
            bTvLastLosOccluded = false;
            if (PC && PC->PlayerCameraManager)
            {
                PC->PlayerCameraManager->SetGameCameraCutThisFrame();
            }
        }

        if (TvShotStage < NumShots)
        {
            const FTvShotSpec& Spec = Shots[TvShotStage];
            const double Elapsed = Time - TvStageStartTime;
            if (!bTvShotRequested && Elapsed >= Spec.SettleS)
            {
                bTvShotRequested = true;
                const FString OutDir = FPaths::IsRelative(TvCamShotDir)
                    ? (FPaths::ProjectDir() / TvCamShotDir) : TvCamShotDir;
                IFileManager::Get().MakeDirectory(*OutDir, true);
                const FString FullPath = OutDir / Spec.FileName;
                FScreenshotRequest::RequestScreenshot(FullPath, true, false);
                const FTourTvDirectorOutput& Out = TvDirector.GetLastOutput();
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR TVCAM SHOT %s track=%s rig=%s zone=%s shotType=%d fov=%.1f battle=%d blend=%.2f occluded=%d camZ=%.1f"),
                    *FullPath,
                    *TourTrackRegistry::ById(CurTrackId).TrackId.ToString(),
                    *Out.ActiveRigId.ToString(),
                    *Out.HudZoneLabel,
                    int32(Out.ActiveShotType),
                    Out.HorizontalFovDeg,
                    Out.bTwoCarBattleActive ? 1 : 0,
                    Out.BattleBlend,
                    bTvLastLosOccluded ? 1 : 0,
                    Out.CamWorldPosCm.Z);
            }
            else if (bTvShotRequested && Elapsed >= Spec.SettleS + 0.55)
            {
                ++TvShotStage;
                bTvStagePlaced = false;
                bTvShotRequested = false;
                if (TvShotStage >= NumShots)
                {
                    FPlatformMisc::RequestExit(false);
                    return true;
                }
            }
        }
    }

    FString TvAutoBattleShotPath;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourTvAutoBattleShot="), TvAutoBattleShotPath, false) && !TvAutoBattleShotPath.IsEmpty())
    {
        // Deterministic Wave 2 Auto-Battle visual proof (Item 366):
        // Places initial focus Car 0 isolated far ahead in stagnant free air while Cars 1 & 2 (plus pack)
        // wage a genuine close wheel-to-wheel battle. Real FTourTvDirector Auto-Battle autonomously detects
        // BattleHeatScore, switches focus onto the battle pair, frames both cars, and renders English-only
        // "TV CAM · <ZONE> · AUTO" even when UI language is zh-CN.
        static bool bAbInit = false;
        static bool bAbPlaced = false;
        static bool bAbShotRequested = false;
        static double AbStartTime = 0.0;
        static double AbSwitchedAt = -1.0;

        if (!bAbInit)
        {
            bAbInit = true;
            StartSequence.Reset(false);
            Settings.SetHudProfile(TourSettings::EHudProfile::Full);
            Settings.PerfOverlay = TourSettings::EPerfOverlayMode::Off;
            if (PerfOverlay) PerfOverlay->SetEnabled(false);
            bTvBroadcastCamera = true;
            TvDirector.SetAutoBattleEnabled(true);
            TvDirector.OnFocusCarChanged();
            AbStartTime = Time;
        }

        const TourTrackRegistry::ETourCircuitId CurTrackId = ActiveTrackId();
        if (!bAbPlaced && Route.Survey.IsValid() && RaceCars.Num() >= 3)
        {
            bAbPlaced = true;
            AbStartTime = Time;

            auto PlaceCar = [&](ATourDriver* Target, double StationM, double LatM, double SpeedKph, TourRace::ERacecraftState Rc)
            {
                if (!IsValid(Target) || !Route.Survey.IsValid()) return;
                const double D = FMath::Fmod(StationM * 100.0 + Route.Length, Route.Length);
                const FTransform Tx = Route.Survey->TransformAtStationCm(D, LatM * 100.0, 51.0);
                const FVector Fwd = Tx.GetRotation().GetForwardVector();
                Target->SetActorLocationAndRotation(Tx.GetLocation(), Tx.GetRotation().Rotator(),
                    false, nullptr, ETeleportType::TeleportPhysics);
                Target->LastRoadEdge = INDEX_NONE;
                Target->Lap.Previous = D;
                Target->CurrentRacecraftState = Rc;
                if (Target->Chassis)
                {
                    Target->Chassis->SetPhysicsLinearVelocity(Fwd * (SpeedKph / 0.036));
                    Target->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
                }
                if (Target->ContactSim) Target->ContactSim->Invalidate();
                Target->Speed = SpeedKph;
            };

            // Circuit-specific clean high-speed battle zones (zero tangle, never falling back to Silverstone on Monza!):
            //   Silverstone : Hangar Straight -> Stowe entry
            //   Spa         : Eau Rouge -> Raidillon climbing pack battle
            //   Suzuka      : Back Straight -> 130R approach
            //   Monza       : Back Straight -> Parabolica high-speed slipstream battle
            double BattleBaseM = 4660.0;
            double BattleSpeedKph = 155.0;
            if (CurTrackId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
            {
                BattleBaseM = 795.0;
                BattleSpeedKph = 165.0;
            }
            else if (CurTrackId == TourTrackRegistry::ETourCircuitId::SuzukaGP)
            {
                BattleBaseM = 4280.0;
                BattleSpeedKph = 195.0;
            }
            else if (CurTrackId == TourTrackRegistry::ETourCircuitId::MonzaGP)
            {
                BattleBaseM = 4080.0;
                BattleSpeedKph = 260.0;
            }
            const double IsolatedLeadM = BattleBaseM + 580.0; // > 45 m break-apart so Car 0 is in stagnant free air

            // Start focused on isolated Car 0 so Auto-Battle MUST autonomously switch to the battle pack!
            SetFocusCar(0, /*bManualOverride=*/false);
            PlaceCar(RaceCars[0].Get(), IsolatedLeadM, 0.0, BattleSpeedKph, TourRace::ERacecraftState::FreeAir);
            // Intense wheel-to-wheel 2-car battle (Cars 1 & 2) + clean chasing pack (Cars 3+)
            PlaceCar(RaceCars[1].Get(), BattleBaseM,        -1.9, BattleSpeedKph,       TourRace::ERacecraftState::SideBySide);
            PlaceCar(RaceCars[2].Get(), BattleBaseM - 9.0,  +2.0, BattleSpeedKph + 6.0, TourRace::ERacecraftState::Overtaking);
            for (int32 I = 3; I < RaceCars.Num(); ++I)
            {
                const double BackM = 24.0 + 14.0 * double(I - 3);
                const double LatM = (I % 2 == 0) ? +2.0 : -2.0;
                PlaceCar(RaceCars[I].Get(), BattleBaseM - BackM, LatM, BattleSpeedKph, TourRace::ERacecraftState::Drafting);
            }
            TvDirector.SetAutoBattleEnabled(true);
            TvDirector.OnFocusCarChanged();
            TvLosCheckAccumS = 0.0;
            bTvLastLosOccluded = false;
            if (PC && PC->PlayerCameraManager)
            {
                PC->PlayerCameraManager->SetGameCameraCutThisFrame();
            }
        }

        const double Elapsed = Time - AbStartTime;
        if (FocusCarIndex != 0 && AbSwitchedAt < 0.0)
        {
            AbSwitchedAt = Time;
            UE_LOG(LogTemp, Display, TEXT("TOUR TV AUTOBATTLE SWITCHED at t=%.2fs focusCar=%d heat=%.1f"),
                Elapsed, FocusCarIndex, TvDirector.GetCurrentBattleHeatScore());
        }

        const bool bReadyForShot = (AbSwitchedAt > 0.0 && (Time - AbSwitchedAt) >= 0.45) || (Elapsed >= 6.8);
        if (!bAbShotRequested && bReadyForShot)
        {
            bAbShotRequested = true;
            const FString FullPath = FPaths::IsRelative(TvAutoBattleShotPath)
                ? (FPaths::ProjectDir() / TvAutoBattleShotPath) : TvAutoBattleShotPath;
            IFileManager::Get().MakeDirectory(*FPaths::GetPath(FullPath), true);
            FScreenshotRequest::RequestScreenshot(FullPath, true, false);
            const FTourTvDirectorSnapshot Snap = GetTvDirectorSnapshot();
            UE_LOG(LogTemp, Display,
                TEXT("TOUR TV AUTOBATTLE SHOT %s track=%s lang=%s rig=%s zone=%s focus=%d sec=%d heat=%.1f fov=%.1f auto=%d hold=%d hud=\"%s\""),
                *FullPath,
                *TourTrackRegistry::ById(CurTrackId).TrackId.ToString(),
                TourLoc::LanguageKey(Settings.Language),
                *Snap.ActiveRigId.ToString(),
                Snap.ZoneCode,
                Snap.FocusCarIndex,
                Snap.SecondaryCarIndex,
                Snap.BattleHeatScore,
                Snap.FovDeg,
                Snap.bAutoBattleEnabled ? 1 : 0,
                Snap.bManualOverrideHold ? 1 : 0,
                *GetTvCameraHudLabel());
        }
        else if (bAbShotRequested && ((AbSwitchedAt > 0.0 && (Time - AbSwitchedAt) >= 1.05) || Elapsed >= 7.5))
        {
            FPlatformMisc::RequestExit(false);
            return true;
        }
    }

    FString HudShotPath;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourHudShot="), HudShotPath, false) && !HudShotPath.IsEmpty())
    {
        static bool bHudShotRequested = false;
        static double BrakeCueActiveSince = -1.;
        static double ShotRequestedAt = -1.;
        static bool bHudOverlayConfigured = false;
        static bool bLapInvalidTriggered = false;
        static double MinFlashC = 999., MaxFlashC = -999.;
        static double MinTreadC = 999., MaxTreadC = -999.;
        static double MinLoad = 999., MaxLoad = -999.;

        if (!bHudOverlayConfigured)
        {
            bHudOverlayConfigured = true;
            if (FParse::Param(FCommandLine::Get(), TEXT("TourHudPerfDetailed")))
            {
                Settings.PerfOverlay = TourSettings::EPerfOverlayMode::Detailed;
                if (PerfOverlay) PerfOverlay->SetEnabled(true);
            }
            else if (FParse::Param(FCommandLine::Get(), TEXT("TourHudPerfCompact")))
            {
                Settings.PerfOverlay = TourSettings::EPerfOverlayMode::Compact;
                if (PerfOverlay) PerfOverlay->SetEnabled(true);
            }
        }

        double InvalidateAt = -1.;
        if (!bLapInvalidTriggered && FParse::Value(FCommandLine::Get(), TEXT("TourHudInvalidateLapAt="), InvalidateAt) && InvalidateAt >= 0. && Time >= InvalidateAt)
        {
            bLapInvalidTriggered = true;
            if (ATourDriver* FocusMut = GetFocusedCarMutable())
            {
                if (FocusMut->Lap.Elapsed <= 0.) FocusMut->Lap.Elapsed = FMath::Max(1.0, Time);
                FocusMut->Lap.bValid = false;
            }
        }

        if (const ATourDriver* FocusView = GetFocusedCar())
        {
            for (int32 WIdx = 0; WIdx < 4; ++WIdx)
            {
                const auto& Snap = FocusView->Instruments.TireDisplay[WIdx];
                if (Snap.bThermalValid)
                {
                    const double ValC = Snap.bFlashValid ? Snap.FlashTempC : Snap.TempMidC;
                    MinFlashC = FMath::Min(MinFlashC, ValC);
                    MaxFlashC = FMath::Max(MaxFlashC, ValC);
                    MinTreadC = FMath::Min(MinTreadC, Snap.TempMidC);
                    MaxTreadC = FMath::Max(MaxTreadC, Snap.TempMidC);
                }
                const double L = FocusView->Instruments.Tires[WIdx].Load;
                if (FMath::IsFinite(L) && FocusView->Instruments.bHasValidSample)
                {
                    MinLoad = FMath::Min(MinLoad, L);
                    MaxLoad = FMath::Max(MaxLoad, L);
                }
            }
        }

        const bool bShotOnBrake = FParse::Param(FCommandLine::Get(), TEXT("TourHudShotOnBrake"));
        const bool bShotOnPrepare = FParse::Param(FCommandLine::Get(), TEXT("TourHudShotOnPrepare"));
        const bool bShotOnAbsDump = FParse::Param(FCommandLine::Get(), TEXT("TourHudShotOnAbsDump"));
        const bool bShotOnTcCut = FParse::Param(FCommandLine::Get(), TEXT("TourHudShotOnTcCut"));
        double ShotAt = 3.2;
        FParse::Value(FCommandLine::Get(), TEXT("TourHudShotAt="), ShotAt);
        bool bTriggerNow = false;
        if (bShotOnAbsDump)
        {
            const ATourDriver* FV = GetFocusedCar();
            const auto& FI = FV ? FV->Instruments : Instruments;
            const float RawB = FV ? FV->BrakeInput : BrakeInput;
            const bool bAbsDumpVisible = FI.bAbsBarActive && RawB > 0.5f && ((double(RawB) - FI.EffectiveBrakeRatio) >= 0.12);
            bTriggerNow = bAbsDumpVisible || (Time >= 18.0);
        }
        else if (bShotOnTcCut)
        {
            const ATourDriver* FV = GetFocusedCar();
            const auto& FI = FV ? FV->Instruments : Instruments;
            const float RawT = FV ? FV->ThrottleInput : ThrottleInput;
            const bool bTcCutVisible = FI.bTcBarActive && RawT > 0.5f && ((double(RawT) - FI.EffectiveThrottleRatio) >= 0.12);
            bTriggerNow = bTcCutVisible || (Time >= 14.0);
        }
        else if (bShotOnBrake)
        {
            if (Cue.bBrake && BrakeCueActiveSince < 0.) BrakeCueActiveSince = Time;
            if (!Cue.bBrake) BrakeCueActiveSince = -1.;
            const double BrakeHold = FParse::Param(FCommandLine::Get(), TEXT("TourHudBrakeAbs")) ? 0.35 : 0.14;
            bTriggerNow = (BrakeCueActiveSince >= 0. && Time >= BrakeCueActiveSince + BrakeHold) || (Time >= 18.0);
        }
        else if (bShotOnPrepare)
        {
            static double PrepareActiveSince = -1.;
            const ETourBrakeCuePhase LivePhase = TourHudLayout::EvaluateBrakeCuePhase(
                bShowCue && !bWrongWay && IsManualDrive() && !Instruments.IsStale(),
                Cue, Speed, BrakeInput, Instruments.bAbsActive);
            if (LivePhase == ETourBrakeCuePhase::Prepare)
            {
                if (PrepareActiveSince < 0.) PrepareActiveSince = Time;
            }
            else
            {
                PrepareActiveSince = -1.;
            }
            // Capture cleanly mid-approach so the Prepare progress bar is clearly visible (~50-65% filled).
            bTriggerNow = (PrepareActiveSince >= 0. && Time >= PrepareActiveSince + 0.35) || (Time >= 18.0);
        }
        else
        {
            bTriggerNow = (Time >= ShotAt);
        }
        if (!bHudShotRequested && bTriggerNow)
        {
            bHudShotRequested = true;
            ShotRequestedAt = Time;
            const FString FullPath = FPaths::IsRelative(HudShotPath) ? (FPaths::ProjectDir() / HudShotPath) : HudShotPath;
            const FString Dir = FPaths::GetPath(FullPath);
            if (!Dir.IsEmpty()) IFileManager::Get().MakeDirectory(*Dir, true);
            FScreenshotRequest::RequestScreenshot(FullPath, true, false);
            const ATourDriver* FocusView = GetFocusedCar();
            const auto& FInst = FocusView ? FocusView->Instruments : Instruments;
            UE_LOG(LogTemp, Display,
                TEXT("TOUR HUD SHOT %s track=%s time=%.2f kph=%.1f cueTurn=%d cueBrake=%d abs=%d brk=%.2f effBrk=%.2f absScale=%.2f absBar=%d thr=%.2f effThr=%.2f tcBar=%d tcPulse=%d blip=%.2f dispC=[%d,%d,%d,%d] flashC=[%.1f,%.1f,%.1f,%.1f] treadMidC=[%.1f,%.1f,%.1f,%.1f] load=[%.2f,%.2f,%.2f,%.2f] rangeFlash=[%.1f,%.1f] rangeTread=[%.1f,%.1f] rangeLoad=[%.2f,%.2f]"),
                *FullPath, *TourTrackRegistry::ById(ActiveTrackId()).TrackId.ToString(), Time,
                FocusView ? FocusView->Speed : Speed,
                Cue.Turn, int32(Cue.bBrake), int32(FInst.AbsState == ETourAidState::Active),
                FocusView ? FocusView->BrakeInput : BrakeInput, FInst.EffectiveBrakeRatio, FInst.MeanAbsScale, int32(FInst.bAbsBarActive),
                FocusView ? FocusView->ThrottleInput : ThrottleInput, FInst.EffectiveThrottleRatio, int32(FInst.bTcBarActive),
                int32(FInst.bTcIgnitionCutPulse), FInst.ShiftBlipRatio,
                FInst.TireDisplay[0].DisplayTempIntC, FInst.TireDisplay[1].DisplayTempIntC,
                FInst.TireDisplay[2].DisplayTempIntC, FInst.TireDisplay[3].DisplayTempIntC,
                FInst.TireDisplay[0].FlashTempC, FInst.TireDisplay[1].FlashTempC,
                FInst.TireDisplay[2].FlashTempC, FInst.TireDisplay[3].FlashTempC,
                FInst.TireDisplay[0].TempMidC, FInst.TireDisplay[1].TempMidC,
                FInst.TireDisplay[2].TempMidC, FInst.TireDisplay[3].TempMidC,
                FInst.Tires[0].Load, FInst.Tires[1].Load, FInst.Tires[2].Load, FInst.Tires[3].Load,
                MinFlashC, MaxFlashC, MinTreadC, MaxTreadC, MinLoad, MaxLoad);
        }
        if (bHudShotRequested && Time >= ShotRequestedAt + 0.6)
        {
            FPlatformMisc::RequestExit(false);
            return true;
        }
    }
    if (!GIsEditor && FParse::Param(FCommandLine::Get(), TEXT("TourSettingsShot")))
    {
        static int32 ShotStage = -1;
        const int32 Stage = FMath::Clamp(int32((Time - 0.8) / 1.0), 0, 7);
        if (Time >= 0.8 && ShotStage != Stage)
        {
            if (Stage < 7)
            {
                if (!SettingsMenu.bOpen) OpenSettings();
                SettingsMenu.Category = Stage;
                SettingsMenu.Selection = 0;
                static const TCHAR* Names[] = {TEXT("physics"), TEXT("driving-camera"), TEXT("display-dlss"), TEXT("audio"),
                    TEXT("controls"), TEXT("bindings"), TEXT("credits")};
                const FString Dir = FPaths::ProjectSavedDir() / TEXT("Settings");
                IFileManager::Get().MakeDirectory(*Dir, true);
                const FString ShotPath = Dir / (FString(TEXT("settings-")) + Names[Stage] + TEXT(".png"));
                FScreenshotRequest::RequestScreenshot(ShotPath, true, false);
                UE_LOG(LogTemp, Display, TEXT("TOUR SETTINGS SHOT %s category=%d"), *ShotPath, Stage);
            }
            ShotStage = Stage;
        }
        if (Time > 8.6)
        {
            SettingsMenu.Close();
            FPlatformMisc::RequestExit(false);
            return true;
        }
    }
    if (GroundCheck && !GroundCheck->PositionCar(Dt)) return true;
#endif
    const bool bReference = bPhoto && FParse::Param(FCommandLine::Get(), TEXT("TourReference"));
    const bool bKerbGrassPhotos = bPhoto && FParse::Param(FCommandLine::Get(), TEXT("TourKerbGrass"));
    const bool bCircuitPhotos = bPhoto && (FParse::Param(FCommandLine::Get(), TEXT("TourSilverstone")) ||
        FParse::Param(FCommandLine::Get(), TEXT("TourCircuitPhotos")));
    bOutReference = bReference;
    bOutKerbGrassPhotos = bKerbGrassPhotos;
    bOutCircuitPhotos = bCircuitPhotos || bGridShotActive;

    if (bKerbGrassPhotos)
    {
        struct FKerbView
        {
            const TCHAR* Name;
            double StationM;
            double CarLatFromEdgeCm; // signed: <0 left, >0 right; offset from track edge toward/onto kerb
            int32 EdgeSide;          // -1 left edge, +1 right edge, 0 centerline
            double CamAheadCm, CamLatCm, CamHeightCm;
            double LookAheadCm, LookLatCm, LookHeightCm;
            float Fov;
            bool bHideCar;
        };
        static constexpr FKerbView Views[] = {
            // 1. Low-angle grazing close-up on Club inner apex kerb + grass verge behind it
            {TEXT("01-kerb-club-closeup"),    5565., -95., +1, -460.,  +52.,  38., +450.,  +56.,   8., 42.f, false},
            // 2. Low-angle close-up on Becketts inner kerb, anti-cut strip & trackside grass edge
            {TEXT("02-kerb-becketts-closeup"),3742., +110.,-1, -460.,  -65.,  44., +420.,  -90.,   8., 44.f, false},
            // 3. Driving chase view at Becketts with left wheels riding the kerb & grass verges in frame
            {TEXT("03-chase-becketts-kerb"),  3735.,  +35.,-1, -760.,  +65., 180., +900.,  -40.,  55., 62.f, false},
            // 4. Close-medium trackside grass & verge framing at Club infield + kerb border
            {TEXT("04-grass-verge-club"),     5545., -260.,+1, -780., +260., 165., +950., +560.,  10., 56.f, false},
            // 5. Elevated Club-Becketts corner overview showing kerbs + whole-corner grass/verge
            {TEXT("05-overview-becketts"),    3720.,   0.,  0, -3950., -750., 1850., +600., +150.,  0., 68.f, false},
        };
        static double LastWallS = 0.;
        static double WallAccumS = 0.;
        static int32 WallFrames = 0;
        const double NowWallS = FPlatformTime::Seconds();
        if (LastWallS > 0. && PhotoStage > 0)
        {
            const double DeltaWall = NowWallS - LastWallS;
            if (DeltaWall > 0. && DeltaWall < 0.5)
            {
                WallAccumS += DeltaWall;
                ++WallFrames;
            }
        }
        LastWallS = NowWallS;

        const int32 Stage = int32(Time / 1.6);
        if (Stage >= UE_ARRAY_COUNT(Views))
        {
            const double AvgMs = WallFrames > 0 ? (WallAccumS / WallFrames) * 1000. : 0.;
            const double AvgFps = AvgMs > 0. ? 1000. / AvgMs : 0.;
            UE_LOG(LogTemp, Display, TEXT("TOUR KERBGRASS PERF frames=%d avg_ms=%.2f avg_fps=%.1f"),
                   WallFrames, AvgMs, AvgFps);
            FPlatformMisc::RequestExit(false);
            return true;
        }
        const FKerbView& V = Views[Stage];
        const double D = V.StationM * 100.;
        const FVector2D Center2D = Route.At(D);
        const FVector2D Fwd2D = (Route.At(D + 200.) - Route.At(D - 200.)).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
        const TourDrive::FProjection Proj = Route.Project3D(FVector(Center2D.X, Center2D.Y, Route.ElevationAt(D)), Route.SampleIndex(D));
        const double HalfW = Route.HalfWidthAtEdge(Proj.Edge);
        const double AnchorLat = V.EdgeSide == 0 ? 0. : V.EdgeSide * HalfW;
        const FVector2D Anchor2D = Center2D + Right2D * AnchorLat;
        const double Camber = Route.CamberAt(D);
        const double AnchorZ = Route.ElevationAt(D) - AnchorLat * FMath::Tan(Camber);
        const FVector Anchor(Anchor2D, AnchorZ);
        const FVector Fwd3(Fwd2D.X, Fwd2D.Y, 0.);
        const FVector Right3(Right2D.X, Right2D.Y, 0.);
        const FRotator Facing = Fwd3.Rotation();
        bInspect = true;
        if (PhotoStage == Stage * 2)
        {
            const FVector2D Car2D = Anchor2D + Right2D * V.CarLatFromEdgeCm;
            const double CarZ = Route.ElevationAt(D) - (AnchorLat + V.CarLatFromEdgeCm) * FMath::Tan(Camber) + 51.;
            const FVector CarPos(Car2D, CarZ);
            SetActorLocationAndRotation(CarPos, Facing, false, nullptr, ETeleportType::TeleportPhysics);
            LastRoadEdge = INDEX_NONE;
            Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
            Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
            ++PhotoStage;
        }
        const FVector CamPos = Anchor + Fwd3 * V.CamAheadCm + Right3 * V.CamLatCm + FVector(0, 0, V.CamHeightCm);
        const FVector LookAt = Anchor + Fwd3 * V.LookAheadCm + Right3 * V.LookLatCm + FVector(0, 0, V.LookHeightCm);
        Camera->SetWorldLocationAndRotation(CamPos, (LookAt - CamPos).Rotation());
        Camera->SetFieldOfView(V.Fov);
        if (Time > 1.6 * Stage + 1.35 && PhotoStage == Stage * 2 + 1)
        {
            ++PhotoStage;
            FString OutDir = FPaths::ProjectSavedDir() / TEXT("KerbGrassShots");
            FParse::Value(FCommandLine::Get(), TEXT("TourOutput="), OutDir, false);
            IFileManager::Get().MakeDirectory(*OutDir, true);
            const FString ShotPath = OutDir / (FString(V.Name) + TEXT(".png"));
            FScreenshotRequest::RequestScreenshot(ShotPath, false, false);
            UE_LOG(LogTemp, Display, TEXT("TOUR KERBGRASS SHOT %s"), *ShotPath);
        }
    }
    else if (bCircuitPhotos)
    {
        const TArray<TourTrackRegistry::FPhotoAuditView>& AuditViews =
            TourTrackRegistry::ById(ActiveTrackId()).PhotoAuditViews;
        const int32 Stage = int32(Time / 2.);
        if (AuditViews.IsEmpty() || Stage >= AuditViews.Num()) { FPlatformMisc::RequestExit(false); return true; }
        const TourTrackRegistry::FPhotoAuditView& View = AuditViews[Stage];
        const double D = View.StationM * 100.;
        const FVector Focus(Route.At(D), Route.ElevationAt(D) + 51.);
        const FRotator Facing = FVector(Route.At(D + 200.) - Route.At(D - 200.), 0).Rotation();
        bInspect = true;
        if (PhotoStage == Stage * 2)
        {
            SetActorLocationAndRotation(Focus, Facing, false, nullptr, ETeleportType::TeleportPhysics);
            LastRoadEdge = INDEX_NONE;
            ++PhotoStage;
        }
        const FRotator Look(-View.PitchDeg, View.bOverview ? 90. : Facing.Yaw + View.YawOffsetDeg, 0);
        const FVector Target = View.bOverview ? FVector(Route.Bounds.GetCenter(), 0.5 * (Route.MinZCm + Route.MaxZCm)) : Focus;
        Camera->SetWorldLocationAndRotation(Target - Look.Vector() * View.RangeCm, Look);
        Camera->SetFieldOfView(View.FovDeg);
        if (Time > 2. * Stage + 1.8 && PhotoStage == Stage * 2 + 1)
        {
            ++PhotoStage;
            FString OutDir;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourOutput="), OutDir, false) && !OutDir.IsEmpty())
            {
                IFileManager::Get().MakeDirectory(*OutDir, true);
                const FString ShotPath = OutDir / (FString(View.ShotName && *View.ShotName ? View.ShotName : TEXT("shot")) + TEXT(".png"));
                FScreenshotRequest::RequestScreenshot(ShotPath, false, false);
                UE_LOG(LogTemp, Display, TEXT("TOUR CIRCUIT SHOT %s"), *ShotPath);
            }
            else
            {
                PC->ConsoleCommand(TEXT("Shot"));
            }
        }
    }
    else if (bPhoto)
    {
        if (Time > 2 && PhotoStage == 0) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 3 && PhotoStage == 1) { ++PhotoStage; bInspect = true; Azimuth = 132; Elevation = 11; Distance = 530; }
        if (Time > 4 && PhotoStage == 2) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 5 && PhotoStage == 3)
        {
            ++PhotoStage;
            Azimuth = 40;
            Distance = 580;
            Elevation = 9;
        }
        if (Time > 6 && PhotoStage == 4) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 7 && PhotoStage == 5)
        {
            ++PhotoStage;
            const double Station = 380000.;
            const auto Spot = Route.At(Station);
            const auto Direction = (Route.At(Station + 300.) - Spot).GetSafeNormal();
            const bool bProfiles = FParse::Param(FCommandLine::Get(), TEXT("TourSide"));
            const FRotator Heading = FVector(Direction, 0).Rotation();
            // Turn the car on the mark so both profiles get the same sunlight,
            // framing and background. Keep the usual overview facing forward.
            SetActorLocationAndRotation(FVector(Spot, Route.ElevationAt(Station) + 51.), bProfiles ? Heading + FRotator(0, 180, 0) : Heading,
                false, nullptr, ETeleportType::TeleportPhysics);
            if (bProfiles)
            {
                Azimuth = 90;
                // Reconstruct the side views from projected hub spacing and
                // overhang. The showroom shot uses a wider lens than the left.
                Camera->SetFieldOfView(bReference ? 25.3f : 37.f);
                Distance = bReference ? 1150 : 980;
                Elevation = bReference ? .3f : 3.f;
            }
            else
            {
                Azimuth = 10;
                Distance = 1900;
                Elevation = 21;
            }
        }
        if (Time > 8 && PhotoStage == 6) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 9 && PhotoStage == 7)
        {
            if (!FParse::Param(FCommandLine::Get(), TEXT("TourSide")))
            {
                FPlatformMisc::RequestExit(false);
                return true;
            }
            ++PhotoStage;
            SetActorRotation(GetActorRotation() + FRotator(0, 180, 0), ETeleportType::TeleportPhysics);
            Azimuth = -90;
            if (bReference)
            {
                Camera->SetFieldOfView(57.8f);
                Distance = 560;
                Elevation = .4f;
            }
        }
        if (Time > 10 && PhotoStage == 8) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 11 && PhotoStage == 9)
        {
            if (!FParse::Param(FCommandLine::Get(), TEXT("TourDetails")))
            {
                FPlatformMisc::RequestExit(false);
                return true;
            }
            ++PhotoStage;
            Azimuth = 0;
            Camera->SetFieldOfView(bReference ? 19.6f : 37.f);
            Elevation = bReference ? 1.1f : 3.f;
            Distance = bReference ? 1040 : 810;
        }
        if (Time > 12 && PhotoStage == 10) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 13 && PhotoStage == 11)
        {
            ++PhotoStage;
            // Inspect dry road roughness almost parallel to the grid.
            Elevation = 3;
            const FVector2D Mark = Route.At(7600.);
            SetActorLocationAndRotation(FVector(Mark, 51.), FRotator::ZeroRotator,
                false, nullptr, ETeleportType::TeleportPhysics);
            Azimuth = -22;
            Distance = 860;
            Camera->SetFieldOfView(49.f);
        }
        if (Time > 14 && PhotoStage == 12) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 15 && PhotoStage == 13)
        {
            ++PhotoStage;
            Azimuth = 180;
            Elevation = 4;
            Distance = 825;
            Camera->SetFieldOfView(34.f);
        }
        if (Time > 16 && PhotoStage == 14) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time > 17) FPlatformMisc::RequestExit(false);
    }
    return false;
}

void ATourDriver::InitOfflineCapture()
{
    GOfflineVideoPipeCapturer.Reset();
    GOfflineCaptureMaxFrames = 0;
    OfflineMovieFramesDir.Reset();
    OfflineMovieWarmupTicks = 0;
    OfflineMovieFrameIndex = 0;
    OfflineCaptureLapGoal = 0;
    OfflineCapturePostCrossingS = -1.0;
    bOfflineMovieCaptureEnabled = false;
    bOfflineCaptureFinished = false;

    if (bParticipantCar || GIsEditor)
    {
        return;
    }

    const TCHAR* CmdLine = FCommandLine::Get();
    const TourCapture::FVideoCaptureConfig VideoCfg =
        TourCapture::ParseVideoCaptureConfigFromCmdLine(CmdLine, FPaths::ProjectDir());
    GOfflineCaptureMaxFrames = VideoCfg.MaxFrames;

    if (VideoCfg.bEnabled)
    {
        GOfflineVideoPipeCapturer = MakeUnique<TourCapture::FAsyncVideoPipeCapturer>();
        if (GOfflineVideoPipeCapturer->Initialize(VideoCfg))
        {
            bOfflineMovieCaptureEnabled = true;
            UE_LOG(LogTemp, Display, TEXT("TOUR CAPTURE VIDEO PIPE enabled (HUD-composited): %s"), *VideoCfg.OutputVideoPath);
        }
        else
        {
            GOfflineVideoPipeCapturer.Reset();
            UE_LOG(LogTemp, Error, TEXT("TOUR CAPTURE VIDEO PIPE failed to initialize for: %s"), *VideoCfg.OutputVideoPath);
        }
    }
    else
    {
        FString MovieDirArg;
        if (FParse::Value(CmdLine, TEXT("TourCaptureMovieDir="), MovieDirArg, false) && !MovieDirArg.IsEmpty())
        {
            OfflineMovieFramesDir = FPaths::IsRelative(MovieDirArg)
                ? (FPaths::ProjectDir() / MovieDirArg)
                : MovieDirArg;
            IFileManager::Get().MakeDirectory(*OfflineMovieFramesDir, true);
            bOfflineMovieCaptureEnabled = true;
            UE_LOG(LogTemp, Display, TEXT("TOUR CAPTURE MOVIE enabled (HUD-composited): %s"), *OfflineMovieFramesDir);
        }
    }

    int32 ParsedCaptureLaps = 0;
    if (FParse::Value(CmdLine, TEXT("TourCaptureLaps="), ParsedCaptureLaps) && ParsedCaptureLaps > 0)
    {
        OfflineCaptureLapGoal = ParsedCaptureLaps;
        UE_LOG(LogTemp, Display, TEXT("TOUR SHOWCASE CAPTURE goalLaps=%d focusCar=%d cars=%d"),
            OfflineCaptureLapGoal, FocusCarIndex, RaceCars.Num());
    }
    if (GOfflineCaptureMaxFrames > 0)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR SHOWCASE CAPTURE maxFrames=%d focusCar=%d cars=%d"),
            GOfflineCaptureMaxFrames, FocusCarIndex, RaceCars.Num());
    }
}

void ATourDriver::StepOfflineMovieAndAudioCapture(float Dt)
{
    if (bParticipantCar || bOfflineCaptureFinished || Dt <= 0.f)
    {
        return;
    }

    const bool bHasVideoPipe = (GOfflineVideoPipeCapturer && GOfflineVideoPipeCapturer->IsActive());
    const bool bHasAudioCapture = OfflineAudioCapturer && OfflineAudioCapturer->IsOpen();
    if (!bOfflineMovieCaptureEnabled && !bHasVideoPipe && !bHasAudioCapture
        && OfflineCaptureLapGoal <= 0 && GOfflineCaptureMaxFrames <= 0)
    {
        return;
    }

    // Wait 2 warmup ticks so STourRoot mounts, Slate completes its initial layout pass,
    // and TSR converges cleanly -> Frame 0 has crisp 3D + full live HUD and 1:1 audio lock.
    if (OfflineMovieWarmupTicks < TourCapture::CaptureWarmupTickCount)
    {
        ++OfflineMovieWarmupTicks;
        return;
    }

    // Evaluate stop criteria BEFORE capturing a new frame on the exit tick so every
    // requested video frame has already completed rendering and matches audio 1:1.
    bool bShouldStop = false;
    bool bStopReasonSuccess = false;

    if (GOfflineCaptureMaxFrames > 0 && OfflineMovieFrameIndex >= GOfflineCaptureMaxFrames)
    {
        bShouldStop = true;
        bStopReasonSuccess = true;
    }

    if (!bShouldStop && OfflineCaptureLapGoal > 0)
    {
        const ATourDriver* Focus = GetFocusedCar();
        const bool bFocusDone = Focus && (Focus->Lap.Count >= OfflineCaptureLapGoal);
        if (bFocusDone)
        {
            if (OfflineCapturePostCrossingS < 0.0)
            {
                OfflineCapturePostCrossingS = 0.0;
            }
            else
            {
                OfflineCapturePostCrossingS += double(Dt);
            }
        }

        const bool bTailDone = (OfflineCapturePostCrossingS >= TourCapture::CapturePostCrossingTailSec);
        const bool bTimedOut = (GetRaceElapsedSeconds() > TourCapture::CaptureLapTimeoutSecPerLap * double(OfflineCaptureLapGoal))
            || (Time > TourCapture::CaptureTotalTimeoutSecPerLap * double(OfflineCaptureLapGoal));
        if (bTailDone || bTimedOut)
        {
            bShouldStop = true;
            bStopReasonSuccess = bTailDone;
        }
    }

    if (bShouldStop)
    {
        bOfflineCaptureFinished = true;
        const ATourDriver* Focus = GetFocusedCar();
        const int32 FocusIdx = FocusCarIndex;
        const int32 FocusRank = GetCarRank(FocusIdx);
        const double FocusLapTime = Focus ? (Focus->Lap.Last > 0.0 ? Focus->Lap.Last : Focus->Lap.Best) : 0.0;
        const int32 FocusLaps = Focus ? Focus->Lap.Count : 0;
        const uint64 AudioFrames = OfflineAudioCapturer ? OfflineAudioCapturer->GetWrittenFrames() : 0u;
        const double AudioDurS = OfflineAudioCapturer ? OfflineAudioCapturer->GetDurationSeconds() : 0.0;
        const double AudioRms = OfflineAudioCapturer ? OfflineAudioCapturer->GetRmsLinear() : 0.0;
        const double AudioRmsDb = (AudioRms > 1.e-7) ? (20.0 * FMath::LogX(10.0, AudioRms)) : -140.0;
        const float AudioPk = OfflineAudioCapturer ? OfflineAudioCapturer->GetPeakAbs() : 0.f;
        const double AudioPkDb = (AudioPk > 1.e-7f) ? (20.0 * FMath::LogX(10.0, double(AudioPk))) : -140.0;

        bool bVideoPipeOk = true;
        if (GOfflineVideoPipeCapturer)
        {
            const TourCapture::FVideoCaptureStats PipeStats = GOfflineVideoPipeCapturer->Finalize();
            GOfflineVideoPipeCapturer.Reset();
            bVideoPipeOk = PipeStats.bSucceeded && (PipeStats.FramesWritten == OfflineMovieFrameIndex);
        }

        const bool bAllPassed = bStopReasonSuccess && bVideoPipeOk;
        UE_LOG(LogTemp, Display,
            TEXT("TOUR SHOWCASE CAPTURE %s laps=%d focusCar=%d focusRank=%d focusLapTime=%.3fs raceTime=%.3fs frames=%d audioFrames=%llu audioDur=%.3fs audioRmsDb=%.1f audioPeakDb=%.1f"),
            bAllPassed ? TEXT("PASS") : (bStopReasonSuccess ? TEXT("PIPE_FAIL") : TEXT("TIMEOUT")),
            FocusLaps, FocusIdx, FocusRank, FocusLapTime, GetRaceElapsedSeconds(),
            OfflineMovieFrameIndex, static_cast<unsigned long long>(AudioFrames),
            AudioDurS, AudioRmsDb, AudioPkDb);

        FinalizeOfflineCapture();
        FPlatformMisc::RequestExitWithStatus(false, bAllPassed ? 0 : 1);
        return;
    }

    if (bHasVideoPipe && !GUsingNullRHI)
    {
        SWindow* TargetWindow = (GEngine && GEngine->GameViewport && GEngine->GameViewport->GetWindow().IsValid())
            ? GEngine->GameViewport->GetWindow().Get()
            : nullptr;
        GOfflineVideoPipeCapturer->RequestCaptureFrame(OfflineMovieFrameIndex, TargetWindow);
        ++OfflineMovieFrameIndex;
    }
    else if (bOfflineMovieCaptureEnabled && !OfflineMovieFramesDir.IsEmpty() && !GUsingNullRHI)
    {
        const FString FramePath = OfflineMovieFramesDir / FString::Printf(TEXT("MovieFrame%05d.png"), OfflineMovieFrameIndex);
        FScreenshotRequest::RequestScreenshot(FramePath, /*bInShowUI=*/true, /*bAddUniqueSuffix=*/false);
        ++OfflineMovieFrameIndex;
    }

    if (bHasAudioCapture)
    {
        OfflineAudioCapturer->CaptureVideoFrame(double(Dt));
    }
}

void ATourDriver::FinalizeOfflineCapture()
{
    if (GOfflineVideoPipeCapturer)
    {
        GOfflineVideoPipeCapturer->Finalize();
        GOfflineVideoPipeCapturer.Reset();
    }
    GOfflineCaptureMaxFrames = 0;

    if (OfflineAudioCapturer)
    {
        const FString WavPathCopy = OfflineAudioCapturer->GetWavPath();
        const uint64 WrittenFrames = OfflineAudioCapturer->GetWrittenFrames();
        const double DurSec = OfflineAudioCapturer->GetDurationSeconds();
        const double RmsLin = OfflineAudioCapturer->GetRmsLinear();
        const double RmsDb = (RmsLin > 1.e-7) ? (20.0 * FMath::LogX(10.0, RmsLin)) : -140.0;
        const float PeakLin = OfflineAudioCapturer->GetPeakAbs();
        const double PeakDb = (PeakLin > 1.e-7f) ? (20.0 * FMath::LogX(10.0, double(PeakLin))) : -140.0;
        const bool bClosed = OfflineAudioCapturer->Close();
        UE_LOG(LogTemp, Display,
            TEXT("TOUR CAPTURE AUDIO WAV closed=%d path=%s samples=%llu dur=%.3fs rmsDb=%.1f peakDb=%.1f"),
            bClosed ? 1 : 0, *WavPathCopy, static_cast<unsigned long long>(WrittenFrames), DurSec, RmsDb, PeakDb);
        OfflineAudioCapturer.Reset();
    }
    bOfflineMovieCaptureEnabled = false;
}
