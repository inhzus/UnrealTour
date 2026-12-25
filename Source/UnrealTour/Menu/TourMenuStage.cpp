#include "TourMenuStage.h"
#include "TourMenuModel.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Rendering/TourLookDev.h"
#include "ProceduralMeshComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Components/SceneComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "ContentStreaming.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Algo/BinarySearch.h"

namespace
{
    void UploadSection(UProceduralMeshComponent* Component, int32 Section, const TourMenu::FMeshSection& Mesh)
    {
        if (!Component || Mesh.Positions.IsEmpty() || Mesh.Indices.IsEmpty()) return;
        TArray<FColor> Colors;
        Colors.Reserve(Mesh.Colors.Num());
        for (const FLinearColor& C : Mesh.Colors) Colors.Add(C.ToFColor(false));
        Component->CreateMeshSection(Section, Mesh.Positions, Mesh.Indices, Mesh.Normals, Mesh.UVs, Colors,
            Mesh.Tangents, false);
    }

    void AddDisc(TourMenu::FMeshSection& Mesh, double Radius, double CenterZ, const FLinearColor& Color, int32 Sides)
    {
        const int32 Center = Mesh.AddVertex(FVector(0, 0, CenterZ), FVector::UpVector, Color);
        TArray<int32> Ring;
        for (int32 I = 0; I < Sides; ++I)
        {
            const double A = 2. * UE_DOUBLE_PI * I / Sides;
            Ring.Add(Mesh.AddVertex(FVector(FMath::Cos(A) * Radius, FMath::Sin(A) * Radius, CenterZ),
                FVector::UpVector, Color));
        }
        for (int32 I = 0; I < Sides; ++I) Mesh.TriFacing(Center, Ring[I], Ring[(I + 1) % Sides], FVector::UpVector);
    }

    void AddFlatRing(TourMenu::FMeshSection& Mesh, double Inner, double Outer, double Z, const FLinearColor& Color, int32 Sides)
    {
        for (int32 I = 0; I < Sides; ++I)
        {
            const double A0 = 2. * UE_DOUBLE_PI * I / Sides;
            const double A1 = 2. * UE_DOUBLE_PI * (I + 1) / Sides;
            const int32 V0 = Mesh.AddVertex(FVector(FMath::Cos(A0) * Inner, FMath::Sin(A0) * Inner, Z), FVector::UpVector, Color);
            const int32 V1 = Mesh.AddVertex(FVector(FMath::Cos(A0) * Outer, FMath::Sin(A0) * Outer, Z), FVector::UpVector, Color);
            const int32 V2 = Mesh.AddVertex(FVector(FMath::Cos(A1) * Outer, FMath::Sin(A1) * Outer, Z), FVector::UpVector, Color);
            const int32 V3 = Mesh.AddVertex(FVector(FMath::Cos(A1) * Inner, FMath::Sin(A1) * Inner, Z), FVector::UpVector, Color);
            Mesh.QuadFacing(V0, V1, V2, V3, FVector::UpVector);
        }
    }
}

ATourMenuStage::ATourMenuStage()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    SetRootComponent(Root);

    auto MakeProcMesh = [this](const TCHAR* Name)
    {
        UProceduralMeshComponent* Mesh = CreateDefaultSubobject<UProceduralMeshComponent>(Name);
        Mesh->SetupAttachment(Root);
        Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetGenerateOverlapEvents(false);
        Mesh->SetCanEverAffectNavigation(false);
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->bUseAsyncCooking = false;
        return Mesh;
    };
    MapComp = MakeProcMesh(TEXT("TrackRelief"));
    PulseComp = MakeProcMesh(TEXT("LapPulse"));
    ShowroomComp = MakeProcMesh(TEXT("Showroom"));
    ShowroomComp->SetRelativeLocation(FVector(0, ShowroomOffsetY, 0));

    Capture = CreateDefaultSubobject<USceneCaptureComponent2D>(TEXT("ShowroomCapture"));
    Capture->SetupAttachment(Root);
    Capture->bCaptureEveryFrame = false;
    Capture->bCaptureOnMovement = false;
    Capture->bAlwaysPersistRenderingState = true;
    Capture->CaptureSource = ESceneCaptureSource::SCS_FinalColorLDR;
    Capture->FOVAngle = 42.f;
    // Keep the showroom preview cheap: sky light and direct sun still light
    // the car through the coachwork clear coat without a second Lumen pass.
    Capture->ShowFlags.SetLumenGlobalIllumination(false);
    Capture->ShowFlags.SetLumenReflections(false);
}

void ATourMenuStage::EndPlay(const EEndPlayReason::Type Reason)
{
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
    }
    Super::EndPlay(Reason);
}

UMaterialInstanceDynamic* ATourMenuStage::MakeCarMaterial(const FLinearColor& Color, float Roughness, float Metallic,
                                                          float Specular, float ClearCoat, float CoatRoughness, float Glow)
{
    UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Car.M_Car"));
    if (!Base) Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    if (!Base) return nullptr;
    UMaterialInstanceDynamic* Mid = UMaterialInstanceDynamic::Create(Base, this);
    Mid->SetVectorParameterValue(TEXT("Color"), Color);
    Mid->SetScalarParameterValue(TEXT("VertexTint"), 1.f);
    Mid->SetScalarParameterValue(TEXT("Roughness"), Roughness);
    Mid->SetScalarParameterValue(TEXT("Metallic"), Metallic);
    Mid->SetScalarParameterValue(TEXT("Specular"), Specular);
    Mid->SetScalarParameterValue(TEXT("ClearCoat"), ClearCoat);
    Mid->SetScalarParameterValue(TEXT("CoatRoughness"), CoatRoughness);
    Mid->SetScalarParameterValue(TEXT("Glow"), Glow);
    return Mid;
}

bool ATourMenuStage::EnsureInitialized()
{
    if (bInitialized) return true;
    UWorld* World = GetWorld();
    if (!World) return false;
    bInitialized = true;
    const FLinearColor White(1.f, 1.f, 1.f, 1.f);
    MatGround = MakeCarMaterial(White, 0.86f, 0.0f, 0.24f, 0.0f, 0.08f, 0.0f);
    MatRoad = MakeCarMaterial(White, 0.30f, 0.35f, 0.62f, 0.55f, 0.05f, 0.0f);
    MatKerbs = MakeCarMaterial(White, 0.32f, 0.05f, 0.50f, 0.35f, 0.07f, 0.15f);
    MatLines = MakeCarMaterial(White, 0.30f, 0.10f, 0.60f, 0.40f, 0.06f, 2.4f);
    MatAccents = MakeCarMaterial(White, 0.24f, 0.85f, 0.60f, 0.50f, 0.06f, 0.15f);
    MatPulse = MakeCarMaterial(White, 0.20f, 0.10f, 0.60f, 0.40f, 0.06f, 9.0f);
    MatShowroomFloor = MakeCarMaterial(White, 0.57f, 0.16f, 0.13f, 0.10f, 0.07f, 0.0f);
    MatShowroomWall = MakeCarMaterial(White, 0.90f, 0.0f, 0.03f, 0.0f, 0.08f, 0.0f);
    MatShowroomGlow = MakeCarMaterial(White, 0.30f, 0.10f, 0.60f, 0.30f, 0.06f, 3.2f);

    BuildShowroom();

    PreviewTarget = NewObject<UTextureRenderTarget2D>(this, TEXT("MenuShowroomRT"));
    PreviewTarget->RenderTargetFormat = RTF_RGBA8;
    PreviewTarget->ClearColor = FLinearColor(0.004f, 0.006f, 0.012f, 1.f);
    PreviewTarget->bAutoGenerateMips = false;
    PreviewTarget->InitAutoFormat(PreviewWidth, PreviewHeight);
    PreviewTarget->UpdateResourceImmediate(true);
    Capture->TextureTarget = PreviewTarget;
    FTourLookDev::ConfigureCameraPostProcess(Capture->PostProcessSettings);
    Capture->PostProcessBlendWeight = 1.f;

    // Front-left three-quarter showroom camera looking at the car's mid-height.
    const FVector CarTargetLocal(0, ShowroomOffsetY, 58);
    const FVector CamLocal(610, ShowroomOffsetY - 530, 185);
    const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
    Capture->SetRelativeLocationAndRotation(CamLocal, Look);
    PreviewLocation = GetActorLocation() + FVector(0, ShowroomOffsetY, 50.5);

    return true;
}

void ATourMenuStage::BuildShowroom()
{
    ShowroomComp->ClearAllMeshSections();
    TourMenu::FMeshSection Floor, Glow, Wall;
    // Glossy dark-graphite showroom turntable floor with subtle studio accent rings.
    AddDisc(Floor, 1460., 0., FLinearColor(0.010f, 0.012f, 0.018f, 1.f), 72);
    AddFlatRing(Glow, 438., 442., 0.06, FLinearColor(0.14f, 0.17f, 0.22f, 1.f), 96);
    AddFlatRing(Glow, 492., 494., 0.06, FLinearColor(0.24f, 0.11f, 0.03f, 1.f), 96);
    // Cylindrical studio backdrop with a smooth deep-slate horizon gradient
    // and subtle atmospheric accent slits (no harsh stark white bars).
    const int32 Sides = 72;
    const double WallR = 1450.;
    const double ZLow = -4., ZHigh = 1250.;
    const FLinearColor WallLow(0.022f, 0.028f, 0.042f, 1.f);
    const FLinearColor WallHigh(0.005f, 0.007f, 0.012f, 1.f);
    for (int32 I = 0; I < Sides; ++I)
    {
        const double A0 = 2. * UE_DOUBLE_PI * I / Sides, A1 = 2. * UE_DOUBLE_PI * (I + 1) / Sides;
        const double Am = (A0 + A1) * 0.5;
        const FVector Inward(-FMath::Cos(Am), -FMath::Sin(Am), 0.);
        const FVector B0(FMath::Cos(A0) * WallR, FMath::Sin(A0) * WallR, ZLow);
        const FVector B1(FMath::Cos(A1) * WallR, FMath::Sin(A1) * WallR, ZLow);
        const FVector T1(FMath::Cos(A1) * WallR, FMath::Sin(A1) * WallR, ZHigh);
        const FVector T0(FMath::Cos(A0) * WallR, FMath::Sin(A0) * WallR, ZHigh);
        const int32 V0 = Wall.AddVertex(B0, Inward, WallLow);
        const int32 V1 = Wall.AddVertex(B1, Inward, WallLow);
        const int32 V2 = Wall.AddVertex(T1, Inward, WallHigh);
        const int32 V3 = Wall.AddVertex(T0, Inward, WallHigh);
        Wall.QuadFacing(V0, V1, V2, V3, Inward);
        // Subtle architectural studio rim slits flanking the car.
        if (I == 23 || I == 32)
        {
            const double Half = 0.0022;
            const double R = WallR - 8.;
            const FLinearColor SlitLow(0.065f, 0.085f, 0.125f, 1.f);
            const FLinearColor SlitHigh(0.012f, 0.016f, 0.024f, 1.f);
            const FVector A(FMath::Cos(Am - Half) * R, FMath::Sin(Am - Half) * R, 0.);
            const FVector B(FMath::Cos(Am + Half) * R, FMath::Sin(Am + Half) * R, 0.);
            const FVector C(FMath::Cos(Am + Half) * R, FMath::Sin(Am + Half) * R, 860.);
            const FVector D(FMath::Cos(Am - Half) * R, FMath::Sin(Am - Half) * R, 860.);
            const int32 V4 = Glow.AddVertex(A, Inward, SlitLow);
            const int32 V5 = Glow.AddVertex(B, Inward, SlitLow);
            const int32 V6 = Glow.AddVertex(C, Inward, SlitHigh);
            const int32 V7 = Glow.AddVertex(D, Inward, SlitHigh);
            Glow.QuadFacing(V4, V5, V6, V7, Inward);
        }
    }
    UploadSection(ShowroomComp, 0, Floor);
    UploadSection(ShowroomComp, 1, Glow);
    UploadSection(ShowroomComp, 2, Wall);
    ShowroomComp->SetMaterial(0, MatShowroomFloor);
    ShowroomComp->SetMaterial(1, MatShowroomGlow);
    ShowroomComp->SetMaterial(2, MatShowroomWall);
}

void ATourMenuStage::UploadMap()
{
    MapComp->ClearAllMeshSections();
    UploadSection(MapComp, 0, MapMesh.Ground);
    UploadSection(MapComp, 1, MapMesh.Road);
    UploadSection(MapComp, 2, MapMesh.Kerbs);
    UploadSection(MapComp, 3, MapMesh.Lines);
    UploadSection(MapComp, 4, MapMesh.Accents);
    MapComp->SetMaterial(0, MatGround);
    MapComp->SetMaterial(1, MatRoad);
    MapComp->SetMaterial(2, MatKerbs);
    MapComp->SetMaterial(3, MatLines);
    MapComp->SetMaterial(4, MatAccents);
    PulseComp->ClearAllMeshSections();
    bPulseCreated = false;
}

void ATourMenuStage::EnsurePreviewCar(const TourMenu::FVehicleEntry& Vehicle)
{
    if (!GetWorld()) return;
    if (PreviewCar && PreviewVehicleId == Vehicle.Id) return;
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
        PreviewVehicleId.Reset();
    }
    const TourVehicleRegistry::FVehicleEntry* RegEntry = TourVehicleRegistry::Find(Vehicle.RegistryId);
    const FTransform SpawnTx(FRotator(0, PreviewYaw, 0), PreviewLocation);
    PreviewCar = GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SpawnTx,
        this, nullptr, ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (!PreviewCar) return;
    PreviewCar->SetRequestedVehicle(RegEntry);
    PreviewCar->FinishSpawning(SpawnTx);
    PreviewVehicleId = Vehicle.Id;
    const FTourWheelLayout& Layout = PreviewCar->Layout();
    for (int32 I = 0; I < 4; ++I)
        PreviewCar->SetWheelPose(I, I < 2 ? 14.f : 0.f, 0.f, Layout.Hub(I));
    PreviewCar->SetBrakeIntensity(0.f);
    FTourLookDev::AttachCarGroundingShadow(PreviewCar);
    if (Capture)
    {
        const auto& Loaded = PreviewCar->Vehicle();
        const double Scale = Loaded.CameraScale > 0. ? Loaded.CameraScale : 1.;
        const FVector CarTargetLocal(Loaded.BodyCentreCm * 0.35, ShowroomOffsetY, 58. * Scale);
        const FVector CamLocal(610. * Scale, ShowroomOffsetY - 530. * Scale, 185. * Scale);
        const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
        Capture->SetRelativeLocationAndRotation(CamLocal, Look);
    }
    bForceCapture = true;
}

void ATourMenuStage::ApplyPaint(const TourMenu::FPaintVariant& Paint)
{
    if (PreviewCar)
        PreviewCar->SetPaintVariant(Paint.Color, Paint.Metallic, Paint.Roughness, Paint.Coat, Paint.CoatRoughness);
}

void ATourMenuStage::ApplyState(const TourMenu::FMenuState& State)
{
    if (!EnsureInitialized()) return;
    View = State.MapView;

    const TourMenu::FTrackEntry& TrackEntry = TourMenu::GetTrack(State);
    if (BuiltTrackId != TrackEntry.Id || BuiltVariation != State.Variation)
    {
        TourMenu::FTrackVisualData Visual;
        if (TourMenu::BuildTrackVisualData(TrackEntry, Visual))
        {
            MapMesh = TourMenu::BuildTrackMapMesh(Visual);
            UploadMap();
            BuiltTrackId = TrackEntry.Id;
            BuiltVariation = State.Variation;
            ++RebuildCount;
            bCameraInit = false;
        }
    }

    const TourMenu::FVehicleEntry& Vehicle = TourMenu::GetVehicle(State);
    const TourMenu::FPaintVariant& Paint = TourMenu::GetPaint(State);
    EnsurePreviewCar(Vehicle);
    if (AppliedVehicle != State.Vehicle || AppliedPaint != State.Paint || AppliedPaintId != Paint.Id)
    {
        ApplyPaint(Paint);
        bForceCapture = true;
        AppliedVehicle = State.Vehicle;
        AppliedPaint = State.Paint;
        AppliedPaintId = Paint.Id;
    }
}

void ATourMenuStage::TickCamera(float Dt)
{
    // Target camera presets. All are smooth functions of the stage clock.
    float TargetPitch = -66.f, TargetYaw = 0.f, TargetZoom = 1.02f;
    switch (View)
    {
        case TourMenu::EMapView::TopDown:
            TargetPitch = -86.f;
            TargetYaw = 20.f * FMath::Sin(float(StageClock) * 0.16f);
            TargetZoom = 1.03f + 0.012f * FMath::Sin(float(StageClock) * 0.45f);
            break;
        case TourMenu::EMapView::Cinematic:
            TargetPitch = -53.f;
            TargetYaw = -34.f + 34.f * FMath::Sin(float(StageClock) * 0.20f);
            TargetZoom = 0.86f + 0.018f * FMath::Sin(float(StageClock) * 0.37f);
            break;
        default: // Orbit: slow continuous turntable, subtle breathing zoom.
            TargetPitch = -66.f;
            TargetYaw = FMath::Fmod(float(StageClock) * 4.2f, 360.f);
            TargetZoom = 1.02f + 0.022f * FMath::Sin(float(StageClock) * 0.33f);
            break;
    }
    if (!bCameraInit || GIsAutomationTesting || FParse::Param(FCommandLine::Get(),TEXT("TourMenuCapture")))
    {
        CurYaw = FRotator::NormalizeAxis(TargetYaw);
        CurPitch = TargetPitch;
        CurZoom = TargetZoom;
        bCameraInit = true;
        return;
    }
    const float Blend = 1.f - FMath::Exp(-Dt * 2.6f);
    CurPitch = FMath::Lerp(CurPitch, TargetPitch, Blend);
    CurZoom = FMath::Lerp(CurZoom, TargetZoom, Blend);
    const float Delta = FMath::FindDeltaAngleDegrees(CurYaw, TargetYaw);
    CurYaw = FRotator::NormalizeAxis(CurYaw + Delta * Blend);
}

void ATourMenuStage::UpdatePulse()
{
    if (!PulseComp || !MatPulse || MapMesh.PulsePath.Num() < 3) return;
    constexpr int32 Quads = 28;
    constexpr int32 Stride = Quads + 1;
    TArray<FVector> Verts; Verts.SetNumUninitialized(Stride * 2);
    TArray<FVector> Normals; Normals.SetNumUninitialized(Stride * 2);
    TArray<FVector2D> UVs; UVs.SetNumUninitialized(Stride * 2);
    TArray<FColor> Colors; Colors.SetNumUninitialized(Stride * 2);
    TArray<FProcMeshTangent> Tangents; Tangents.SetNumUninitialized(Stride * 2);
    const TArray<float>& Arc = MapMesh.PulseArc;
    const float TotalArc = Arc.Last();
    if (TotalArc <= 0.f) return;
    const float Phase = FMath::Fmod(float(StageClock) * TotalArc / 16.f, TotalArc);
    const float Length = MapMesh.PulseLength;
    const int32 PathN = MapMesh.PulsePath.Num() - 1;
    for (int32 J = 0; J < Stride; ++J)
    {
        const float U = float(J) / Quads;
        const float A = FMath::Fmod(Phase + Length * U, TotalArc);
        int32 Seg = Algo::UpperBound(Arc, A) - 1;
        Seg = FMath::Clamp(Seg, 0, PathN - 1);
        const float Span = FMath::Max(1.e-4f, Arc[Seg + 1] - Arc[Seg]);
        const float T = FMath::Clamp((A - Arc[Seg]) / Span, 0.f, 1.f);
        const FVector P = FMath::Lerp(MapMesh.PulsePath[Seg], MapMesh.PulsePath[Seg + 1], double(T));
        const float BaseWidth = FMath::Lerp(MapMesh.PulseWidths[Seg], MapMesh.PulseWidths[Seg + 1], T);
        FVector Along = (MapMesh.PulsePath[Seg + 1] - MapMesh.PulsePath[Seg]).GetSafeNormal2D();
        if (Along.IsNearlyZero()) Along = FVector(1, 0, 0);
        const FVector Side(-Along.Y, Along.X, 0.);
        const float Envelope = FMath::Pow(FMath::Max(0.f, FMath::Sin(UE_DOUBLE_PI * U)), 0.55f);
        const float Brightness = FMath::Pow(FMath::Max(0.f, FMath::Sin(UE_DOUBLE_PI * U)), 1.2f);
        const FVector Center = P + FVector(0, 0, 1.4);
        const float HalfWidth = BaseWidth * Envelope;
        const FLinearColor Linear(1.0f * Brightness, 0.86f * Brightness, 0.55f * Brightness, 1.f);
        const FColor Color = Linear.ToFColor(false);
        for (int32 K = 0; K < 2; ++K)
        {
            const int32 Index = J * 2 + K;
            Verts[Index] = Center + Side * (K == 0 ? -HalfWidth : HalfWidth);
            Normals[Index] = FVector::UpVector;
            UVs[Index] = FVector2D(U, float(K));
            Colors[Index] = Color;
            Tangents[Index] = FProcMeshTangent(Along, false);
        }
    }
    if (!bPulseCreated)
    {
        PulseIndices.Reset();
        for (int32 J = 0; J < Quads; ++J)
        {
            const int32 A = J * 2, B = J * 2 + 1, C = (J + 1) * 2 + 1, D = (J + 1) * 2;
            PulseIndices.Append({A, B, C, A, C, D});
        }
        PulseComp->CreateMeshSection(0, Verts, PulseIndices, Normals, UVs, Colors, Tangents, false);
        PulseComp->SetMaterial(0, MatPulse);
        bPulseCreated = true;
    }
    else
    {
        PulseComp->UpdateMeshSection(0, Verts, Normals, UVs, Colors, Tangents);
    }
}

void ATourMenuStage::Tick(float Dt)
{
    Super::Tick(Dt);
    if (!EnsureInitialized()) return;
    StageClock += Dt;
    if (PreviewCar)
    {
        PreviewYaw = FMath::Fmod(PreviewYaw + Dt * 16.f, 360.f);
        PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
    }
    TickCamera(Dt);
    UpdatePulse();
    // The showroom turntable turns slowly; 30 Hz capture halves its cost while
    // keeping the preview smooth. State changes force an immediate refresh.
    if (Capture && PreviewTarget && bCaptureEnabled)
    {
        // The player camera is over the circuit map. Stream the livery
        // for the separate turntable view, including its small sponsor text.
        if (PreviewCar && PreviewCar->IsGT3())
            IStreamingManager::Get().AddViewInformation(Capture->GetComponentLocation(), PreviewWidth,
                PreviewWidth / FMath::Tan(FMath::DegreesToRadians(Capture->FOVAngle * .5f)),
                1.f, false, 0.f, PreviewCar, GetWorld());
        if (bForceCapture || (CaptureFrame % 2) == 0)
        {
            Capture->CaptureScene();
            bForceCapture = false;
        }
    }
    ++CaptureFrame;
}

void ATourMenuStage::GetCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                                   float& OutOrthoWidth, float& OutNear, float& OutFar, bool bTrackPage) const
{
    const float Aspect = FMath::Max(0.5f, AspectRatio);
    OutRotation = FRotator(CurPitch, CurYaw+(bTrackPage?90.f:0.f), 0.f);
    const FRotationMatrix Frame(OutRotation);
    const FVector Right=Frame.GetUnitAxis(EAxis::Y), Up=Frame.GetUnitAxis(EAxis::Z);
    // Project the surveyed route, including its relief, into the rotating camera plane.
    FBox2D Bounds(ForceInit);
    for (const FVector& P : MapMesh.PulsePath)
        Bounds+=FVector2D(P|Right,P|Up);
    if (!Bounds.bIsValid) Bounds=FBox2D(FVector2D(-900,-750),FVector2D(900,750));
    const FVector2D Center=Bounds.GetCenter(), Size=Bounds.GetSize();
    const float LogicalW=FMath::Max(1600.f,900.f*Aspect);
    const float Width=bTrackPage?1034.f:660.f, Height=bTrackPage?470.f:610.f;
    const float Zoom=FMath::Clamp(CurZoom,0.86f,1.06f);
    const double Units=FMath::Max(Size.X/Width,Size.Y/Height)*1.29/Zoom;
    OutOrthoWidth=LogicalW*Units;
    const FVector Target=GetActorLocation()+Right*(Center.X-(bTrackPage?223.:0.)*Units)
        +Up*(Center.Y-(bTrackPage?53.:0.)*Units);
    OutLocation=Target-OutRotation.Vector()*3200.f;
    OutNear=1.f;
    OutFar=12000.f;
}
