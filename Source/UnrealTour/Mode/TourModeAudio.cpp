#include "../TourMode.h"
#include "../Audio/TourAudioComponent.h"
#include "../Audio/TourAudioCollision.h"
#include "../Audio/TourAudioTireProfile.h"
#include "../Audio/TourMenuBgm.h"
#include "../Audio/TourAudioSpatial.h"
#include "../Rendering/TourExhaustBackfire.h"
#include "../Track/CircuitVerge.h"
#include "../Rendering/TourWeatherSubsystem.h"
#include "../Track/TourCircuitSurvey.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/Physics/TourBrakeHardware.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/Physics/TourVehicle.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "TextureResource.h"

namespace TourAudio
{
static_assert(static_cast<uint8>(TourSound::EShiftPhase::None) == static_cast<uint8>(TourUltra::EShiftAudioPhase::None),
    "TourSound::EShiftPhase::None must match TourUltra::EShiftAudioPhase::None");
static_assert(static_cast<uint8>(TourSound::EShiftPhase::UpshiftCut) == static_cast<uint8>(TourUltra::EShiftAudioPhase::UpshiftCut),
    "TourSound::EShiftPhase::UpshiftCut must match TourUltra::EShiftAudioPhase::UpshiftCut");
static_assert(static_cast<uint8>(TourSound::EShiftPhase::UpshiftEngage) == static_cast<uint8>(TourUltra::EShiftAudioPhase::UpshiftEngage),
    "TourSound::EShiftPhase::UpshiftEngage must match TourUltra::EShiftAudioPhase::UpshiftEngage");
static_assert(static_cast<uint8>(TourSound::EShiftPhase::DownshiftBlip) == static_cast<uint8>(TourUltra::EShiftAudioPhase::DownshiftBlip),
    "TourSound::EShiftPhase::DownshiftBlip must match TourUltra::EShiftAudioPhase::DownshiftBlip");
static_assert(static_cast<uint8>(TourSound::EShiftPhase::DownshiftSync) == static_cast<uint8>(TourUltra::EShiftAudioPhase::DownshiftSync),
    "TourSound::EShiftPhase::DownshiftSync must match TourUltra::EShiftAudioPhase::DownshiftSync");

// Read-only cached 2-bit surface lookup extracted once per track from ATourTrack's
// 2048x2048 GroundMask distance-field texture (built from FVenueGroundMask / FSpaGroundMask).
// Distinguishes real paved asphalt runoffs (0), grass/verge (1), and gravel traps (2)
// without touching any track/physics code or doing per-frame texture locks.
struct FGroundMaskAudioSurfaceCache
{
    static constexpr uint8 SurfPaved  = 0u;
    static constexpr uint8 SurfGrass  = 1u;
    static constexpr uint8 SurfGravel = 2u;

    TWeakObjectPtr<const UTexture2D> SourceTex;
    int32 SizeX = 0;
    int32 SizeY = 0;
    double MinX = 0.0;
    double MinY = 0.0;
    double InvSpanX = 0.0;
    double InvSpanY = 0.0;
    TArray<uint8> Packed2Bit; // 4 texels per byte -> 1.0 MB at 2048x2048
    bool bValid = false;

    static constexpr uint8 ClassifyGroundMaskTexel(const FColor& C)
    {
        // Item 206 Fix 3: tighten gravel edge sampling (C.B <= 2u) and strictly prefer
        // SurfPaved on paved runoff adjacent to gravel traps (C.R <= 2u && C.B > 2u).
        if (C.R <= 2u && C.B > 2u)
            return SurfPaved;
        if (C.B <= 2u)
            return SurfGravel;
        if (C.R <= 8u)
            return SurfPaved;
        return SurfGrass;
    }

    void RefreshForTrack(const ATourTrack* Track)
    {
        const UTexture2D* Tex = Track ? Track->GetGroundMaskTexture() : nullptr;
        if (!Tex)
        {
            if (bValid)
            {
                SourceTex.Reset();
                Packed2Bit.Reset();
                bValid = false;
            }
            return;
        }
        if (bValid && SourceTex.Get() == Tex)
            return;

        SourceTex = Tex;
        bValid = false;
        Packed2Bit.Reset();

        const FTexturePlatformData* PlatformData = Tex->GetPlatformData();
        if (!PlatformData || PlatformData->Mips.IsEmpty())
            return;

        const FTexture2DMipMap& Mip = PlatformData->Mips[0];
        const int32 W = Mip.SizeX;
        const int32 H = Mip.SizeY;
        const int64 ExpectedBytes = int64(W) * int64(H) * int64(sizeof(FColor));
        if (W <= 0 || H <= 0 || Mip.BulkData.GetBulkDataSize() < ExpectedBytes)
            return;

        const FColor* Pixels = static_cast<const FColor*>(Mip.BulkData.LockReadOnly());
        if (!Pixels)
            return;

        // Read data-driven GroundMask bounds directly from ATourTrack (100% track-agnostic).
        const FLinearColor Bounds = Track->GetGroundMaskBounds();
        if (Bounds.B > 0.f && Bounds.A > 0.f)
        {
            MinX = double(Bounds.R);
            MinY = double(Bounds.G);
            InvSpanX = double(Bounds.B);
            InvSpanY = double(Bounds.A);
        }
        else
        {
            const FLinearColor FallbackBounds = TourCircuit::FVenueGroundMask::DistanceTextureBounds();
            MinX = double(FallbackBounds.R);
            MinY = double(FallbackBounds.G);
            InvSpanX = double(FallbackBounds.B);
            InvSpanY = double(FallbackBounds.A);
        }

        SizeX = W;
        SizeY = H;
        const int64 NumTexels = int64(W) * int64(H);
        Packed2Bit.SetNumZeroed(int32((NumTexels + 3) / 4));

        // Channel mapping from CreateDistanceTexture:
        //   R = DistBorder / 16m (0 on Road | FlagPaved | FlagGravel)
        //   B = DistGravel / 12m (0 on FlagGravel)
        //   A = DistGrass  / 32m (0 on Grass)
        for (int64 Idx = 0; Idx < NumTexels; ++Idx)
        {
            const uint8 Code = ClassifyGroundMaskTexel(Pixels[Idx]);
            Packed2Bit[int32(Idx >> 2)] |= uint8(Code << ((Idx & 3) * 2));
        }
        Mip.BulkData.Unlock();
        bValid = true;
    }

    bool SampleSurface(double WorldXCm, double WorldYCm, uint8& OutCode) const
    {
        if (!bValid || SizeX <= 0 || SizeY <= 0)
            return false;
        const double U = (WorldXCm - MinX) * InvSpanX;
        const double V = (WorldYCm - MinY) * InvSpanY;
        if (U < 0.0 || U > 1.0 || V < 0.0 || V > 1.0)
            return false;
        const int32 Tx = FMath::Clamp(FMath::FloorToInt(U * double(SizeX)), 0, SizeX - 1);
        const int32 Ty = FMath::Clamp(FMath::FloorToInt(V * double(SizeY)), 0, SizeY - 1);
        const int64 Idx = int64(Ty) * int64(SizeX) + int64(Tx);
        OutCode = (Packed2Bit[int32(Idx >> 2)] >> ((Idx & 3) * 2)) & 0x3u;
        return true;
    }
};

static FGroundMaskAudioSurfaceCache& GetGroundMaskAudioCache()
{
    static FGroundMaskAudioSurfaceCache Cache;
    return Cache;
}

static TourSound::ECircuitAcousticId ToCircuitAcousticId(TourTrackRegistry::ETourCircuitId CircuitId)
{
    switch (CircuitId)
    {
    case TourTrackRegistry::ETourCircuitId::SilverstoneGP:     return TourSound::ECircuitAcousticId::SilverstoneAirfield;
    case TourTrackRegistry::ETourCircuitId::SpaFrancorchamps:  return TourSound::ECircuitAcousticId::SpaArdennesValley;
    case TourTrackRegistry::ETourCircuitId::SuzukaGP:          return TourSound::ECircuitAcousticId::SuzukaCoastalBowl;
    case TourTrackRegistry::ETourCircuitId::MonzaGP:           return TourSound::ECircuitAcousticId::MonzaRoyalPark;
    default:                                                   return TourSound::ECircuitAcousticId::Generic;
    }
}

// Audio 3.0 Wave 3.0B Pillar 5: Zero-raycast deterministic analytic geometric occlusion
// (hill crests via FRoute midpoint elevation, Suzuka figure-8 overpass/underpass vertical separation,
// pit-wall lateral shielding, and intervening pack car-body cone masking; 0 UE traces, 0 heap allocs).
static float ComputeRivalGeometricOcclusion(
    const FVector& ListenerPosCm,
    const FVector& RivalPosCm,
    const TourDrive::FRoute& Route,
    int32 HintEdge,
    const TourSound::FFrame& ListenerSound,
    const TArrayView<const FVector>& OtherCarPositionsCm,
    int32 SelfOtherIdx)
{
    const FVector DeltaCm = RivalPosCm - ListenerPosCm;
    const double DistCm = DeltaCm.Size();
    if (!FMath::IsFinite(DistCm) || DistCm < 250.0)
        return 0.f;

    const double DistXYM = FVector2D(DeltaCm.X, DeltaCm.Y).Size() * 0.01;
    const double AbsDeltaZM = FMath::Abs(DeltaCm.Z) * 0.01;

    // 1) Track Crest / Hill Elevation Occlusion (midpoint route elevation rising above line-of-sight)
    float CrestOccl = 0.f;
    if (DistXYM > 18.0 && DistXYM < 165.0 && Route.Length > 0.0 && !Route.Points.IsEmpty() && Route.ElevationsCm.Num() == Route.Points.Num())
    {
        const FVector MidPosCm = 0.5 * (ListenerPosCm + RivalPosCm);
        const TourDrive::FProjection MidProj = Route.Project3D(MidPosCm, HintEdge);
        if (MidProj.Distance < 3000.0 && MidProj.Edge >= 0 && MidProj.Edge < Route.ElevationsCm.Num())
        {
            const double CrestRiseM = (Route.ElevationsCm[MidProj.Edge] - MidPosCm.Z) * 0.01;
            if (CrestRiseM > 1.1)
            {
                CrestOccl = float(FMath::SmoothStep(1.1, 4.5, CrestRiseM)) * 0.72f;
            }
        }
    }

    // 2) Suzuka 3D Figure-8 Overpass / Underpass Deck Occlusion
    float OverpassOccl = 0.f;
    if (Route.Survey.IsValid() && Route.Survey->Crossover.bActive && AbsDeltaZM > 4.2 && DistXYM < 65.0)
    {
        const float VertW = float(FMath::SmoothStep(4.2, 6.5, AbsDeltaZM));
        const float HorizW = 1.f - float(FMath::SmoothStep(18.0, 65.0, DistXYM));
        OverpassOccl = VertW * HorizW * 0.68f;
    }

    // 3) Concrete Pit-Wall / Close Lateral Barrier Shielding
    float WallOccl = 0.f;
    if (ListenerSound.ZoneWallWeight > 0.40f && ListenerSound.WallDistanceM < 5.0f && DistXYM > 8.0)
    {
        const bool bWallLeft = (ListenerSound.LeftWallDistanceM >= 0.f && ListenerSound.LeftWallDistanceM < 5.0f);
        const bool bWallRight = (ListenerSound.RightWallDistanceM >= 0.f && ListenerSound.RightWallDistanceM < 5.0f);
        if ((bWallLeft || bWallRight) && Route.Length > 0.0 && !Route.Points.IsEmpty())
        {
            const TourDrive::FProjection LProj = Route.Project3D(ListenerPosCm, HintEdge);
            const FVector2D TrackRight(-LProj.Tangent.Y, LProj.Tangent.X);
            const double RelLatM = (FVector2D(DeltaCm.X, DeltaCm.Y) | TrackRight) * 0.01;
            if (bWallLeft && RelLatM < -double(ListenerSound.LeftWallDistanceM) - 0.5)
            {
                const double BeyondM = (-RelLatM) - double(ListenerSound.LeftWallDistanceM);
                WallOccl = float(FMath::SmoothStep(0.5, 3.5, BeyondM)) * 0.62f * ListenerSound.ZoneWallWeight;
            }
            else if (bWallRight && RelLatM > double(ListenerSound.RightWallDistanceM) + 0.5)
            {
                const double BeyondM = RelLatM - double(ListenerSound.RightWallDistanceM);
                WallOccl = float(FMath::SmoothStep(0.5, 3.5, BeyondM)) * 0.62f * ListenerSound.ZoneWallWeight;
            }
        }
    }

    // 4) Intervening Pack Car-Body Acoustic Cone Masking (cars directly between listener and rival)
    float CarBodyOccl = 0.f;
    if (DistCm > 1000.0 && OtherCarPositionsCm.Num() > 1)
    {
        const FVector Dir = DeltaCm / DistCm;
        for (int32 J = 0; J < OtherCarPositionsCm.Num(); ++J)
        {
            if (J == SelfOtherIdx) continue;
            const FVector ToOther = OtherCarPositionsCm[J] - ListenerPosCm;
            const double ProjCm = ToOther | Dir;
            if (ProjCm <= 250.0 || ProjCm >= DistCm - 250.0) continue;
            const FVector Perp = ToOther - Dir * ProjCm;
            if (FMath::Abs(Perp.Z) < 140.0 && (Perp.X * Perp.X + Perp.Y * Perp.Y) < (165.0 * 165.0))
            {
                CarBodyOccl += 0.24f;
                if (CarBodyOccl >= 0.55f) { CarBodyOccl = 0.55f; break; }
            }
        }
    }

    const float Unoccluded = (1.f - CrestOccl) * (1.f - OverpassOccl) * (1.f - WallOccl) * (1.f - CarBodyOccl);
    return FMath::Clamp(1.f - Unoccluded, 0.f, 0.92f);
}

// Audio 3.0 Wave 3.0A Pillar 2: Unified read-only 1D-station + L/R barrier acoustic geometry query
// (supports simultaneous continuous multi-zone blend weights AND independent TV camera queries at CamPos).
static void QueryTrackAcousticGeometry(
    const TourDrive::FRoute& Route,
    int32 HintEdge,
    const FVector& QueryPosCm,
    const FQuat& QueryQuat,
    double KnownStationM,
    TourSound::ECircuitAcousticId CircuitId,
    TourSound::FFrame& Sound)
{
    Sound.UnderpassReverbBoost = 0.f;
    Sound.UnderpassAttackSec = TourSound::UnderpassReverbEnvelopeSec;
    Sound.UnderpassReleaseSec = TourSound::UnderpassReverbEnvelopeSec;
    Sound.WallMaxDistM = TourSound::WallSlapbackMaxDistM;
    Sound.WallReflScale = 1.f;
    Sound.SpatialZone = TourSound::ESpatialZoneKind::Open;
    Sound.bHasMultiZoneWeights = 1u;
    Sound.ZoneWallWeight = 0.f;
    Sound.ZoneGrandstandWeight = 0.f;
    Sound.ZoneForestWeight = 0.f;
    Sound.ZoneUnderpassWeight = 0.f;
    Sound.ZoneValleyWeight = (CircuitId == TourSound::ECircuitAcousticId::SpaArdennesValley) ? 0.36f
        : ((CircuitId == TourSound::ECircuitAcousticId::SuzukaCoastalBowl) ? 0.16f : 0.f);

    bool bZoneForcedUnderpassWall = false;
    bool bZoneConcretePitWall = false;
    bool bZoneTightBarrier = false;
    bool bZoneGrandstand = false;
    bool bZoneForestCorridor = false;
    float ZoneForcedWallDistM = 0.f;
    int8 ZoneWallSide = 0;

    TourDrive::FProjection Proj = {};
    const bool bHasRoutePts = (Route.Length > 0. && !Route.Points.IsEmpty());
    if (bHasRoutePts)
    {
        Proj = Route.Project3D(QueryPosCm, HintEdge);
    }

    double StationM = KnownStationM;
    if (StationM < 0.0 && bHasRoutePts)
    {
        StationM = Proj.Along * 0.01;
    }

    if (Route.Survey.IsValid())
    {
        const double LengthM = Route.Survey->LengthCm * 0.01;
        if (LengthM > 1.0 && StationM >= 0.0)
        {
            StationM = FMath::Fmod(StationM, LengthM);
            if (StationM < 0.0) StationM += LengthM;
        }

        if (Route.Survey->Crossover.bActive && StationM >= 0.0)
        {
            const TourCircuit::FCrossoverZone& Cross = Route.Survey->Crossover;
            if (StationM >= Cross.UnderpassStartM && StationM <= Cross.UnderpassEndM)
            {
                Sound.UnderpassReverbBoost = TourSound::UnderpassReverbBoostMax;
                bZoneForcedUnderpassWall = true;
                ZoneForcedWallDistM = 2.2f;
                Sound.ZoneUnderpassWeight = 1.f;
            }
        }

        auto EvalAcousticZoneList = [&](const TArray<TourCircuit::FAcousticZone>& Zones)
        {
            for (int32 ZIdx = 0; ZIdx < Zones.Num(); ++ZIdx)
            {
                const TourCircuit::FAcousticZone& Z = Zones[ZIdx];
                const bool bInside = (Z.StartM <= Z.EndM)
                    ? (StationM >= Z.StartM && StationM <= Z.EndM)
                    : (StationM >= Z.StartM || StationM <= Z.EndM);
                if (!bInside) continue;

                // Soft edge feathering over 12 m at zone entry/exit so transitions never pop.
                double DistEdgeM = 999.0;
                if (Z.StartM <= Z.EndM)
                {
                    DistEdgeM = FMath::Min(StationM - Z.StartM, Z.EndM - StationM);
                }
                else
                {
                    const double DStart = (StationM >= Z.StartM) ? (StationM - Z.StartM) : (StationM + FMath::Max(LengthM, 1.0) - Z.StartM);
                    const double DEnd   = (StationM <= Z.EndM)   ? (Z.EndM - StationM)   : (Z.EndM + FMath::Max(LengthM, 1.0) - StationM);
                    DistEdgeM = FMath::Min(DStart, DEnd);
                }
                const float EdgeW = float(FMath::Clamp(FMath::SmoothStep(0.0, 12.0, DistEdgeM), 0.25, 1.0));

                if (Z.ReverbBoost > Sound.UnderpassReverbBoost)
                {
                    Sound.UnderpassReverbBoost = FMath::Clamp(Z.ReverbBoost, 0.f, TourSound::UnderpassReverbBoostMax);
                    if (Z.AttackSec > 0.005f) Sound.UnderpassAttackSec = FMath::Clamp(Z.AttackSec, 0.005f, 1.0f);
                    if (Z.ReleaseSec > 0.005f) Sound.UnderpassReleaseSec = FMath::Clamp(Z.ReleaseSec, 0.005f, 1.0f);
                }
                if (Z.MaxSlapDistM > Sound.WallMaxDistM)
                {
                    Sound.WallMaxDistM = FMath::Clamp(Z.MaxSlapDistM, TourSound::WallSlapbackMaxDistM, 12.0f);
                }
                if (Z.Kind == TourCircuit::EAcousticZoneKind::UnderpassBridge)
                {
                    bZoneForcedUnderpassWall = true;
                    const float ForcedM = (Z.ForcedWallDistM > 0.25f) ? Z.ForcedWallDistM : 2.2f;
                    ZoneForcedWallDistM = (ZoneForcedWallDistM > 0.f) ? FMath::Min(ZoneForcedWallDistM, ForcedM) : ForcedM;
                    Sound.WallReflScale = FMath::Max(Sound.WallReflScale, 1.15f);
                    Sound.ZoneUnderpassWeight = FMath::Max(Sound.ZoneUnderpassWeight, EdgeW);
                }
                else if (Z.Kind == TourCircuit::EAcousticZoneKind::ConcretePitWall)
                {
                    bZoneConcretePitWall = true;
                    ZoneWallSide = Z.WallSide;
                    Sound.WallReflScale = FMath::Max(Sound.WallReflScale, 1.20f);
                    Sound.ZoneWallWeight = FMath::Max(Sound.ZoneWallWeight, EdgeW);
                }
                else if (Z.Kind == TourCircuit::EAcousticZoneKind::TightBarrierCanyon)
                {
                    bZoneTightBarrier = true;
                    Sound.WallReflScale = FMath::Max(Sound.WallReflScale, 1.10f);
                    Sound.ZoneWallWeight = FMath::Max(Sound.ZoneWallWeight, 0.85f * EdgeW);
                }
                else if (Z.Kind == TourCircuit::EAcousticZoneKind::Grandstand)
                {
                    bZoneGrandstand = true;
                    if (Z.WallSide != 0) ZoneWallSide = Z.WallSide;
                    Sound.WallReflScale = FMath::Max(Sound.WallReflScale, 1.12f);
                    Sound.ZoneGrandstandWeight = FMath::Max(Sound.ZoneGrandstandWeight, EdgeW);
                }
                else if (Z.Kind == TourCircuit::EAcousticZoneKind::ForestCorridor)
                {
                    bZoneForestCorridor = true;
                    Sound.ZoneForestWeight = FMath::Max(Sound.ZoneForestWeight, EdgeW);
                    if (CircuitId == TourSound::ECircuitAcousticId::SpaArdennesValley)
                    {
                        Sound.ZoneValleyWeight = FMath::Max(Sound.ZoneValleyWeight, 0.55f * EdgeW);
                    }
                }
            }
        };
        if (StationM >= 0.0)
        {
            EvalAcousticZoneList(Route.Survey->AcousticZones);
            EvalAcousticZoneList(Route.Survey->AmbientAcousticZones);
        }
    }

    Sound.WallDistanceM = 100.f;
    Sound.WallPan = 0.f;
    Sound.LeftWallDistanceM = 100.f;
    Sound.RightWallDistanceM = 100.f;
    if (bHasRoutePts)
    {
        const FVector2D TrackRight(-Proj.Tangent.Y, Proj.Tangent.X);
        const double SignedLatCm = (FVector2D(QueryPosCm.X, QueryPosCm.Y) - Proj.Point) | TrackRight;
        constexpr double CarHalfWidthCm = 100.0;
        const double LeftClearM  = FMath::Max(0.25, (Route.WallAtEdge(Proj.Edge, 0) + SignedLatCm - CarHalfWidthCm) * 0.01);
        const double RightClearM = FMath::Max(0.25, (Route.WallAtEdge(Proj.Edge, 1) - SignedLatCm - CarHalfWidthCm) * 0.01);
        const FVector Fwd = QueryQuat.GetAxisX();
        const bool bForwardHeading = ((FVector2D(Fwd.X, Fwd.Y) | Proj.Tangent) >= 0.0);
        if (FMath::IsFinite(LeftClearM) && FMath::IsFinite(RightClearM))
        {
            Sound.LeftWallDistanceM  = float(FMath::Clamp(bForwardHeading ? LeftClearM  : RightClearM, 0.25, 100.0));
            Sound.RightWallDistanceM = float(FMath::Clamp(bForwardHeading ? RightClearM : LeftClearM,  0.25, 100.0));
        }
        double ChosenClearM = FMath::Min(LeftClearM, RightClearM);
        float RawWallSide = (LeftClearM <= RightClearM) ? -1.f : 1.f;
        if (ZoneWallSide > 0 && RightClearM < double(Sound.WallMaxDistM) && LeftClearM >= double(TourSound::WallSlapbackMaxDistM))
        {
            ChosenClearM = RightClearM;
            RawWallSide = 1.f;
        }
        else if (ZoneWallSide < 0 && LeftClearM < double(Sound.WallMaxDistM) && RightClearM >= double(TourSound::WallSlapbackMaxDistM))
        {
            ChosenClearM = LeftClearM;
            RawWallSide = -1.f;
        }
        if (FMath::IsFinite(ChosenClearM))
        {
            Sound.WallDistanceM = float(FMath::Clamp(ChosenClearM, 0.25, 100.0));
            const float HeadingSign = bForwardHeading ? 1.f : -1.f;
            const float Asym = float(FMath::Clamp(FMath::Abs(RightClearM - LeftClearM) / 3.0, 0.0, 1.0));
            Sound.WallPan = FMath::Clamp(RawWallSide * HeadingSign * Asym, -1.f, 1.f);
            if (Sound.WallDistanceM < Sound.WallMaxDistM)
            {
                const float ProxW = FMath::Clamp(1.f - Sound.WallDistanceM / FMath::Max(Sound.WallMaxDistM, 1.f), 0.f, 1.f);
                Sound.ZoneWallWeight = FMath::Max(Sound.ZoneWallWeight, ProxW * 0.80f);
            }
        }
    }
    if (bZoneForcedUnderpassWall && ZoneForcedWallDistM > 0.f)
    {
        Sound.WallDistanceM = FMath::Min(Sound.WallDistanceM, ZoneForcedWallDistM);
        Sound.LeftWallDistanceM = FMath::Min(Sound.LeftWallDistanceM, ZoneForcedWallDistM);
        Sound.RightWallDistanceM = FMath::Min(Sound.RightWallDistanceM, ZoneForcedWallDistM);
        Sound.WallPan *= 0.25f;
    }

    // Legacy single-enum SpatialZone preserved for backward compatibility with existing tests/telemetry.
    if (bZoneForcedUnderpassWall || Sound.UnderpassReverbBoost >= 0.16f)
    {
        Sound.SpatialZone = TourSound::ESpatialZoneKind::UnderpassBridge;
    }
    else if (bZoneConcretePitWall)
    {
        Sound.SpatialZone = (Sound.WallDistanceM <= 4.5f)
            ? TourSound::ESpatialZoneKind::ConcreteWall
            : TourSound::ESpatialZoneKind::Grandstand;
    }
    else if (bZoneGrandstand)
    {
        Sound.SpatialZone = TourSound::ESpatialZoneKind::Grandstand;
    }
    else if (bZoneForestCorridor)
    {
        Sound.SpatialZone = TourSound::ESpatialZoneKind::ForestCorridor;
    }
    else if (bZoneTightBarrier || Sound.WallDistanceM < Sound.WallMaxDistM)
    {
        Sound.SpatialZone = TourSound::ESpatialZoneKind::ArmcoBarrier;
    }
    else
    {
        Sound.SpatialZone = TourSound::ESpatialZoneKind::Open;
    }
}
}

void ATourDriver::InitDriveAudio()
{
    const bool bAudioDisabledCli = FParse::Param(FCommandLine::Get(), TEXT("NoTourAudio"));
    if (!bPhoto && !bParticipantCar && !GIsEditor && !bAudioDisabledCli)
    {
        FString CaptureWavPath;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourCaptureAudioWav="), CaptureWavPath, false) && !CaptureWavPath.IsEmpty())
        {
            const FString FullWavPath = FPaths::IsRelative(CaptureWavPath)
                ? (FPaths::ProjectDir() / CaptureWavPath)
                : CaptureWavPath;
            OfflineAudioCapturer = MakeUnique<TourSound::FOfflineWavCapturer>();
            if (OfflineAudioCapturer->Open(FullWavPath, TourSound::FOfflineWavCapturer::DefaultSampleRate))
            {
                UE_LOG(LogTemp, Display, TEXT("TOUR CAPTURE AUDIO WAV opened: %s (%d Hz stereo 16-bit PCM)"),
                    *FullWavPath, OfflineAudioCapturer->GetSampleRate());
            }
            else
            {
                UE_LOG(LogTemp, Warning, TEXT("TOUR CAPTURE AUDIO WAV failed to open: %s"), *FullWavPath);
                OfflineAudioCapturer.Reset();
            }
        }
    }

    if (bPhoto || !GetWorld() || !GetWorld()->GetAudioDeviceRaw() || bAudioDisabledCli)
        return;
    DriveSound = NewObject<UTourAudioComponent>(this);
    DriveSound->SetupAttachment(Chassis);
    DriveSound->RegisterComponent();
    DriveSound->Start();
}

void ATourDriver::StartMenuBgm()
{
    if (bParticipantCar || bPhoto || !GetWorld() || !GetWorld()->GetAudioDeviceRaw()
        || FParse::Param(FCommandLine::Get(), TEXT("NoTourAudio")))
    {
        return;
    }

    TourSound::FMenuBgmTrack::StartAsyncPrewarm();

    const bool bNewlyCreated = (MenuBgm == nullptr);
    if (bNewlyCreated)
    {
        MenuBgm = NewObject<UTourMenuBgmComponent>(this);
        MenuBgm->SetupAttachment(Chassis);
        MenuBgm->RegisterComponent();
    }

    bMenuBgmActive = true;
    MenuBgmFadeOutElapsed = 0.0;
    if (bNewlyCreated || MenuBgm->IsFullySilent())
    {
        MenuBgm->ResetPlayback();
    }
    MenuBgm->PublishFromCvars(true);
    if (!MenuBgm->IsPlaying())
    {
        MenuBgm->Start();
    }
}

void ATourDriver::FadeOutMenuBgm()
{
    bMenuBgmActive = false;
    MenuBgmFadeOutElapsed = 0.0;
    if (MenuBgm)
    {
        MenuBgm->PublishFromCvars(false);
    }
}

void ATourDriver::StopMenuBgmImmediate()
{
    bMenuBgmActive = false;
    MenuBgmFadeOutElapsed = 0.0;
    if (MenuBgm)
    {
        MenuBgm->Publish(false, 0.0f, 0.0f);
        MenuBgm->Stop();
        MenuBgm->DestroyComponent();
        MenuBgm = nullptr;
    }
}

void ATourDriver::UpdateMenuBgm(float Dt)
{
    if (!MenuBgm) return;

    const bool bWantActive = bMenu && bMenuBgmActive && !bMenuStartTransitionPending;
    if (bWantActive)
    {
        MenuBgmFadeOutElapsed = 0.0;
        // Live-preview Draft Master/MenuMusic sliders while Settings is open inside the menu.
        const bool bPreviewDraft = IsSettingsOpen() && SettingsMenu.bDirty &&
            (!FMath::IsNearlyEqual(SettingsMenu.Draft.MasterVolume, Settings.MasterVolume, 1.e-6) ||
             !FMath::IsNearlyEqual(SettingsMenu.Draft.MenuMusicVolume, Settings.MenuMusicVolume, 1.e-6));
        MenuBgm->PublishFromCvars(true, bPreviewDraft,
            float(SettingsMenu.Draft.MasterVolume), float(SettingsMenu.Draft.MenuMusicVolume));
        return;
    }

    // Smoothly fade out to exact 0.0 when launching into a race / on-track session, then tear down.
    MenuBgm->PublishFromCvars(false);
    const double StepDt = (Dt > 0.f && FMath::IsFinite(Dt)) ? double(Dt) : (1.0 / 60.0);
    MenuBgmFadeOutElapsed += StepDt;
    if (MenuBgm->IsFullySilent() || MenuBgmFadeOutElapsed >= (double(TourSound::FMenuBgmVoice::FadeOutSeconds) + 0.35))
    {
        StopMenuBgmImmediate();
    }
}

void ATourDriver::BuildCarSoundFrame(TourSound::FFrame& Sound) const
{
    Sound.Profile = TourSound::ToAudioVehicleProfile(Vehicle().AudioProfile);
    Sound.SpeedKph = Speed;
    Sound.Gear = Instruments.Gear;
    Sound.Rpm = Instruments.Rpm;
    Sound.RedlineRpm = Instruments.DisplayRedline;
    Sound.Throttle = ThrottleInput;
    Sound.ForwardG = Instruments.LongitudinalG;
    Sound.bPhysicsGearbox = bGT3;
    Sound.PhysicsShiftCut = bGT3 ? float(FMath::Clamp(1. - Powertrain.ShiftCut, 0., 1.)) : 0.f;
    Sound.PhysicsBlip = bGT3 ? float(Powertrain.ShiftBlip) : 0.f;
    Sound.bPhysicsLimiter = bGT3 && Powertrain.bLimiterActive;
    // Wave 1: Wire authoritative physics TurboBoostNorm directly into audio (0 on NA/EV, live [0..1] on TT GT3).
    if (bGT3)
    {
        if (TireState.Profile.bTurbocharged)
        {
            Sound.TurboBoost = bUltra
                ? float(FMath::Clamp(FMath::IsFinite(Powertrain.TurboBoostNorm) ? Powertrain.TurboBoostNorm : 0., 0., 1.))
                : -1.f;
        }
        else
        {
            Sound.TurboBoost = 0.f;
        }
    }
    else
    {
        Sound.TurboBoost = 0.f;
    }

    // Wave 0 GT3 960 Hz powertrain telemetry & exhaust backfire event bridge
    // (strictly GT3 ICE; Xiaomi SU7 Ultra EV retains downward-compatible defaults untouched).
    if (bGT3 && bUltra)
    {
        const double SafePeakTorqueNm = FMath::Max(
            FMath::IsFinite(TireState.Profile.PeakTorqueNm) ? TireState.Profile.PeakTorqueNm : 554.0,
            100.0);
        const double CombTorqueNm = FMath::IsFinite(Powertrain.TorqueNm[0]) ? Powertrain.TorqueNm[0] : 0.0;
        const double SignedDrvNm = FMath::IsFinite(Powertrain.SignedDrivelineTorqueNm) ? Powertrain.SignedDrivelineTorqueNm : 0.0;
        Sound.EngineTorqueNorm = float(FMath::Clamp(CombTorqueNm / SafePeakTorqueNm, 0.0, 1.0));
        Sound.SignedDrivelineTorqueNorm = float(FMath::Clamp(SignedDrvNm / SafePeakTorqueNm, -1.0, 1.0));
        Sound.EngineThrottleActual = float(FMath::Clamp(
            FMath::IsFinite(Powertrain.EngineThrottleActual) ? Powertrain.EngineThrottleActual : double(ThrottleInput),
            0.0, 1.0));
        Sound.ClutchEngagement = float(FMath::Clamp(
            FMath::IsFinite(Powertrain.ClutchEngagement) ? Powertrain.ClutchEngagement : 1.0,
            0.0, 1.0));
        Sound.ShaftRpm = float(FMath::Max(
            FMath::IsFinite(Powertrain.ShaftRpm) ? Powertrain.ShaftRpm : 0.0,
            0.0));
        Sound.RpmRatePerSec = float(FMath::Clamp(
            FMath::IsFinite(Powertrain.RpmRatePerSec) ? Powertrain.RpmRatePerSec : 0.0,
            -250000.0, 250000.0));
        Sound.ShiftPhase = Powertrain.ShiftPhase;
        Sound.ShiftPhaseProgress = float(FMath::Clamp(
            FMath::IsFinite(Powertrain.ShiftPhaseProgress) ? double(Powertrain.ShiftPhaseProgress) : 0.0,
            0.0, 1.0));
        Sound.ShiftEventCounter = Powertrain.ShiftEventCounter;
        Sound.bTcIgnitionCutPulse = Powertrain.bAssistTcIgnitionCutPulse ? 1u : 0u;
        Sound.TcDriveCut = float(FMath::Clamp(
            FMath::IsFinite(Powertrain.AssistDriveCut) ? Powertrain.AssistDriveCut : 0.0,
            0.0, 1.0));
        // Audio 1.3 Pillar 1: Read-only Physics 1.4 Zener elastic driveline ODE & chassis torsional stiffness bridge.
        Sound.DrivelineTwistRad = float(FMath::Clamp(
            FMath::IsFinite(TireState.DrivelineTorsion.TwistRad) ? TireState.DrivelineTorsion.TwistRad : 0.0,
            -0.6, 0.6));
        Sound.DrivelineTwistVelRadS = float(FMath::Clamp(
            FMath::IsFinite(TireState.DrivelineTorsion.TwistVelRadS) ? TireState.DrivelineTorsion.TwistVelRadS : 0.0,
            -35.0, 35.0));
        const double StiffNmPerDeg = TourVehicle::FSuspensionSpec::ForVehicle(TireState.Profile.VehicleId).ChassisTorsionalStiffnessNmPerDeg;
        Sound.ChassisStiffnessNorm = float(FMath::Clamp(
            (FMath::IsFinite(StiffNmPerDeg) && StiffNmPerDeg > 1000.0) ? (StiffNmPerDeg / 35000.0) : 0.0,
            0.0, 2.5));
    }
    else
    {
        Sound.EngineTorqueNorm = -1.f;
        Sound.SignedDrivelineTorqueNorm = 0.f;
        Sound.EngineThrottleActual = -1.f;
        Sound.ClutchEngagement = 1.f;
        Sound.ShaftRpm = 0.f;
        Sound.RpmRatePerSec = 0.f;
        Sound.ShiftPhase = 0u;
        Sound.ShiftPhaseProgress = 0.f;
        Sound.ShiftEventCounter = 0u;
        Sound.bTcIgnitionCutPulse = 0u;
        Sound.TcDriveCut = 0.f;
        Sound.DrivelineTwistRad = 0.f;
        Sound.DrivelineTwistVelRadS = 0.f;
        Sound.ChassisStiffnessNorm = 0.f;
    }

    if (bGT3 && Body)
    {
        if (const UTourExhaustBackfireComponent* BackfireComp = Body->GetExhaustBackfireComponent())
        {
            Sound.BackfireEventId = BackfireComp->GetBackfireEventId();
            Sound.BackfireTriggerKind = static_cast<uint8>(BackfireComp->GetLastBackfireTriggerKind());
            Sound.BackfireIntensity = BackfireComp->GetLastBackfireIntensity();
            const float RawHeat = BackfireComp->GetExhaustHeat();
            Sound.ExhaustHeat = FMath::IsFinite(RawHeat) ? FMath::Clamp(RawHeat, 0.f, 1.f) : -1.f;
        }
        else
        {
            Sound.BackfireEventId = 0u;
            Sound.BackfireTriggerKind = 0u;
            Sound.BackfireIntensity = 0.f;
            Sound.ExhaustHeat = -1.f;
        }
    }
    else
    {
        Sound.BackfireEventId = 0u;
        Sound.BackfireTriggerKind = 0u;
        Sound.BackfireIntensity = 0.f;
        Sound.ExhaustHeat = -1.f;
    }

    // Audio 3.0 Wave 3.0A Pillar 2: Circuit-aware 4-venue acoustic ID & continuous multi-zone geometry query
    // (O(K <= 6), zero raycasts, preserves 100% Monza/Spa/Suzuka/Silverstone compatibility).
    Sound.CircuitAcousticId = TourAudio::ToCircuitAcousticId(ActiveTrackId());
    Sound.OverheadTrafficRumble = 0.f;
    Sound.GrandstandCrowdExcite = 0.f;
    const FVector WallCarPosCm = Chassis ? Chassis->GetComponentLocation() : GetActorLocation();
    const FQuat WallCarQuat = Chassis ? Chassis->GetComponentQuat() : GetActorQuat();
    double CarStationM = -1.0;
    if (Route.Survey.IsValid())
    {
        const double LengthM = Route.Survey->LengthCm * 0.01;
        CarStationM = Lap.Previous * 0.01;
        if (LengthM > 1.0)
        {
            CarStationM = FMath::Fmod(CarStationM, LengthM);
            if (CarStationM < 0.0) CarStationM += LengthM;
        }
    }
    TourAudio::QueryTrackAcousticGeometry(
        Route, LastRoadEdge, WallCarPosCm, WallCarQuat, CarStationM, Sound.CircuitAcousticId, Sound);
    if (!bGT3)
    {
        const double MeanMotorRpm = (FMath::Abs(Powertrain.Rpm[0]) + FMath::Abs(Powertrain.Rpm[1]) + FMath::Abs(Powertrain.Rpm[2])) / 3.;
        if (IsStartHoldActive())
        {
            const float PrechargeRpm = (MeanMotorRpm > 1.0)
                ? float(MeanMotorRpm)
                : float(FMath::Clamp(ThrottleInput, 0.f, 1.f) * 12000.f);
            Sound.MotorRpm = PrechargeRpm;
            Sound.MotorLoad = float(FMath::Clamp(ThrottleInput * 0.78f, 0.f, 1.f));
            Sound.RegenLoad = 0.f;
        }
        else
        {
            Sound.MotorRpm = float(MeanMotorRpm);
            Sound.MotorLoad = float(FMath::Clamp(Powertrain.DriveW / TourUltra::FSpec::PeakW, 0., 1.));
            Sound.RegenLoad = float(FMath::Clamp(Powertrain.RegenW / TourUltra::FSpec::PeakRegenW, 0., 1.));
        }
    }

    // Read-only Physics & Real-Surface Telemetry Bridge (Stage 2 Tire/Brake & Stage 3 Underbody/Scrape DSP).
    // Populates per-wheel tire, slip, MF6.2 3-zone/flash thermal, wetness, real GroundMask/PatchInfo
    // surface classification (paved runoff vs grass vs gravel vs kerb), per-wheel brake hydraulics/torque/
    // disc-temp/ABS-valve, and FloorBottomingForceN without modifying any physics state.
    TourSound::FWheelTelemetry& WTel = Sound.Wheel;
    WTel = {};
    auto FiniteOr = [](double V, float Fallback) -> float
    {
        return FMath::IsFinite(V) ? float(V) : Fallback;
    };

    // Prefer ATourTrack's already-built lock-free FGroundSurfaceGrid (0 ms, zero 4.19M-texel
    // Frame-1 GroundMaskTexture lock/scan!). Fall back to FGroundMaskAudioSurfaceCache only if
    // a synthetic test track omits GroundSurfaceGrid.
    const TourCircuit::FGroundSurfaceGrid* DirectSurfaceGrid =
        IsValid(Circuit) ? Circuit->GetGroundSurfaceGrid().Get() : nullptr;
    const bool bHasDirectGrid = (DirectSurfaceGrid && DirectSurfaceGrid->IsValid());
    TourAudio::FGroundMaskAudioSurfaceCache& SurfaceCache = TourAudio::GetGroundMaskAudioCache();
    if (!bHasDirectGrid)
    {
        SurfaceCache.RefreshForTrack(Circuit.Get());
    }

    const TourVehicleRegistry::FVehicleEntry& Veh = Vehicle();
    const float StaticTotalN = float(FMath::Max(Veh.MassKg, 800.0) * 9.81);
    const float StaticFrontShare = FMath::Clamp(float(Veh.StaticFrontShare), 0.30f, 0.70f);
    const float NominalFrontN = 0.5f * StaticTotalN * StaticFrontShare;
    const float NominalRearN  = 0.5f * StaticTotalN * (1.f - StaticFrontShare);

    const FVector CarPosCm = Chassis ? Chassis->GetComponentLocation() : GetActorLocation();
    const FQuat CarQuat = Chassis ? Chassis->GetComponentQuat() : GetActorQuat();

    // Wave 2E + Item 458 M8: Dynamic rain soundscape snapshot, dynamic gust wind & subtle distant thunder roll.
    const FTourWeatherRuntimeTelemetry& Wx = Instruments.Weather;
    Sound.RainIntensity = Wx.bValid ? FMath::Clamp(Wx.RainIntensity, 0.f, 1.f) : 0.f;
    Sound.TrackWetnessGlobal = Wx.bValid ? FMath::Clamp(Wx.TrackWetness, 0.f, 1.f) : 0.f;
    Sound.RainWindSpeedMps = (Sound.RainIntensity > 1e-4f) ? FMath::Lerp(2.5f, 14.0f, Sound.RainIntensity) : 0.f;
    Sound.ThunderEventId = 0u;
    Sound.ThunderIntensity = 0.f;
    Sound.ThunderPan = 0.f;
    Sound.DraftSprayExposure = 0.f;
    Sound.WindGustAlpha = 0.f;
    // Audio 2.0 Wave 2.0-A: All-weather read-only wind field, relative airspeed, crosswind & live air density bridge.
    FVector AmbientWindWorldMps = FVector::ZeroVector;
    if (const UWorld* AudioWorld = GetWorld())
    {
        if (const UTourWeatherSubsystem* WxSub = AudioWorld->GetSubsystem<UTourWeatherSubsystem>())
        {
            const TourWeather::FTourWeatherVisualState& WxVis = WxSub->GetVisualState();
            if (FMath::IsFinite(WxVis.WindVelocityMps.X) && FMath::IsFinite(WxVis.WindVelocityMps.Y))
            {
                AmbientWindWorldMps = FVector(double(WxVis.WindVelocityMps.X), double(WxVis.WindVelocityMps.Y), 0.0);
            }
            // Lift dry-weather zeroing gate: consume live WindGustAlpha in all weather conditions.
            Sound.WindGustAlpha = FMath::IsFinite(WxVis.WindGustAlpha)
                ? FMath::Clamp(WxVis.WindGustAlpha, 0.f, 1.f) : 0.f;
            if (Sound.RainIntensity > 1e-4f || Sound.TrackWetnessGlobal > 1e-4f)
            {
                Sound.DraftSprayExposure = FMath::IsFinite(WxVis.DraftSprayExposure)
                    ? FMath::Clamp(WxVis.DraftSprayExposure, 0.f, 1.f) : 0.f;
            }
            if (Sound.RainIntensity > 1e-4f)
            {
                Sound.RainWindSpeedMps = FMath::Clamp(WxVis.WindVelocityMps.Size2D() * 1.45f, 2.0f, 26.0f);
                Sound.ThunderEventId = WxVis.ThunderEventId;
                Sound.ThunderIntensity = WxVis.ThunderIntensity;
                Sound.ThunderPan = WxVis.ThunderPan;
            }
        }
    }
    {
        FVector CarVelWorldMps = Chassis ? (Chassis->GetPhysicsLinearVelocity() * 0.01) : (CarQuat.GetAxisX() * (Speed / 3.6));
        if (!FMath::IsFinite(CarVelWorldMps.X) || !FMath::IsFinite(CarVelWorldMps.Y))
            CarVelWorldMps = FVector::ZeroVector;
        const FVector RelAirWorldMps = CarVelWorldMps - AmbientWindWorldMps;
        Sound.RelativeAirSpeedMps = float(FMath::Clamp(RelAirWorldMps.Size2D(), 0.0, 140.0));
        const FVector CarRightVec = CarQuat.GetAxisY();
        Sound.AmbientCrosswindMps = float(FMath::Clamp(AmbientWindWorldMps | CarRightVec, -40.0, 40.0));
        const double LiveRho = (bGT3 && FMath::IsFinite(TireState.AeroAirDensityKgM3) && TireState.AeroAirDensityKgM3 > 0.5)
            ? TireState.AeroAirDensityKgM3
            : ((FMath::IsFinite(Wx.AirDensityKgM3) && Wx.AirDensityKgM3 > 0.5f) ? double(Wx.AirDensityKgM3) : 1.225);
        Sound.AirDensityRatio = float(FMath::Clamp(LiveRho / 1.225, 0.70, 1.25));
    }
    // Audio 2.0 Wave 2.0-A: Read-only Physics 1.6 TourDamage::FState bridge (0.0 when DamageMode == Off).
    if (TireState.DamageState.IsEnabled())
    {
        Sound.DamageFrontAero = FMath::Clamp(FiniteOr(TireState.DamageState.FrontAero, 0.f), 0.f, 1.f);
        Sound.DamageRearAero  = FMath::Clamp(FiniteOr(TireState.DamageState.RearAero, 0.f), 0.f, 1.f);
        for (int32 C = 0; C < TourSound::NumWheels; ++C)
        {
            Sound.DamageCornerSusp[C] = FMath::Clamp(FiniteOr(TireState.DamageState.CornerSusp[C], 0.f), 0.f, 1.f);
        }
    }
    else
    {
        Sound.DamageFrontAero = 0.f;
        Sound.DamageRearAero = 0.f;
        for (int32 C = 0; C < TourSound::NumWheels; ++C) Sound.DamageCornerSusp[C] = 0.f;
    }
    Sound.EgoRainOcclusion = Route.Survey.IsValid()
        ? FMath::Clamp(Route.Survey->QueryOverheadRainOcclusion(CarPosCm, CarStationM), 0.f, 1.f)
        : 0.f;
    Sound.ListenerRainOcclusion = Sound.EgoRainOcclusion;
    Sound.bTvBroadcast = 0u;
    Sound.bPerWheelWetnessAuthoritative = ContactSim.IsValid() ? 1u : 0u;

    if (IsValid(Circuit))
    {
        const double RibCm = Circuit->GetSurvey()->KerbStyle.RibPitchCm;
        if (FMath::IsFinite(RibCm) && RibCm > 10.0)
            WTel.KerbRibPitchM = FMath::Clamp(float(RibCm * 0.01), 0.25f, 1.50f);
    }

    const bool bWetMode = TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode;
    const bool bWetCompound = (ActiveTireCompound == ETourTireCompound::Wet) || bWetMode;
    WTel.CompoundKind = bWetCompound ? 2u : (bGT3 ? 0u : 1u);

    if (TireState.bBrakePackage)
    {
        WTel.BrakeDiscMaterial = static_cast<uint8>(TireState.BrakeControllerConfig.Hardware.Front.Disc.Material);
        WTel.MaxBrakeTorqueNm[0] = FMath::Max(FiniteOr(
            TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware, true), 3800.f), 500.f);
        WTel.MaxBrakeTorqueNm[1] = FMath::Max(FiniteOr(
            TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware, false), 2100.f), 500.f);
    }
    else
    {
        WTel.BrakeDiscMaterial = bGT3 ? 0u : 1u;
        WTel.MaxBrakeTorqueNm[0] = bGT3 ? 3800.f : 4500.f;
        WTel.MaxBrakeTorqueNm[1] = bGT3 ? 2100.f : 2400.f;
    }

    float MaxWetness = ContactSim.IsValid() ? 0.f : (bWetMode ? 1.f : Sound.TrackWetnessGlobal);
    float RealScrubSum = 0.f;
    float RealKerbSum = 0.f;

    const TourSlip::FWheelSlipVfxAudioState* SlipStates = GetWheelSlipStates();

    for (int32 I = 0; I < TourSound::NumWheels; ++I)
    {
        const TourUltra::FWheel& W = Powertrain.Wheel[I];
        const TourSlip::FWheelSlipVfxAudioState& SlipW = SlipStates[I];
        const bool bHasWave1ASlip = (SlipW.bSupported != 0)
            || (SlipW.FzN > 1.f)
            || (SlipW.VSlipTotalMps > 1e-4f)
            || (FMath::Abs(SlipW.WheelOmegaRad) > 1e-4f)
            || (SlipW.BurnoutIntensity > 1e-4f)
            || (SlipW.DriftIntensity > 1e-4f)
            || (SlipW.LockupIntensity > 1e-4f)
            || (SlipW.GravelDustIntensity > 1e-4f);

        WTel.NominalLoadN[I] = (I < 2) ? NominalFrontN : NominalRearN;
        const float CornerRadiusM = FMath::Clamp(float(TireState.Profile.WheelRadiusForCorner(I)), 0.20f, 0.55f);
        WTel.WheelRadiusM[I] = CornerRadiusM;

        float WheelWet = ContactSim.IsValid() ? 0.f : (bWetMode ? 1.f : Sound.TrackWetnessGlobal);
        int32 ResolvedSurf = 0;
        if (ContactSim)
        {
            const TourUltra::FContact& P = ContactSim->Patches[I];
            const TourContact::FContactPatchInfo& PatchInfo = ContactSim->PatchInfo[I];
            WTel.LoadN[I] = FMath::Max(FiniteOr(P.LoadN, 0.f), 0.f);
            WTel.SlipAngleRad[I] = FiniteOr(P.SlipAngleRad, 0.f);
            WTel.SuspTravelM[I] = FiniteOr(P.TravelM, 0.f);
            WTel.SuspVelMps[I] = FiniteOr(P.VcompMps, 0.f);
            WTel.BumpStopForceN[I] = FMath::Max(FiniteOr(P.BumpStopN, 0.f), 0.f);
            WTel.KerbFraction[I] = FMath::Clamp(FMath::Max(FiniteOr(P.KerbFraction, 0.f), FiniteOr(PatchInfo.KerbFraction, 0.f)), 0.f, 1.f);
            WTel.GrassFraction[I] = FMath::Clamp(FMath::Max(FiniteOr(P.GrassFraction, 0.f), FiniteOr(PatchInfo.GrassFraction, 0.f)), 0.f, 1.f);
            WTel.OffTrackFraction[I] = FMath::Clamp(FMath::Max(FiniteOr(P.OffTrackFraction, 0.f), FiniteOr(PatchInfo.OffTrackFraction, 0.f)), 0.f, 1.f);
            WTel.HeightRangeM[I] = FMath::Max(FiniteOr(PatchInfo.HeightRangeM, 0.f), 0.f);
            WheelWet = FMath::Clamp(FiniteOr(P.Wetness, 0.f), 0.f, 1.f);
            WTel.WheelWetness[I] = WheelWet;
            const float DepthMm = FMath::Max(FiniteOr(P.WaterDepthMm, 0.f), FiniteOr(W.WaterDepthMm, 0.f));
            WTel.WheelWaterDepthMm[I] = FMath::Clamp(DepthMm, 0.f, 15.f);
            WTel.WheelAquaplaneRatio[I] = FMath::Clamp(FiniteOr(W.HydroplaneFactor, 0.f), 0.f, 1.f);
            MaxWetness = FMath::Max(MaxWetness, WheelWet);

            // Real surface polygon classification (Item 206 Fix 3 + Wave 1B):
            // 1) Seamlessly prefer authoritative physics Wave 1A WheelSlipState[I].SurfaceKind when populated.
            // 2) Otherwise resolve ContactSim / tightened GroundMask while strictly requiring
            //    OffTrackFraction > 0.15f for gravel pebble-ping activation and never misclassifying
            //    paved runoff (SurfaceKind == 5) as gravel/grass.
            if (bHasWave1ASlip)
            {
                ResolvedSurf = int32(SlipW.SurfaceKind);
                WTel.KerbFraction[I] = FMath::Max(WTel.KerbFraction[I], FMath::Clamp(FiniteOr(SlipW.KerbFraction, 0.f), 0.f, 1.f));
                if (SlipW.SurfaceKind == TourSlip::ESurfaceKind::PavedRunoff)
                {
                    ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                    WTel.GravelFraction[I] = 0.f;
                    WTel.GrassFraction[I] = 0.f;
                }
                else if (SlipW.SurfaceKind == TourSlip::ESurfaceKind::Gravel)
                {
                    const bool bDeepGravel = (WTel.OffTrackFraction[I] > 0.15f) || (SlipW.GravelDustIntensity > 0.05f);
                    if (bDeepGravel)
                    {
                        ResolvedSurf = 4;
                        WTel.GravelFraction[I] = FMath::Clamp(1.f - WTel.KerbFraction[I], 0.f, 1.f);
                        WTel.GrassFraction[I] = 0.f;
                    }
                    else
                    {
                        ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                        WTel.GravelFraction[I] = 0.f;
                        WTel.GrassFraction[I] = 0.f;
                    }
                }
                else if (SlipW.SurfaceKind == TourSlip::ESurfaceKind::Grass)
                {
                    ResolvedSurf = 3;
                    WTel.GrassFraction[I] = FMath::Clamp(FMath::Max(WTel.GrassFraction[I], 1.f - WTel.KerbFraction[I]), 0.f, 1.f);
                    WTel.GravelFraction[I] = 0.f;
                }
                else if (SlipW.SurfaceKind == TourSlip::ESurfaceKind::Kerb)
                {
                    ResolvedSurf = 2;
                    WTel.GravelFraction[I] = 0.f;
                    WTel.GrassFraction[I] = 0.f;
                }
                else
                {
                    WTel.GravelFraction[I] = 0.f;
                    WTel.GrassFraction[I] = 0.f;
                }
            }
            else
            {
                ResolvedSurf = (P.SurfaceKind >= 0) ? P.SurfaceKind : ((PatchInfo.SurfaceKind >= 0) ? PatchInfo.SurfaceKind : (P.Asphalt ? 0 : 3));
                const bool bOnKerb = (WTel.KerbFraction[I] >= 0.35f) || (ResolvedSurf == 2);
                const bool bPavedRunoff = (ResolvedSurf == 5);
                const bool bBeyondRoadEdge = (ContactSim->Beyond[I] > 1.e-3) || !P.Asphalt || (ResolvedSurf == 3) || (ResolvedSurf == 4);

                if (bPavedRunoff)
                {
                    // Paved asphalt runoff apron -> clean asphalt audio (never grass/gravel).
                    ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                    WTel.GravelFraction[I] = 0.f;
                    WTel.GrassFraction[I] = 0.f;
                }
                else if (!bOnKerb && bBeyondRoadEdge && (bHasDirectGrid || SurfaceCache.bValid))
                {
                    const FVector WheelLocalCm(Veh.AxleX(I) * 100.0, Veh.AxleY(I) * 100.0, 0.0);
                    const FVector WheelWorldCm = CarPosCm + CarQuat.RotateVector(WheelLocalCm);
                    uint8 MaskCode = TourAudio::FGroundMaskAudioSurfaceCache::SurfGrass;
                    bool bSampled = false;
                    if (bHasDirectGrid)
                    {
                        uint8 GridCode = TourCircuit::FGroundSurfaceGrid::CodeGrass;
                        if (DirectSurfaceGrid->SampleCodeCm(WheelWorldCm.X, WheelWorldCm.Y, GridCode))
                        {
                            bSampled = true;
                            if (GridCode == TourCircuit::FGroundSurfaceGrid::CodeGravel)
                                MaskCode = TourAudio::FGroundMaskAudioSurfaceCache::SurfGravel;
                            else if (GridCode == TourCircuit::FGroundSurfaceGrid::CodePavedRunoff)
                                MaskCode = TourAudio::FGroundMaskAudioSurfaceCache::SurfPaved;
                            else
                                MaskCode = TourAudio::FGroundMaskAudioSurfaceCache::SurfGrass;
                        }
                    }
                    else
                    {
                        bSampled = SurfaceCache.SampleSurface(WheelWorldCm.X, WheelWorldCm.Y, MaskCode);
                    }
                    if (bSampled)
                    {
                        if (MaskCode == TourAudio::FGroundMaskAudioSurfaceCache::SurfGravel && WTel.OffTrackFraction[I] > 0.15f)
                        {
                            ResolvedSurf = 4; // TourTire::ESurface::Gravel
                            WTel.GravelFraction[I] = FMath::Clamp(1.f - WTel.KerbFraction[I], 0.f, 1.f);
                            WTel.GrassFraction[I] = 0.f;
                        }
                        else if (MaskCode == TourAudio::FGroundMaskAudioSurfaceCache::SurfPaved ||
                                 MaskCode == TourAudio::FGroundMaskAudioSurfaceCache::SurfGravel)
                        {
                            // Real paved asphalt runoff / pit lane or gravel edge with OffTrackFraction <= 0.15f ->
                            // plays clean asphalt, NEVER false gravel pebble pings!
                            ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                            WTel.GravelFraction[I] = 0.f;
                            WTel.GrassFraction[I] = 0.f;
                        }
                        else
                        {
                            ResolvedSurf = 3; // TourTire::ESurface::Grass
                            WTel.GrassFraction[I] = FMath::Clamp(FMath::Max(WTel.GrassFraction[I], 1.f - WTel.KerbFraction[I]), 0.f, 1.f);
                            WTel.GravelFraction[I] = 0.f;
                        }
                    }
                }
                else if (ResolvedSurf == 4)
                {
                    if (WTel.OffTrackFraction[I] > 0.15f)
                    {
                        WTel.GravelFraction[I] = FMath::Clamp(1.f - WTel.KerbFraction[I], 0.f, 1.f);
                        WTel.GrassFraction[I] = 0.f;
                    }
                    else
                    {
                        ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                        WTel.GravelFraction[I] = 0.f;
                        WTel.GrassFraction[I] = 0.f;
                    }
                }
                else if (ResolvedSurf == 0 || ResolvedSurf == 1)
                {
                    WTel.GravelFraction[I] = 0.f;
                    if (WTel.OffTrackFraction[I] < 0.05f)
                        WTel.GrassFraction[I] = 0.f;
                }
            }
            WTel.SurfaceKind[I] = int8(FMath::Clamp(ResolvedSurf, 0, 127));
        }

        // Signed longitudinal slip ratio (prefer measured wheel slip when wheel dynamics are active).
        const double SignedSlip = TireState.bWheelDynamics ? W.WheelSlipMeasured : W.SlipRatio;
        WTel.SlipRatio[I] = FMath::Clamp(FiniteOr(SignedSlip, 0.f), -1.5f, 1.5f);
        WTel.bWheelLocked[I] = (W.bWheelLocked || W.bBrakeLocked) ? 1u : 0u;
        WTel.bWheelSpinning[I] = W.bWheelSpinning ? 1u : 0u;
        WTel.EffectiveAlphaPeakDeg[I] = FMath::Clamp(FiniteOr(W.EffectiveAlphaPeakDeg, 7.16f), 1.f, 25.f);

        // MF6.2 3-zone + flash + carcass thermal telemetry.
        WTel.TireTempInnerC[I] = FiniteOr(W.TireTempInnerC, 85.f);
        WTel.TireTempMidC[I] = FiniteOr(W.TireTempMidC, 85.f);
        WTel.TireTempOuterC[I] = FiniteOr(W.TireTempOuterC, 85.f);
        WTel.TireFlashTempC[I] = FiniteOr(W.TireFlashTempC, 85.f);
        WTel.TireCarcassTempC[I] = FiniteOr(W.CarcassC, 85.f);
        WTel.TireWear[I] = FMath::Clamp(FiniteOr(W.Wear, 0.f), 0.f, 1.f);

        // Audio 1.0 read-only 960 Hz combined-slip, pneumatic trail, cold-graining & off-line marbles bridge.
        if (bUltra)
        {
            const float Qx = FiniteOr(W.Qx, 0.f);
            const float Qy = FiniteOr(W.Qy, 0.f);
            const float RhoQ = FMath::Sqrt(Qx * Qx + Qy * Qy);
            const float CombG = FMath::Max(FiniteOr(W.CombinedG, 0.f), 0.f);
            WTel.CombinedSlipNorm[I] = FMath::Clamp(FMath::Max(CombG, RhoQ), 0.f, 2.5f);
            WTel.PneumaticTrailNorm[I] = FMath::Clamp(
                FiniteOr(W.PneumaticTrailM, TourAudio::TireAcoustics::NominalPneumaticTrailM)
                    / TourAudio::TireAcoustics::NominalPneumaticTrailM,
                -0.25f, 1.f);
            WTel.TireGrain[I] = FMath::Clamp(FiniteOr(W.Grain, 0.f), 0.f, 1.f);
            WTel.TireDebris[I] = FMath::Clamp(
                FMath::Max(FiniteOr(Powertrain.WheelDebris[I], 0.f), FiniteOr(W.TireDebris, 0.f)),
                0.f, 1.f);
        }
        else
        {
            WTel.CombinedSlipNorm[I] = -1.f;
            WTel.PneumaticTrailNorm[I] = 1.f;
            WTel.TireGrain[I] = 0.f;
            WTel.TireDebris[I] = 0.f;
        }

        // Wave 1B unified slip kinematics & normalized intensity bridge:
        // Copy directly from physics Wave 1A WheelSlipState[I] when populated; otherwise compute
        // graceful fallback through the frozen TourSlip::ComputeNormalizedIntensities contract.
        if (bHasWave1ASlip)
        {
            WTel.WheelOmegaRad[I]       = FiniteOr(SlipW.WheelOmegaRad, 0.f);
            WTel.WheelRadiusM[I]        = FMath::Clamp(FiniteOr(SlipW.WheelRadiusM, CornerRadiusM), 0.20f, 0.55f);
            WTel.RoadSpeedMps[I]        = FiniteOr(SlipW.RoadSpeedMps, float(Speed) / 3.6f);
            WTel.VSlipLonMps[I]         = FiniteOr(SlipW.VSlipLonMps, 0.f);
            WTel.VSlipLatMps[I]         = FiniteOr(SlipW.VSlipLatMps, 0.f);
            WTel.VSlipTotalMps[I]       = FMath::Max(FiniteOr(SlipW.VSlipTotalMps, 0.f), 0.f);
            WTel.SlipPowerW[I]          = FMath::Max(FiniteOr(SlipW.SlipPowerW, 0.f), 0.f);
            WTel.BurnoutIntensity[I]    = FMath::Clamp(FiniteOr(SlipW.BurnoutIntensity, 0.f), 0.f, 1.f);
            WTel.DriftIntensity[I]      = FMath::Clamp(FiniteOr(SlipW.DriftIntensity, 0.f), 0.f, 1.f);
            WTel.LockupIntensity[I]     = FMath::Clamp(FiniteOr(SlipW.LockupIntensity, 0.f), 0.f, 1.f);
            WTel.GravelDustIntensity[I] = FMath::Clamp(FiniteOr(SlipW.GravelDustIntensity, 0.f), 0.f, 1.f);
            if (FMath::IsFinite(SlipW.T_flash) && SlipW.T_flash > 1.f)
                WTel.TireFlashTempC[I] = SlipW.T_flash;
            if (SlipW.bLocked != 0)
                WTel.bWheelLocked[I] = 1u;
            if (SlipW.bWheelSpinning != 0)
                WTel.bWheelSpinning[I] = 1u;
            if (WTel.LoadN[I] <= 0.f && SlipW.FzN > 0.f)
                WTel.LoadN[I] = SlipW.FzN;
        }
        else
        {
            TourSlip::FWheelSlipVfxAudioState FallbackSlip;
            const float RoadSpdMps = ContactSim ? FiniteOr(ContactSim->Patches[I].SpeedMps, float(Speed) / 3.6f) : (float(Speed) / 3.6f);
            const float OmegaRad = TireState.bWheelDynamics
                ? FiniteOr(W.WheelOmegaRad, RoadSpdMps / CornerRadiusM)
                : (FiniteOr(W.TreadMps, RoadSpdMps) / CornerRadiusM);
            FallbackSlip.WheelOmegaRad = OmegaRad;
            FallbackSlip.WheelRadiusM = CornerRadiusM;
            FallbackSlip.RoadSpeedMps = RoadSpdMps;
            FallbackSlip.VSlipLatMps = FMath::Abs(RoadSpdMps) * FMath::Sin(FMath::Clamp(WTel.SlipAngleRad[I], -1.45f, 1.45f));
            TourSlip::ComputeSlipVelocities(FallbackSlip);

            const float FxN = FMath::Abs(FiniteOr(W.DriveN - W.BrakeN, 0.f));
            const float FyN = FMath::Abs(FiniteOr(W.LateralN, 0.f));
            FallbackSlip.SlipPowerW = FxN * FMath::Abs(FallbackSlip.VSlipLonMps) + FyN * FMath::Abs(FallbackSlip.VSlipLatMps);
            FallbackSlip.SlipRatio = WTel.SlipRatio[I];
            FallbackSlip.SlipAngleRad = WTel.SlipAngleRad[I];
            FallbackSlip.EffectiveAlphaPeakRad = FMath::DegreesToRadians(WTel.EffectiveAlphaPeakDeg[I]);
            FallbackSlip.FzN = WTel.LoadN[I];
            FallbackSlip.T_flash = WTel.TireFlashTempC[I];
            FallbackSlip.SurfaceKind = static_cast<TourSlip::ESurfaceKind>(FMath::Clamp(int32(WTel.SurfaceKind[I]), 0, TourSlip::SurfaceKindCount - 1));
            FallbackSlip.bSupported = (WTel.LoadN[I] > 1.f) ? 1u : 0u;
            FallbackSlip.bLocked = WTel.bWheelLocked[I];
            FallbackSlip.bWheelSpinning = WTel.bWheelSpinning[I];
            FallbackSlip.bDrivenWheel = IsDrivenWheel(Veh.DrivetrainLayout, I) ? 1u : 0u;
            TourSlip::ComputeNormalizedIntensities(FallbackSlip);

            WTel.WheelOmegaRad[I]       = FallbackSlip.WheelOmegaRad;
            WTel.RoadSpeedMps[I]        = FallbackSlip.RoadSpeedMps;
            WTel.VSlipLonMps[I]         = FallbackSlip.VSlipLonMps;
            WTel.VSlipLatMps[I]         = FallbackSlip.VSlipLatMps;
            WTel.VSlipTotalMps[I]       = FallbackSlip.VSlipTotalMps;
            WTel.SlipPowerW[I]          = FallbackSlip.SlipPowerW;
            WTel.BurnoutIntensity[I]    = FallbackSlip.BurnoutIntensity;
            WTel.DriftIntensity[I]      = FallbackSlip.DriftIntensity;
            WTel.LockupIntensity[I]     = FallbackSlip.LockupIntensity;
            WTel.GravelDustIntensity[I] = FallbackSlip.GravelDustIntensity;
        }

        // Per-wheel brake hydraulics, friction/regen torque, thermal & Bosch ABS valve state.
        WTel.BrakePressureBar[I] = FMath::Max(FiniteOr(W.BrakePressureBar, 0.f), 0.f);
        WTel.BrakeFrictionTorqueNm[I] = FMath::Max(FiniteOr(W.BrakeFrictionTorqueNm, 0.f), 0.f);
        WTel.BrakeRegenTorqueNm[I] = FMath::Max(FiniteOr(W.BrakeRegenTorqueNm, 0.f), 0.f);
        WTel.BrakeDiscTempC[I] = FiniteOr(FMath::Max(W.BrakeDiscSurfaceC, W.DiscTempC), 40.f);
        WTel.BrakePadTempC[I] = FiniteOr(W.BrakePadC, 40.f);
        WTel.BrakeAbsDuty[I] = FMath::Clamp(FiniteOr(W.BrakeAbsDuty, 0.f), 0.f, 1.f);
        WTel.BrakeAbsValveState[I] = uint8(FMath::Clamp(TireState.BrakeControllerState.Abs[I].ValveState, 0, 2));

        // Synchronize summary Road.Scrub / Road.Kerb for rival spatial slots from real telemetry
        // (Wave 1B: explicitly includes max(BurnoutIntensity, DriftIntensity, LockupIntensity)).
        const float LoadW = 0.25f * FMath::Sqrt(FMath::Clamp(WTel.LoadN[I] / FMath::Max(WTel.NominalLoadN[I], 500.f), 0.f, 1.8f));
        const float HardW = FMath::Clamp(1.f - (WTel.GrassFraction[I] + WTel.GravelFraction[I]), 0.f, 1.f);
        const float AlphaN = FMath::RadiansToDegrees(FMath::Abs(WTel.SlipAngleRad[I])) / FMath::Max(WTel.EffectiveAlphaPeakDeg[I], 2.f);
        const float LatScrub = FMath::SmoothStep(0.55f, 1.20f, AlphaN);
        const float LockScrub = WTel.bWheelLocked[I] ? 1.f : FMath::SmoothStep(0.12f, 0.55f, FMath::Max(-WTel.SlipRatio[I], 0.f));
        const float SpinScrub = WTel.bWheelSpinning[I] ? 0.8f : FMath::SmoothStep(0.10f, 0.45f, FMath::Max(WTel.SlipRatio[I], 0.f));
        const float UnifiedSlip = FMath::Max3(WTel.BurnoutIntensity[I], WTel.DriftIntensity[I], WTel.LockupIntensity[I]);
        RealScrubSum += LoadW * HardW * FMath::Clamp(FMath::Max(UnifiedSlip, FMath::Max3(LatScrub, LockScrub, SpinScrub)), 0.f, 1.f);
        RealKerbSum += LoadW * WTel.KerbFraction[I];
    }

    WTel.Wetness = MaxWetness;
    WTel.FloorBottomingForceN = ContactSim ? FMath::Max(FiniteOr(ContactSim->Ledger.Floor.Z, 0.f), 0.f) : 0.f;
    WTel.AssistDriveCut = FMath::Clamp(FiniteOr(Powertrain.AssistDriveCut, 0.f), 0.f, 1.f);
    WTel.BrakePedal = FMath::Clamp(FiniteOr(Powertrain.BrakeEffectivePedal, BrakeInput), 0.f, 1.f);
    WTel.bBrakeAbsActive = Powertrain.bBrakeAbsActive;
    WTel.bAssistTcActive = Powertrain.bAssistTcActive;
    WTel.bValid = bUltra || ContactSim.IsValid();

    // Audio 1.2 read-only 960 Hz dynamic aero & Drexler 1.5-way LSD telemetry bridge.
    if (bUltra)
    {
        Sound.AeroDraft = FMath::Clamp(FiniteOr(TireState.AeroDraft, 0.f), 0.f, 1.f);
        Sound.AeroYawRad = FMath::Clamp(FiniteOr(TireState.AeroYawRad, 0.f), -1.2f, 1.2f);
        Sound.AeroRideHeightFrontM = FMath::Clamp(FiniteOr(TireState.AeroRideHeightFrontM, 0.10f), 0.f, 0.40f);
        const double SafePeakTorqueNm = FMath::Max(
            FMath::IsFinite(TireState.Profile.PeakTorqueNm) ? TireState.Profile.PeakTorqueNm : 554.0, 100.0);
        Sound.LsdLockTorqueNorm = FMath::Clamp(
            FiniteOr(FMath::Abs(Powertrain.LsdLockTorqueNm) / SafePeakTorqueNm, 0.f), 0.f, 1.5f);
    }
    else
    {
        Sound.AeroDraft = 0.f;
        Sound.AeroYawRad = 0.f;
        Sound.AeroRideHeightFrontM = 0.10f;
        Sound.LsdLockTorqueNorm = 0.f;
    }

    // Wire continuous GT3/SU7 underbody floor-bottoming scrape directly from Ledger.Floor.Z (damage-aware!).
    Sound.ScrapeContacts[static_cast<int32>(TourSound::EScrapeChannel::UnderbodyFloorSkid)] =
        TourAudio::ComputeFloorSkidState(WTel.FloorBottomingForceN, float(Speed), Sound.Profile, Sound.DamageFrontAero);

    if (WTel.bValid)
    {
        Sound.Road.Scrub = RealScrubSum;
        Sound.Road.Kerb = RealKerbSum;
    }
}

void ATourDriver::ComputeAudioListener(FVector& OutPos, FRotator& OutRot, FVector& OutVelMps) const
{
    if (IsTvBroadcastCameraActive())
    {
        const FTourTvDirectorOutput& TvOut = TvDirector.GetLastOutput();
        if (TvOut.bValid)
        {
            OutPos = TvOut.CamWorldPosCm;
            OutRot = TvOut.CamWorldRot;
            OutVelMps = TvOut.CamWorldVelMps;
            if (!FMath::IsFinite(OutVelMps.X) || !FMath::IsFinite(OutVelMps.Y) || !FMath::IsFinite(OutVelMps.Z))
                OutVelMps = FVector::ZeroVector;
            return;
        }
    }
    const ATourDriver* Focus = GetFocusedCar();
    if (!Focus)
    {
        OutPos = GetActorLocation();
        OutRot = GetActorRotation();
        OutVelMps = FVector::ZeroVector;
        return;
    }
    OutPos = Focus->GetActorLocation();
    OutRot = FRotator(0., Focus->GetActorRotation().Yaw, 0.);
    if (!bPhoto && !bInspect)
    {
        // Audio 4.0 Wave 4.0A: Match TourModeCamera.cpp 1:1 — Chase.Offset already incorporates per-vehicle
        // rig mounts (Close/Far/Hood/Roof/Onboard/Bumper), aft sightline lift (12 cm Roof, HoodRearSightlineLiftCm
        // for low mounts), and user Settings.HeightOffsetCm.
        OutPos = Focus->GetActorLocation() + OutRot.RotateVector(Chase.Offset);
        OutRot = OutRot + Chase.Aim;
    }
    else if (Camera)
    {
        OutPos = Camera->GetComponentLocation();
        OutRot = Camera->GetComponentRotation();
    }
    OutVelMps = (Focus->Chassis) ? (Focus->Chassis->GetPhysicsLinearVelocity() * .01) : FVector::ZeroVector;
    if (!FMath::IsFinite(OutVelMps.X) || !FMath::IsFinite(OutVelMps.Y) || !FMath::IsFinite(OutVelMps.Z))
        OutVelMps = FVector::ZeroVector;
}

void ATourDriver::TriggerImpactAudio(const FVector& WorldLocation, TourSound::EImpactMaterial Material,
    float Intensity, float Scrape)
{
    const bool bHasOfflineAudio = OfflineAudioCapturer && OfflineAudioCapturer->IsOpen();
    if ((!DriveSound && !bHasOfflineAudio) || !FMath::IsFinite(Intensity) || !FMath::IsFinite(Scrape) ||
        !FMath::IsFinite(WorldLocation.X) || !FMath::IsFinite(WorldLocation.Y) || !FMath::IsFinite(WorldLocation.Z))
        return;
    const float ClampedIntensity = FMath::Clamp(Intensity, 0.f, 1.f);
    if (ClampedIntensity <= .02f) return;

    // Anti-flood cooldown across simultaneous multi-car contacts; allow stronger hits to cut through.
    if (Time - LastGlobalImpactAudioTime < .065 && ClampedIntensity <= LastGlobalImpactIntensity * 1.25f)
        return;

    const ATourDriver* Focus = GetFocusedCar();
    const bool bTvAudioMode = IsTvBroadcastCameraActive() && TvDirector.GetLastOutput().bValid;
    FVector ListenerPos, ListenerVelMps;
    FRotator ListenerRot;
    ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);
    const FVector SpatialFocusPos = bTvAudioMode ? ListenerPos : (Focus ? Focus->GetActorLocation() : GetActorLocation());

    // Unified Dual-Anchor Spatializer geometry shared cleanly with Rivals & Scrapes.
    const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
        WorldLocation, FVector::ZeroVector, FVector::ForwardVector,
        SpatialFocusPos, ListenerPos, ListenerRot, ListenerVelMps);
    if (!FMath::IsFinite(Geom.DistanceM) || Geom.DistanceM > TourAudio::FSpatializer::EventCullEndM)
        return;

    TourSound::FImpactEvent Ev;
    Ev.Material = Material;
    Ev.Intensity = ClampedIntensity;
    Ev.Pan = Geom.Pan;
    Ev.DistanceM = Geom.DistanceM;
    Ev.Scrape = FMath::Clamp(Scrape, 0.f, 1.f);
    Ev.VehicleMassKg = float(FMath::Max(Focus ? Focus->Vehicle().MassKg : Vehicle().MassKg, 500.0));
    if (DriveSound) DriveSound->TriggerImpact(Ev);
    if (bHasOfflineAudio) OfflineAudioCapturer->TriggerImpact(Ev);
    LastGlobalImpactAudioTime = Time;
    LastGlobalImpactIntensity = ClampedIntensity;
}

void ATourDriver::PublishFocusedAudio()
{
    const ATourDriver* Focus = GetFocusedCar();
    if (!Focus) return;
    const bool bTvAudioMode = IsTvBroadcastCameraActive() && TvDirector.GetLastOutput().bValid;

    // Wave 2C: Consume authoritative Physics-Thread FTourCollisionEvent telemetry
    // (clean ClosingVnMps, TangentialVtMps, LocalDeltaVMps, Material & Vehicle MassKg)
    // strictly read-only so Wave 1B / Wave 2B / Wave 1A tests observe unmodified events.
    const bool bHasOfflineAudio = OfflineAudioCapturer && OfflineAudioCapturer->IsOpen();
    if (DriveSound || bHasOfflineAudio)
    {
        const double WorldNowSec = GetWorld() ? GetWorld()->GetTimeSeconds() : Time;
        FVector ListenerPos, ListenerVelMps;
        FRotator ListenerRot;
        ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);
        const FVector FocusPos = bTvAudioMode ? ListenerPos : Focus->GetActorLocation();

        auto ConsumeCollisionEventAudio = [&](ATourDriver* Car)
        {
            if (!IsValid(Car)) return;
            const FTourCollisionEvent& ColEv = Car->GetLastCollisionEvent();
            if (!ColEv.bValid) return;

            const auto Surface = static_cast<TourCollisionModel::ECollisionSurface>(ColEv.Material);
            const bool bCarToCar = (Surface == TourCollisionModel::ECollisionSurface::CarChassis);
            const TourSound::EScrapeChannel PreviewChan = bCarToCar
                ? TourSound::EScrapeChannel::DoorRub
                : ((FMath::IsFinite(ColEv.LocalPointM.Y) && ColEv.LocalPointM.Y < 0.0)
                    ? TourSound::EScrapeChannel::LeftWall
                    : TourSound::EScrapeChannel::RightWall);
            const bool bScrapeFresh = DriveSound
                ? DriveSound->IsScrapeChannelFresh(PreviewChan, WorldNowSec, TourAudio::ScrapeFreshWindowSec)
                : OfflineAudioCapturer->IsScrapeChannelFresh(PreviewChan, WorldNowSec, TourAudio::ScrapeFreshWindowSec);

            const float CarMassKg = float(FMath::Max(Car->Vehicle().MassKg, 500.0));
            const TourAudio::FCollisionAudioDecision Decision =
                TourAudio::EvaluateCollisionAudio(ColEv, CarMassKg, bScrapeFresh);
            if (!Decision.bTriggerScrape && !Decision.bTriggerOneShot) return;

            const FVector LocalCm = (FMath::IsFinite(ColEv.LocalPointM.X) &&
                                     FMath::IsFinite(ColEv.LocalPointM.Y) &&
                                     FMath::IsFinite(ColEv.LocalPointM.Z))
                ? (ColEv.LocalPointM * 100.0) : FVector::ZeroVector;
            const FVector WorldImpactLoc = Car->GetActorLocation() + Car->GetActorQuat().RotateVector(LocalCm);
            const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                WorldImpactLoc, FVector::ZeroVector, FVector::ForwardVector,
                FocusPos, ListenerPos, ListenerRot, ListenerVelMps);
            if (!FMath::IsFinite(Geom.DistanceM) || Geom.DistanceM > TourAudio::FSpatializer::EventCullEndM)
                return;

            if (Decision.bTriggerScrape)
            {
                if (DriveSound)
                {
                    DriveSound->ReportScrapeContact(
                        Decision.ScrapeChannel, Decision.Material,
                        Decision.ScrapeIntensity, Decision.ScrapeSpeedMps,
                        Geom.Pan, Geom.DistanceM, WorldNowSec);
                }
                if (bHasOfflineAudio)
                {
                    OfflineAudioCapturer->ReportScrapeContact(
                        Decision.ScrapeChannel, Decision.Material,
                        Decision.ScrapeIntensity, Decision.ScrapeSpeedMps,
                        Geom.Pan, Geom.DistanceM, WorldNowSec);
                }
            }

            const double CooldownSec = bCarToCar
                ? TourAudio::CarCarImpactCooldownSec
                : TourAudio::BarrierImpactCooldownSec;
            if (Decision.bTriggerOneShot && (Car->Time - Car->LastImpactAudioTime) > CooldownSec)
            {
                if (Time - LastGlobalImpactAudioTime >= 0.065 ||
                    Decision.OneShotIntensity > LastGlobalImpactIntensity * 1.25f)
                {
                    TourSound::FImpactEvent Ev;
                    Ev.Material = Decision.Material;
                    Ev.Intensity = Decision.OneShotIntensity;
                    Ev.Pan = Geom.Pan;
                    Ev.DistanceM = Geom.DistanceM;
                    Ev.Scrape = Decision.OneShotScrape;
                    Ev.VehicleMassKg = Decision.VehicleMassKg;
                    if (DriveSound) DriveSound->TriggerImpact(Ev);
                    if (bHasOfflineAudio) OfflineAudioCapturer->TriggerImpact(Ev);
                    Car->LastImpactAudioTime = Car->Time;
                    LastGlobalImpactAudioTime = Time;
                    LastGlobalImpactIntensity = Decision.OneShotIntensity;
                }
            }
        };

        // Process the focused car first so its chassis mass & perspective win any car-car deduplication.
        ATourDriver* FocusMut = GetFocusedCarMutable();
        ConsumeCollisionEventAudio(FocusMut);
        for (int32 I = 0; I < RaceCars.Num(); ++I)
        {
            ATourDriver* Car = RaceCars[I].Get();
            if (IsValid(Car) && Car != FocusMut)
            {
                ConsumeCollisionEventAudio(Car);
            }
        }
    }

    TourSound::FFrame Sound = Focus->LastSoundFrame;
    // Sync live same-frame Option A exhaust backfire event ID from Focus->Body (covers both player & focused AI cars).
    if (Focus->bGT3 && Focus->Body)
    {
        if (const UTourExhaustBackfireComponent* FocusBackfire = Focus->Body->GetExhaustBackfireComponent())
        {
            Sound.BackfireEventId = FocusBackfire->GetBackfireEventId();
            Sound.BackfireTriggerKind = static_cast<uint8>(FocusBackfire->GetLastBackfireTriggerKind());
            Sound.BackfireIntensity = FocusBackfire->GetLastBackfireIntensity();
        }
    }
    // Audio 4.0 Wave 4.0A: Wire Visuals 3.2B 6-camera physical perspective mode directly from FTourChaseCamera::EView.
    if (bInspect || bTvAudioMode)
    {
        Sound.CameraMode = TourSound::EAudioCameraMode::Far;
        Sound.Hood = 0.f;
        Sound.Far = 1.f;
    }
    else
    {
        switch (Chase.View)
        {
        case FTourChaseCamera::EView::Far:     Sound.CameraMode = TourSound::EAudioCameraMode::Far;     Sound.Hood = 0.f;  Sound.Far = 1.f; break;
        case FTourChaseCamera::EView::Hood:    Sound.CameraMode = TourSound::EAudioCameraMode::Hood;    Sound.Hood = 0.65f; Sound.Far = 0.f; break;
        case FTourChaseCamera::EView::Roof:    Sound.CameraMode = TourSound::EAudioCameraMode::Roof;    Sound.Hood = 0.f;  Sound.Far = 0.f; break;
        case FTourChaseCamera::EView::Onboard: Sound.CameraMode = TourSound::EAudioCameraMode::Onboard; Sound.Hood = 1.f;  Sound.Far = 0.f; break;
        case FTourChaseCamera::EView::Bumper:  Sound.CameraMode = TourSound::EAudioCameraMode::Bumper;  Sound.Hood = 0.f;  Sound.Far = 0.f; break;
        case FTourChaseCamera::EView::Close:
        default:                               Sound.CameraMode = TourSound::EAudioCameraMode::Close;   Sound.Hood = 0.f;  Sound.Far = 0.f; break;
        }
    }
    Sound.bTvBroadcast = bTvAudioMode ? 1u : 0u;
    Sound.NumRivals = 0;

    // Audio 2.1 Pillar B: Read-only continuous camera-relative yaw & distance for 3-point Ego radiation.
    if (!bTvAudioMode)
    {
        FVector RadCamPos, RadCamVel;
        FRotator RadCamRot;
        ComputeAudioListener(RadCamPos, RadCamRot, RadCamVel);
        const float RelYawDeg = FRotator::NormalizeAxis(float(RadCamRot.Yaw - Focus->GetActorRotation().Yaw));
        Sound.CameraYawRelRad = FMath::IsFinite(RelYawDeg) ? FMath::DegreesToRadians(RelYawDeg) : 0.f;
        const double CamDistM = ((RadCamPos - Focus->GetActorLocation()) * 0.01).Size();
        Sound.CameraDistM = FMath::IsFinite(CamDistM) ? float(FMath::Clamp(CamDistM, 0.0, 50.0)) : 0.f;
    }
    else
    {
        Sound.CameraYawRelRad = 0.f;
        Sound.CameraDistM = 0.f;
    }

    // 3D Listener overhead rain occlusion & Audio 3.0 Pillar 2 TV-camera independent acoustic geometry,
    // Suzuka 3D Figure-8 Crossover overhead bridge rumble, and pack-modulated grandstand crowd bed.
    {
        FVector GeoListenerPos, GeoListenerVel;
        FRotator GeoListenerRot;
        ComputeAudioListener(GeoListenerPos, GeoListenerRot, GeoListenerVel);

        if (bTvAudioMode && Focus->Route.Length > 0. && !Focus->Route.Points.IsEmpty())
        {
            TourAudio::QueryTrackAcousticGeometry(
                Focus->Route, Focus->LastRoadEdge, GeoListenerPos, GeoListenerRot.Quaternion(),
                -1.0, Sound.CircuitAcousticId, Sound);
        }

        if (Focus->Route.Survey.IsValid())
        {
            double ListenerStationM = -1.0;
            if (!bTvAudioMode && Focus->Route.Length > 0. && !Focus->Route.Points.IsEmpty())
            {
                const TourDrive::FProjection LProj = Focus->Route.Project3D(GeoListenerPos, Focus->LastRoadEdge);
                ListenerStationM = LProj.Along * 0.01;
            }
            Sound.ListenerRainOcclusion = FMath::Clamp(
                Focus->Route.Survey->QueryOverheadRainOcclusion(GeoListenerPos, ListenerStationM), 0.f, 1.f);
        }

        // Suzuka 3D Figure-8 Crossover overhead bridge structural rumble (dZ > 4.0 m, XY < 25.0 m).
        float OverheadAccum = 0.f;
        const FVector OverheadRefPos = bTvAudioMode ? GeoListenerPos : Focus->GetActorLocation();
        if (Focus->Route.Survey.IsValid() && Focus->Route.Survey->Crossover.bActive)
        {
            for (int32 I = 0; I < RaceCars.Num(); ++I)
            {
                const ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car) || (!bTvAudioMode && Car == Focus)) continue;
                const FVector CarPos = Car->GetActorLocation();
                const double DeltaZM = (CarPos.Z - OverheadRefPos.Z) * 0.01;
                if (DeltaZM <= 4.0) continue;
                const double DistXYM = FVector2D::Distance(
                    FVector2D(CarPos.X, CarPos.Y), FVector2D(OverheadRefPos.X, OverheadRefPos.Y)) * 0.01;
                if (DistXYM >= 25.0) continue;
                const float Prox = float(FMath::SmoothStep(25.0, 4.0, DistXYM));
                const float SpdW = FMath::SmoothStep(25.f, 165.f, float(Car->Speed));
                OverheadAccum += Prox * SpdW;
            }
        }
        Sound.OverheadTrafficRumble = FMath::Clamp(OverheadAccum, 0.f, 1.f);

        // Subtle pack-modulated grandstand crowd murmur (strictly gated by ZoneGrandstandWeight).
        float CrowdExcite = 0.f;
        if (Sound.ZoneGrandstandWeight > 0.01f)
        {
            float PackEnergy = FMath::SmoothStep(35.f, 190.f, float(Focus->Speed)) * 0.45f;
            for (int32 I = 0; I < RaceCars.Num(); ++I)
            {
                const ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car) || Car == Focus) continue;
                const double DistM = ((Car->GetActorLocation() - OverheadRefPos) * 0.01).Size();
                if (DistM < 75.0)
                {
                    const float NearW = float(FMath::SmoothStep(75.0, 12.0, DistM));
                    PackEnergy += NearW * FMath::SmoothStep(30.f, 185.f, float(Car->Speed)) * 0.28f;
                }
            }
            CrowdExcite = FMath::Clamp(Sound.ZoneGrandstandWeight * FMath::Clamp(PackEnergy, 0.15f, 1.0f), 0.f, 1.f);
        }
        Sound.GrandstandCrowdExcite = CrowdExcite;
    }

    auto FillRivalSlot = [](TourSound::FRivalFrame& Dst, int32 CarIdx, const ATourDriver* Car,
        const TourAudio::FDualAnchorGeometry& Geom, float FinalDistanceM, float GeometricOcclusion)
    {
        const TourSound::FFrame& Src = Car->LastSoundFrame;
        Dst = {};
        Dst.CarIndex = CarIdx;
        Dst.Profile = Src.Profile;
        Dst.DistanceM = FinalDistanceM;
        Dst.Pan = Geom.Pan;
        Dst.FrontDot = Geom.FrontDot;
        Dst.ElevationDot = Geom.ElevationDot;
        Dst.ExhaustDot = Geom.ExhaustDot;
        Dst.Occlusion = FMath::Clamp(GeometricOcclusion, 0.f, 0.95f);
        Dst.RadialVelMps = Geom.RadialVelMps;
        Dst.SpeedKph = Src.SpeedKph;
        Dst.Rpm = Src.Rpm;
        Dst.RedlineRpm = Src.RedlineRpm;
        Dst.Throttle = Src.Throttle;
        Dst.Gear = Src.Gear;
        Dst.bPhysicsGearbox = Src.bPhysicsGearbox;
        Dst.PhysicsShiftCut = Src.PhysicsShiftCut;
        Dst.PhysicsBlip = Src.PhysicsBlip;
        Dst.bPhysicsLimiter = Src.bPhysicsLimiter;
        Dst.TurboBoost = Src.TurboBoost;
        Dst.MotorRpm = Src.MotorRpm;
        Dst.MotorLoad = Src.MotorLoad;
        Dst.RegenLoad = Src.RegenLoad;
        float RivalUnifiedSlip = 0.f;
        float RivalMaxLockup = 0.f;
        float RivalBrakeSq = 0.f;
        float RivalOffTrack = 0.f;
        if (Src.Wheel.bValid)
        {
            float MaxDiscC = 40.f;
            float MaxBrakeNm = 0.f;
            for (int32 WIdx = 0; WIdx < TourSound::NumWheels; ++WIdx)
            {
                RivalUnifiedSlip = FMath::Max(RivalUnifiedSlip,
                    FMath::Max3(Src.Wheel.BurnoutIntensity[WIdx], Src.Wheel.DriftIntensity[WIdx], Src.Wheel.LockupIntensity[WIdx]));
                RivalMaxLockup = FMath::Max(RivalMaxLockup, Src.Wheel.LockupIntensity[WIdx]);
                MaxDiscC = FMath::Max(MaxDiscC, Src.Wheel.BrakeDiscTempC[WIdx]);
                MaxBrakeNm = FMath::Max(MaxBrakeNm, Src.Wheel.BrakeFrictionTorqueNm[WIdx]);
                RivalOffTrack = FMath::Max(RivalOffTrack,
                    FMath::Max(Src.Wheel.GravelDustIntensity[WIdx], Src.Wheel.GravelFraction[WIdx] + 0.55f * Src.Wheel.GrassFraction[WIdx]));
            }
            if (Src.Wheel.BrakeDiscMaterial == 0u && Src.SpeedKph > 15.f && MaxBrakeNm > 280.f)
            {
                // Cast-iron GT3 brake squeal peaks on moderate-to-hard braking before ultra-hot glazing
                const float TorqueW = FMath::SmoothStep(280.f, 1800.f, MaxBrakeNm);
                const float TempW = FMath::SmoothStep(65.f, 260.f, MaxDiscC) * (1.f - 0.35f * FMath::SmoothStep(620.f, 820.f, MaxDiscC));
                RivalBrakeSq = FMath::Clamp(TorqueW * (0.35f + 0.65f * TempW), 0.f, 1.f);
            }
        }
        else
        {
            RivalOffTrack = FMath::Clamp(Src.Road.Loose + 0.55f * Src.Road.Turf, 0.f, 1.f);
        }
        Dst.TireScrub = FMath::Max(Src.Road.Scrub, RivalUnifiedSlip);
        Dst.Kerb = Src.Road.Kerb;
        Dst.BrakeSqueal = RivalBrakeSq;
        Dst.Lockup = FMath::Clamp(RivalMaxLockup, 0.f, 1.f);
        Dst.OffTrackSpray = FMath::Clamp(RivalOffTrack, 0.f, 1.f);
        Dst.UnderpassBoost = FMath::Clamp(Src.UnderpassReverbBoost, 0.f, TourSound::UnderpassReverbBoostMax);

        float RivalWetMean = 0.f;
        float RivalMaxPuddleMm = 0.f;
        if (Src.Wheel.bValid)
        {
            for (int32 WIdx = 0; WIdx < TourSound::NumWheels; ++WIdx)
            {
                RivalWetMean += FMath::Clamp(Src.Wheel.WheelWetness[WIdx], 0.f, 1.f);
                RivalMaxPuddleMm = FMath::Max(RivalMaxPuddleMm, FMath::Clamp(Src.Wheel.WheelWaterDepthMm[WIdx], 0.f, 15.f));
            }
            RivalWetMean *= 0.25f;
        }
        else
        {
            RivalWetMean = FMath::Clamp(Src.TrackWetnessGlobal, 0.f, 1.f);
        }
        const float RivalSpdGate = FMath::SmoothStep(25.f, 160.f, Src.SpeedKph);
        Dst.WetSpray = FMath::Clamp(RivalWetMean * RivalSpdGate, 0.f, 1.f);
        Dst.PuddleDepthMm = RivalMaxPuddleMm;
        Dst.EngineTorqueNorm = Src.EngineTorqueNorm;
        Dst.ShiftPhase = Src.ShiftPhase;
        Dst.ShiftEventCounter = Src.ShiftEventCounter;
        Dst.BackfireEventId = Src.BackfireEventId;
        if (Car->bGT3 && Car->Body)
        {
            if (const UTourExhaustBackfireComponent* RivalBackfire = Car->Body->GetExhaustBackfireComponent())
            {
                Dst.BackfireEventId = RivalBackfire->GetBackfireEventId();
            }
        }
    };

    auto QueryRivalLocalWall = [](const TourDrive::FRoute& Route, int32 HintEdge, const FVector& RivalPosCm,
        const FVector& ListenerPosCm, const FRotator& ListenerRot, float& OutWallDistM, float& OutWallPan)
    {
        OutWallDistM = 100.f;
        OutWallPan = 0.f;
        if (Route.Length <= 0.0 || Route.Points.IsEmpty()) return;
        const TourDrive::FProjection Proj = Route.Project3D(RivalPosCm, HintEdge);
        if (Proj.Distance > 2200.0) return;
        const FVector2D TrackRight(-Proj.Tangent.Y, Proj.Tangent.X);
        const double SignedLatCm = (FVector2D(RivalPosCm.X, RivalPosCm.Y) - Proj.Point) | TrackRight;
        constexpr double CarHalfWidthCm = 100.0;
        const double LeftClearM  = FMath::Max(0.25, (Route.WallAtEdge(Proj.Edge, 0) + SignedLatCm - CarHalfWidthCm) * 0.01);
        const double RightClearM = FMath::Max(0.25, (Route.WallAtEdge(Proj.Edge, 1) - SignedLatCm - CarHalfWidthCm) * 0.01);
        const bool bLeftCloser = (LeftClearM <= RightClearM);
        const double MinClearM = bLeftCloser ? LeftClearM : RightClearM;
        if (!FMath::IsFinite(MinClearM) || MinClearM >= 10.0) return;

        OutWallDistM = float(FMath::Clamp(MinClearM, 0.25, 10.0));
        // Compute reflection point on the nearest wall and project onto listener right axis for physical WallPan.
        const double OffsetCm = (MinClearM + CarHalfWidthCm * 0.01) * 100.0 * (bLeftCloser ? -1.0 : 1.0);
        const FVector WallPointCm(
            RivalPosCm.X + TrackRight.X * OffsetCm,
            RivalPosCm.Y + TrackRight.Y * OffsetCm,
            RivalPosCm.Z);
        const FRotationMatrix LisMat(ListenerRot);
        const FVector LisRight = LisMat.GetScaledAxis(EAxis::Y);
        const FVector RelM = (WallPointCm - ListenerPosCm) * 0.01;
        const double RelDistM = FMath::Max(RelM.Size(), 1.5);
        OutWallPan = float(FMath::Clamp((RelM | LisRight) / RelDistM, -1.0, 1.0));
    };

    Sound.DistantPackBed = {};
    if (bTvAudioMode)
    {
        // Wave 3 TV Trackside Pass-By Audio Routing (RFC Section 4.2, zero DSP changes):
        //   - Listener sits at TV broadcast camera (CamPos, CamRot, ListenerVelMps).
        //   - FocusCar is always promoted to Hero RivalSlots[0] with single-anchor FocusPosCm = CamPos
        //     and telephoto broadcast mic distance compression so approach -> pass-by -> receding Doppler
        //     and intake-to-exhaust timbre shift stay vivid at telephoto zoom ranges.
        FVector CamPos, ListenerVelMps;
        FRotator CamRot;
        ComputeAudioListener(CamPos, CamRot, ListenerVelMps);
        const FVector FocusWorldPos = Focus->GetActorLocation();

        auto SafeVelMps = [](const ATourDriver* Car) -> FVector
        {
            FVector V = (Car && Car->Chassis) ? (Car->Chassis->GetPhysicsLinearVelocity() * .01) : FVector::ZeroVector;
            if (!FMath::IsFinite(V.X) || !FMath::IsFinite(V.Y) || !FMath::IsFinite(V.Z))
                V = FVector::ZeroVector;
            return V;
        };

        struct FTvRivalCand
        {
            int32 CarIndex = 0;
            const ATourDriver* Car = nullptr;
            double DistToCamM = 0.;
            double DistToFocusM = 0.;
            double ScoreDistM = 0.;
            FVector CarPos = FVector::ZeroVector;
        };
        TArray<FTvRivalCand, TInlineAllocator<24>> Candidates;
        TArray<FVector, TInlineAllocator<24>> ActiveCarPositions;
        ActiveCarPositions.Add(FocusWorldPos);
        constexpr double MaxTvRivalDistM = 420.;
        constexpr double MaxTvSlipstreamFocusDistM = 55.;
        constexpr double HysteresisBonusM = 4.;

        for (int32 I = 0; I < RaceCars.Num(); ++I)
        {
            const ATourDriver* Car = RaceCars[I].Get();
            if (!IsValid(Car) || Car == Focus || !Car->Chassis) continue;
            const FVector CarPos = Car->GetActorLocation();
            const double DistToCamM = ((CarPos - CamPos) * .01).Size();
            const double DistToFocusM = ((CarPos - FocusWorldPos) * .01).Size();
            if (!FMath::IsFinite(DistToCamM) || (DistToCamM > MaxTvRivalDistM && DistToFocusM > MaxTvSlipstreamFocusDistM)) continue;
            const bool bWasActive = LastAudioRivalIndices.Contains(I);
            Candidates.Add({ I, Car, DistToCamM, DistToFocusM, bWasActive ? (DistToCamM - HysteresisBonusM) : DistToCamM, CarPos });
            ActiveCarPositions.Add(CarPos);
        }
        Candidates.Sort([](const FTvRivalCand& A, const FTvRivalCand& B)
        {
            return A.ScoreDistM < B.ScoreDistM;
        });

        // Slot 0: Focused car (never distance-culled; Wave 4.0A aligns FocusCar geometric occlusion parity!).
        const TourAudio::FDualAnchorGeometry FocusGeom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
            FocusWorldPos, SafeVelMps(Focus), Focus->GetActorForwardVector(),
            /*FocusPosCm=*/CamPos, CamPos, CamRot, ListenerVelMps);
        const float FocusAudioDistM = float(FTourTvDirector::CompressBroadcastAudioDistanceM(FocusGeom.DistanceM));
        const float FocusOccl = TourAudio::ComputeRivalGeometricOcclusion(
            CamPos, FocusWorldPos, Focus->Route, Focus->LastRoadEdge, Sound, ActiveCarPositions, /*SelfOtherIdx=*/0);
        FillRivalSlot(Sound.RivalSlots[0], FocusCarIndex, Focus, FocusGeom, FocusAudioDistM, FocusOccl);
        if (FocusAudioDistM < 55.f)
        {
            QueryRivalLocalWall(Focus->Route, Focus->LastRoadEdge, FocusWorldPos, CamPos, CamRot,
                Sound.RivalSlots[0].WallDistM, Sound.RivalSlots[0].WallPan);
        }
        int32 NextSlot = 1;

        LastAudioRivalIndices.Reset();
        LastAudioRivalIndices.Add(FocusCarIndex);
        const int32 ExtraCount = FMath::Min(Candidates.Num(), TourSound::MaxRivals - 1);
        for (int32 K = 0; K < ExtraCount; ++K)
        {
            const FTvRivalCand& C = Candidates[K];
            LastAudioRivalIndices.Add(C.CarIndex);
            const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                C.CarPos, SafeVelMps(C.Car), C.Car->GetActorForwardVector(),
                /*FocusPosCm=*/CamPos, CamPos, CamRot, ListenerVelMps);
            // Smooth C1 broadcast-mic distance compression across [20..45] m eliminates the 9.5 dB cliff at 25 m.
            const float RawDistM = Geom.DistanceM;
            const float CompressedDistM = float(FTourTvDirector::CompressBroadcastAudioDistanceM(RawDistM));
            const float DistBlend = float(FMath::SmoothStep(20.0, 45.0, C.DistToFocusM));
            const float FinalDistM = FMath::Lerp(CompressedDistM, RawDistM, DistBlend);
            const float Occl = TourAudio::ComputeRivalGeometricOcclusion(
                CamPos, C.CarPos, Focus->Route, Focus->LastRoadEdge, Sound, ActiveCarPositions, -1);
            FillRivalSlot(Sound.RivalSlots[NextSlot], C.CarIndex, C.Car, Geom, FinalDistM, Occl);
            if (NextSlot < TourSound::MaxHeroRivals && FinalDistM < 55.f)
            {
                QueryRivalLocalWall(Focus->Route, C.Car->LastRoadEdge, C.CarPos, CamPos, CamRot,
                    Sound.RivalSlots[NextSlot].WallDistM, Sound.RivalSlots[NextSlot].WallPan);
            }
            ++NextSlot;
        }
        Sound.NumRivals = uint8(NextSlot);

        // Audio 3.0B Pillar 5 + Wave 4.0A: Aggregate overflow cars (#8..#N within 250 m) with split EnergyL/EnergyR stereo width.
        if (Candidates.Num() > ExtraCount)
        {
            double EnergySum = 0.0, EnergyLSum = 0.0, EnergyRSum = 0.0;
            double PanNum = 0.0, RpmNum = 0.0, LoadNum = 0.0, DistNum = 0.0, WetNum = 0.0;
            uint8 OverflowCnt = 0u;
            const FRotationMatrix TvMat(CamRot);
            const FVector TvRight = TvMat.GetScaledAxis(EAxis::Y);
            for (int32 K = ExtraCount; K < Candidates.Num(); ++K)
            {
                const FTvRivalCand& C = Candidates[K];
                if (C.DistToCamM >= 250.0) continue;
                const double W = FMath::Pow(14.0 / FMath::Max(C.DistToCamM, 14.0), 0.72)
                    * (1.0 - FMath::SmoothStep(150.0, 250.0, C.DistToCamM));
                if (W <= 1e-4) continue;
                const FVector RelM = (C.CarPos - CamPos) * 0.01;
                const double Pan = FMath::Clamp((RelM | TvRight) / FMath::Max(C.DistToCamM, 1.5), -1.0, 1.0);
                const TourSound::FFrame& Src = C.Car->LastSoundFrame;
                EnergySum += W;
                EnergyLSum += W * (0.5 * (1.0 - Pan));
                EnergyRSum += W * (0.5 * (1.0 + Pan));
                PanNum += W * Pan;
                RpmNum += W * double(Src.Rpm);
                LoadNum += W * double(Src.Throttle);
                DistNum += W * C.DistToCamM;
                WetNum += W * double(Src.TrackWetnessGlobal * FMath::SmoothStep(25.f, 160.f, Src.SpeedKph));
                ++OverflowCnt;
            }
            if (OverflowCnt > 0u && EnergySum > 1e-4)
            {
                Sound.DistantPackBed.CarCount = OverflowCnt;
                Sound.DistantPackBed.Energy = float(FMath::Clamp(EnergySum, 0.0, 2.5));
                Sound.DistantPackBed.EnergyL = float(FMath::Clamp(EnergyLSum, 0.0, 2.5));
                Sound.DistantPackBed.EnergyR = float(FMath::Clamp(EnergyRSum, 0.0, 2.5));
                Sound.DistantPackBed.Pan = float(FMath::Clamp(PanNum / EnergySum, -1.0, 1.0));
                Sound.DistantPackBed.MeanRpm = float(FMath::Clamp(RpmNum / EnergySum, 1200.0, 9200.0));
                Sound.DistantPackBed.MeanLoad = float(FMath::Clamp(LoadNum / EnergySum, 0.0, 1.0));
                Sound.DistantPackBed.MeanDistM = float(FMath::Clamp(DistNum / EnergySum, 15.0, 250.0));
                Sound.DistantPackBed.MeanWetSpray = float(FMath::Clamp(WetNum / EnergySum, 0.0, 1.0));
            }
        }
    }
    else if (RaceCars.Num() > 1)
    {
        FVector CamPos, ListenerVelMps;
        FRotator CamRot;
        ComputeAudioListener(CamPos, CamRot, ListenerVelMps);
        const FVector FocusPos = Focus->GetActorLocation();

        struct FRivalCandidate
        {
            int32 CarIndex = 0;
            const ATourDriver* Car = nullptr;
            double DistM = 0.;
            double ScoreDistM = 0.;
            FVector CarPos = FVector::ZeroVector;
        };
        TArray<FRivalCandidate, TInlineAllocator<24>> Candidates;
        TArray<FVector, TInlineAllocator<24>> ActiveCarPositions;
        constexpr double MaxRivalDistM = 255.;
        constexpr double HysteresisBonusM = 4.;

        for (int32 I = 0; I < RaceCars.Num(); ++I)
        {
            const ATourDriver* Car = RaceCars[I].Get();
            if (!IsValid(Car) || Car == Focus || !Car->Chassis) continue;
            const FVector CarPos = Car->GetActorLocation();
            const double DistM = ((CarPos - FocusPos) * .01).Size();
            if (!FMath::IsFinite(DistM) || DistM > MaxRivalDistM) continue;
            const bool bWasActive = LastAudioRivalIndices.Contains(I);
            Candidates.Add({I, Car, DistM, bWasActive ? (DistM - HysteresisBonusM) : DistM, CarPos});
            ActiveCarPositions.Add(CarPos);
        }
        Candidates.Sort([](const FRivalCandidate& A, const FRivalCandidate& B)
        {
            return A.ScoreDistM < B.ScoreDistM;
        });

        LastAudioRivalIndices.Reset();
        const int32 Selected = FMath::Min(Candidates.Num(), TourSound::MaxRivals);
        Sound.NumRivals = uint8(Selected);
        for (int32 S = 0; S < Selected; ++S)
        {
            const FRivalCandidate& C = Candidates[S];
            LastAudioRivalIndices.Add(C.CarIndex);
            const ATourDriver* Car = C.Car;

            FVector RivalVelMps = Car->Chassis->GetPhysicsLinearVelocity() * .01;
            if (!FMath::IsFinite(RivalVelMps.X) || !FMath::IsFinite(RivalVelMps.Y) || !FMath::IsFinite(RivalVelMps.Z))
                RivalVelMps = FVector::ZeroVector;

            // Unified Dual-Anchor Spatializer geometry (15..30 m pan blend, ego distance, camera Doppler).
            const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                C.CarPos, RivalVelMps, Car->GetActorForwardVector(),
                FocusPos, CamPos, CamRot, ListenerVelMps);
            const float Occl = TourAudio::ComputeRivalGeometricOcclusion(
                CamPos, C.CarPos, Focus->Route, Focus->LastRoadEdge, Sound, ActiveCarPositions, -1);
            FillRivalSlot(Sound.RivalSlots[S], C.CarIndex, Car, Geom, Geom.DistanceM, Occl);
            if (S < TourSound::MaxHeroRivals && Geom.DistanceM < 55.f)
            {
                QueryRivalLocalWall(Focus->Route, Car->LastRoadEdge, C.CarPos, CamPos, CamRot,
                    Sound.RivalSlots[S].WallDistM, Sound.RivalSlots[S].WallPan);
            }
        }

        // Audio 3.0B Pillar 5 + Wave 4.0A: Aggregate distant pack cars (#8..#N within 250 m) with split EnergyL/EnergyR stereo width.
        if (Candidates.Num() > Selected)
        {
            double EnergySum = 0.0, EnergyLSum = 0.0, EnergyRSum = 0.0;
            double PanNum = 0.0, RpmNum = 0.0, LoadNum = 0.0, DistNum = 0.0, WetNum = 0.0;
            uint8 OverflowCnt = 0u;
            const FRotationMatrix CamMat(CamRot);
            const FVector CamRight = CamMat.GetScaledAxis(EAxis::Y);
            for (int32 K = Selected; K < Candidates.Num(); ++K)
            {
                const FRivalCandidate& C = Candidates[K];
                if (C.DistM >= 250.0) continue;
                const double W = FMath::Pow(14.0 / FMath::Max(C.DistM, 14.0), 0.72)
                    * (1.0 - FMath::SmoothStep(150.0, 250.0, C.DistM));
                if (W <= 1e-4) continue;
                const FVector RelM = (C.CarPos - CamPos) * 0.01;
                const double Pan = FMath::Clamp((RelM | CamRight) / FMath::Max(C.DistM, 1.5), -1.0, 1.0);
                const TourSound::FFrame& Src = C.Car->LastSoundFrame;
                EnergySum += W;
                EnergyLSum += W * (0.5 * (1.0 - Pan));
                EnergyRSum += W * (0.5 * (1.0 + Pan));
                PanNum += W * Pan;
                RpmNum += W * double(Src.Rpm);
                LoadNum += W * double(Src.Throttle);
                DistNum += W * C.DistM;
                WetNum += W * double(Src.TrackWetnessGlobal * FMath::SmoothStep(25.f, 160.f, Src.SpeedKph));
                ++OverflowCnt;
            }
            if (OverflowCnt > 0u && EnergySum > 1e-4)
            {
                Sound.DistantPackBed.CarCount = OverflowCnt;
                Sound.DistantPackBed.Energy = float(FMath::Clamp(EnergySum, 0.0, 2.5));
                Sound.DistantPackBed.EnergyL = float(FMath::Clamp(EnergyLSum, 0.0, 2.5));
                Sound.DistantPackBed.EnergyR = float(FMath::Clamp(EnergyRSum, 0.0, 2.5));
                Sound.DistantPackBed.Pan = float(FMath::Clamp(PanNum / EnergySum, -1.0, 1.0));
                Sound.DistantPackBed.MeanRpm = float(FMath::Clamp(RpmNum / EnergySum, 1200.0, 9200.0));
                Sound.DistantPackBed.MeanLoad = float(FMath::Clamp(LoadNum / EnergySum, 0.0, 1.0));
                Sound.DistantPackBed.MeanDistM = float(FMath::Clamp(DistNum / EnergySum, 15.0, 250.0));
                Sound.DistantPackBed.MeanWetSpray = float(FMath::Clamp(WetNum / EnergySum, 0.0, 1.0));
            }
        }
    }

    // Post-finish choreography audio ducking & warm 1st-order LPF on vehicle buses 0..6.
    // UIAndRaceSignals (bus 7) stays strictly at 1.0 so finish chimes cut cleanly through.
    const float DuckGain = FMath::Clamp(FinishPresentation.AudioDuckGain, 0.f, 1.f);
    for (int32 BusIdx = 0; BusIdx < static_cast<int32>(TourSound::EAudioBus::UIAndRaceSignals); ++BusIdx)
    {
        Sound.BusTrim[BusIdx] = DuckGain;
    }
    Sound.TvCameraCutId = TvCameraCutId;
    if (bTvAudioMode)
    {
        // Smoothly mute ego on-board buses while preserving trackside RivalPowertrain, Impacts, Ambience/Underpass Reverb & UI.
        // Audio-thread TvCameraCutId state machine executes frame-rate-independent 12 ms symmetric fade-out -> snap -> fade-in.
        Sound.BusTrim[static_cast<int32>(TourSound::EAudioBus::EgoPowertrain)] = 0.f;
        Sound.BusTrim[static_cast<int32>(TourSound::EAudioBus::TiresAndSurface)] = 0.f;
        Sound.BusTrim[static_cast<int32>(TourSound::EAudioBus::BrakesAndAssists)] = 0.f;
        Sound.BusTrim[static_cast<int32>(TourSound::EAudioBus::AeroWind)] = 0.f;
    }
    Sound.BusTrim[static_cast<int32>(TourSound::EAudioBus::UIAndRaceSignals)] = 1.f;
    Sound.VehicleLpfAlpha = FMath::Clamp(FinishPresentation.AudioLpfAlpha, 0.f, 1.f);

    if (bHasOfflineAudio && !bTvAudioMode && LastAudioFocusCarIndex != FocusCarIndex
        && OfflineAudioCapturer->GetCapturedVideoFrames() > 0)
    {
        OfflineAudioCapturer->ResetDrive();
    }
    LastAudioFocusCarIndex = FocusCarIndex;
    LastAudioRpm = Sound.Rpm;
    if (DriveSound) DriveSound->Publish(Sound);
    if (bHasOfflineAudio)
    {
        const double NowSec = GetWorld() ? GetWorld()->GetTimeSeconds() : Time;
        OfflineAudioCapturer->StageFrame(Sound, NowSec);
    }
}

void ATourDriver::OnStartSequenceEvent(const TourStart::FStartSequenceEvent& Event)
{
    const bool bHasOfflineAudio = OfflineAudioCapturer && OfflineAudioCapturer->IsOpen();
    if (!DriveSound && !bHasOfflineAudio) return;
    switch (Event.Kind)
    {
        case TourStart::EStartEventKind::RedLightLit:
            if (DriveSound) DriveSound->TriggerStartTone(TourSound::EStartToneKind::RedLightBeep, uint8(FMath::Clamp(Event.LightIndex, 0, 255)));
            if (bHasOfflineAudio) OfflineAudioCapturer->TriggerStartTone(TourSound::EStartToneKind::RedLightBeep, uint8(FMath::Clamp(Event.LightIndex, 0, 255)));
            break;
        case TourStart::EStartEventKind::LightsOutGo:
            if (DriveSound) DriveSound->TriggerStartTone(TourSound::EStartToneKind::LightsOutGo, 0);
            if (bHasOfflineAudio) OfflineAudioCapturer->TriggerStartTone(TourSound::EStartToneKind::LightsOutGo, 0);
            break;
        default:
            break;
    }
}
