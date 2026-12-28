#pragma once

#include "CoreMinimal.h"
#include <type_traits>

// Wave 0 Frozen Single-Source-of-Truth (SSOT) POD contracts for the Dynamic Rain,
// Static Drainage & 20 Hz Dynamic Dry-Line system across all 4 FIA circuits.
//
// Pure POD header: CoreMinimal.h + <type_traits> ONLY (zero UObject / Engine /
// Renderer / Audio / Physics includes) so Track (20 Hz GT PDE), Physics (960 Hz Chaos PT),
// AI (60 Hz GT), Rendering (GT -> RT GPU mirror), and Audio consume one lock-free contract.
namespace TourWetness
{
    // --- Frozen Power-of-Two Frenet Grid Constants (2048 x 64 x 4 B = 512 KB) ---
    inline constexpr int32  NumStations            = 2048;              // longitudinal bins (bitmask wrap & 2047)
    inline constexpr int32  StationMask            = NumStations - 1;   // 2047, zero-modulo ring wrap
    inline constexpr int32  NumLateral             = 64;                // lateral bins covering +/-(HalfWidth + 3 m)
    inline constexpr int32  GridTexelCount         = NumStations * NumLateral; // 131,072 texels = 512 KB
    inline constexpr double LateralMarginM         = 3.0;               // m, corridor margin beyond paved white line
    inline constexpr double LateralMarginCm        = LateralMarginM * 100.0; // 300.0 cm
    inline constexpr float  MaxWaterDepthMm        = 12.0f;             // mm, G-channel saturation ceiling (0.047 mm/LSB)
    inline constexpr float  PuddleDepthThresholdMm = 1.5f;              // mm, standing-water puddle onset (G >= 0.125)
    inline constexpr float  StaticRubberDryBonus   = 0.06f;             // dimensionless, +6% dry rubbered-line gain
    inline constexpr float  StaticRubberWetPenalty = 0.13f;             // dimensionless, -13% wet polished-rubber penalty
    inline constexpr float  RubberInversionDepthMm = 0.25f;             // mm, depth at which wet rubber inversion completes

    // Authorable per-circuit FIA drainage / puddle / canopy evaporation zone.
    struct FDrainageZoneSpec
    {
        double StartM          = 0.0;   // m, zone start station along circuit
        double EndM            = 0.0;   // m, zone end station along circuit
        float  LatNormMin      = 0.0f;  // [0..1], normalized lateral corridor lower bound (0=left, 0.5=center, 1=right)
        float  LatNormMax      = 1.0f;  // [0..1], normalized lateral corridor upper bound
        float  DrainageScale   = 1.0f;  // dimensionless, local drainage rate multiplier (<1 = pooling, >1 = fast runoff)
        float  BasinCapacityMm = 0.0f;  // mm [0..12], standing-water retention depth before sheet-flow drainage
        float  CanopyEvapScale = 1.0f;  // dimensionless, evaporation multiplier (<1 = dense tree canopy shade)
    };
    static_assert(std::is_trivially_copyable_v<FDrainageZoneSpec>,
        "FDrainageZoneSpec must remain trivially copyable POD.");

    // Global weather environmental state published at 20 Hz on GT (read-only by PT/AI/Rendering/Audio).
    struct FWeatherEnvState
    {
        float RainRateMmPerHr  = 0.f;   // mm/h, WMO rainfall rate
        float AmbientTempC     = 22.f;  // C, ambient air temperature
        float DryTrackTempC    = 35.f;  // C, dry baseline track temperature
        float WaterTempC       = 19.f;  // C, rain & standing-water temperature (~Ambient - 3 C)
        float RelativeHumidity = 0.55f; // [0..1]
        float WindSpeedMps     = 2.0f;  // m/s
        float SolarIrradiance  = 0.8f;  // [0..1], 0=heavy overcast/rain, 1=direct clear sun
        float CloudCover       = 0.2f;  // [0..1]
        float SimTimeS         = 0.f;   // s, deterministic weather simulation clock (frozen while paused)
        uint8 bWetActive       = 0;     // 0 = pure dry fast short-circuit (0 B/s GPU, bit-identical dry baseline)
        uint8 Padding[3]       = {};
    };
    static_assert(std::is_trivially_copyable_v<FWeatherEnvState>,
        "FWeatherEnvState must remain trivially copyable POD.");

    // Canonical monotonic Frenet UV2 mapping shared identically by Track UV2 geometry builders,
    // 20 Hz PDE solver, 960 Hz Chaos SampleFast(), AI queries, and HLSL shader sampling.
    //   u = Wrap01(StationM / TrackLengthM)
    //   v = Clamp01(0.5 + 0.5 * SignedLateralM / (HalfWidthM + LateralMarginM))
    FORCEINLINE void ComputeFrenetUV(
        double StationM, double TrackLengthM,
        double SignedLateralM, double HalfWidthM,
        double& OutU, double& OutV)
    {
        if (TrackLengthM > 1.e-6)
        {
            const double RawU = StationM / TrackLengthM;
            OutU = RawU - FMath::FloorToDouble(RawU);
            if (OutU >= 1.0 || OutU < 0.0)
            {
                OutU = 0.0;
            }
        }
        else
        {
            OutU = 0.0;
        }
        const double CorridorHalfM = FMath::Max(1.0, HalfWidthM) + LateralMarginM;
        OutV = FMath::Clamp(0.5 + 0.5 * (SignedLateralM / CorridorHalfM), 0.0, 1.0);
    }

    // Helper: pack/unpack static field A channel (hi4 = CanopyEvap [0..1], lo4 = StaticRubber [0..1]).
    FORCEINLINE uint8 PackCanopyAndRubber(float CanopyEvap01, float StaticRubber01)
    {
        const uint8 Hi4 = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt(CanopyEvap01 * 15.f), 0, 15));
        const uint8 Lo4 = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt(StaticRubber01 * 15.f), 0, 15));
        return static_cast<uint8>((Hi4 << 4) | Lo4);
    }

    FORCEINLINE float UnpackCanopyEvap(uint8 PackedA)
    {
        return static_cast<float>((PackedA >> 4) & 0x0Fu) * (1.f / 15.f);
    }

    FORCEINLINE float UnpackStaticRubber(uint8 PackedA)
    {
        return static_cast<float>(PackedA & 0x0Fu) * (1.f / 15.f);
    }

    FORCEINLINE uint8 QuantizeUnitToU8(float Value01)
    {
        return static_cast<uint8>(FMath::Clamp(FMath::RoundToInt(Value01 * 255.f), 0, 255));
    }

    FORCEINLINE uint8 QuantizeDepthMmToU8(float DepthMm)
    {
        return QuantizeUnitToU8(DepthMm / MaxWaterDepthMm);
    }

    // Immutable static terrain drainage field baked once per circuit (2048 x 64 x 4 B = 512 KB).
    // Channel packing in FColor (BGRA in memory, direct .R/.G/.B/.A field access):
    //   R = DrainageRate [0..1]
    //   G = BasinCapacity (0..12 mm mapped to 0..255)
    //   B = RainExposure [0..1] (0 = strictly covered under Suzuka bridge deck / Monza Sopraelevata)
    //   A = hi4 CanopyEvap [0..1] | lo4 StaticRubber [0..1]
    struct FTrackDrainageStaticField
    {
        double TrackLengthM = 0.0;
        TArray<FColor> PackedRGBA8; // GridTexelCount (131,072) entries = 512 KB

        bool IsValid() const
        {
            return TrackLengthM > 1.0 && PackedRGBA8.Num() == GridTexelCount;
        }
    };
    static_assert(sizeof(FColor) == 4, "FColor must be 4 bytes to match PF_B8G8R8A8 GPU mirror.");

    // Immutable lock-free wetness & dynamic dry-line snapshot published at 20 Hz by Track GT
    // and consumed concurrently by 960 Hz Chaos PT, 60 Hz AI, and GT->RT GPU texture upload.
    // Direct PF_B8G8R8A8 GPU mirror (512 KB):
    //   R = SurfaceWetness   [0..1]
    //   G = WaterDepth       [0..12 mm] (0.047 mm/LSB)
    //   B = DryLineClearance [0..1]
    //   A = DrainageAndFlow  [0..1]
    struct FTourWetnessSnapshot
    {
        uint64 Generation   = 0;
        double TrackLengthM = 0.0;
        FWeatherEnvState Env;
        TArray<FColor> PackedRGBA8; // GridTexelCount (131,072) entries = 512 KB
        TSharedPtr<const FTrackDrainageStaticField> StaticField;

        struct FSample
        {
            float SurfaceWetness   = 0.f; // [0..1], R channel
            float WaterDepthMm     = 0.f; // [0..12] mm, G channel * MaxWaterDepthMm
            float DryLineClearance = 0.f; // [0..1], B channel
            float DrainageAndFlow  = 0.f; // [0..1], A channel
            float BasinCapacityMm  = 0.f; // [0..12] mm, static terrain retention depth
            float RainExposure     = 1.f; // [0..1], 0 = under overhead bridge deck
            float RubberDensity    = 0.f; // [0..1], static racing-line rubber deposit
            float CanopyEvapScale  = 1.f; // [0..1], tree-canopy shade evaporation scale
        };

        FORCEINLINE bool IsWetActive() const
        {
            return Env.bWetActive != 0 && TrackLengthM > 1.0 && PackedRGBA8.Num() == GridTexelCount;
        }

        // Lock-free O(1) bilinear lookup (~6-10 ns, zero modulo via & 2047 bitmask wrap).
        // Arguments are in UE centimeters matching FTourTiles::QueryFootprintEx projection units.
        FORCEINLINE FSample SampleFast(double AlongCm, double SignedAcrossCm, double HalfWidthCm) const
        {
            FSample Out;
            if (!IsWetActive())
            {
                return Out;
            }

            const double TrackLenCm = TrackLengthM * 100.0;
            const double RawU = AlongCm / TrackLenCm;
            double U = RawU - FMath::FloorToDouble(RawU);
            if (U >= 1.0 || U < 0.0) U = 0.0;

            const double CorridorHalfCm = FMath::Max(100.0, HalfWidthCm) + LateralMarginCm;
            const double V = FMath::Clamp(0.5 + 0.5 * (SignedAcrossCm / CorridorHalfCm), 0.0, 1.0);

            const double Fs = U * static_cast<double>(NumStations);
            const double FsFloor = FMath::FloorToDouble(Fs);
            const int32 S0 = static_cast<int32>(FsFloor) & StationMask;
            const int32 S1 = (S0 + 1) & StationMask;
            const float Ts = static_cast<float>(Fs - FsFloor);

            const double Fl = V * static_cast<double>(NumLateral - 1);
            const int32 L0 = FMath::Clamp(static_cast<int32>(Fl), 0, NumLateral - 2);
            const int32 L1 = L0 + 1;
            const float Tl = static_cast<float>(Fl - static_cast<double>(L0));

            const float W00 = (1.f - Ts) * (1.f - Tl);
            const float W01 = (1.f - Ts) * Tl;
            const float W10 = Ts * (1.f - Tl);
            const float W11 = Ts * Tl;

            const int32 Row0 = S0 * NumLateral;
            const int32 Row1 = S1 * NumLateral;
            const FColor* RESTRICT DynData = PackedRGBA8.GetData();
            const FColor C00 = DynData[Row0 + L0];
            const FColor C01 = DynData[Row0 + L1];
            const FColor C10 = DynData[Row1 + L0];
            const FColor C11 = DynData[Row1 + L1];

            constexpr float Inv255 = 1.f / 255.f;
            Out.SurfaceWetness   = (W00 * C00.R + W01 * C01.R + W10 * C10.R + W11 * C11.R) * Inv255;
            Out.WaterDepthMm     = (W00 * C00.G + W01 * C01.G + W10 * C10.G + W11 * C11.G) * (Inv255 * MaxWaterDepthMm);
            Out.DryLineClearance = (W00 * C00.B + W01 * C01.B + W10 * C10.B + W11 * C11.B) * Inv255;
            Out.DrainageAndFlow  = (W00 * C00.A + W01 * C01.A + W10 * C10.A + W11 * C11.A) * Inv255;

            if (StaticField.IsValid() && StaticField->IsValid())
            {
                const FColor* RESTRICT StatData = StaticField->PackedRGBA8.GetData();
                const FColor S00 = StatData[Row0 + L0];
                const FColor S01 = StatData[Row0 + L1];
                const FColor S10 = StatData[Row1 + L0];
                const FColor S11 = StatData[Row1 + L1];

                Out.BasinCapacityMm = (W00 * S00.G + W01 * S01.G + W10 * S10.G + W11 * S11.G) * (Inv255 * MaxWaterDepthMm);
                Out.RainExposure    = (W00 * S00.B + W01 * S01.B + W10 * S10.B + W11 * S11.B) * Inv255;
                Out.RubberDensity   = W00 * UnpackStaticRubber(S00.A) + W01 * UnpackStaticRubber(S01.A)
                                    + W10 * UnpackStaticRubber(S10.A) + W11 * UnpackStaticRubber(S11.A);
                Out.CanopyEvapScale = W00 * UnpackCanopyEvap(S00.A)   + W01 * UnpackCanopyEvap(S01.A)
                                    + W10 * UnpackCanopyEvap(S10.A)   + W11 * UnpackCanopyEvap(S11.A);
            }
            return Out;
        }

        // SI meter convenience wrapper forwarding directly to SampleFast.
        FORCEINLINE FSample SampleFastM(double StationM, double SignedLateralM, double HalfWidthM) const
        {
            return SampleFast(StationM * 100.0, SignedLateralM * 100.0, HalfWidthM * 100.0);
        }
    };

    // Game-thread 20 Hz swept-segment tire water evacuation input (sorted by ascending CarId).
    struct FWheelTrackPass
    {
        uint64 CarId        = 0;
        double PrevStationM = 0.0;
        double PrevLateralM = 0.0;
        double CurStationM  = 0.0;
        double CurLateralM  = 0.0;
        double HalfWidthM   = 7.5;
        double SpeedMps     = 0.0;
        double LoadN        = 0.0;
        double TireWidthM   = 0.305;
        double TreadTempC   = 65.0;
        float  VoidFraction = 0.0f;  // [0..1] tread void ratio (0=Slick, 0.32=WHB, 0.22=PS4S)
        float  TreadDepthMm = 0.0f;  // mm (0=Slick, 6.5=WHB, 5.5=PS4S)
        uint8  CompoundKind = 0;     // 0=Slick, 1=Wet, 2=RoadSport
        uint8  bSupported   = 0;
        uint8  Padding[2]   = {};
    };
    static_assert(std::is_trivially_copyable_v<FWheelTrackPass>,
        "FWheelTrackPass must remain trivially copyable POD.");

    // Lightweight AI read-only sample returned by FTrackWetnessFieldView::QuerySurfaceWetnessAndGrip.
    struct FSurfaceWetnessSample
    {
        double WaterFilmMm      = 0.0; // mm, local standing/film water depth h(s,d)
        double WetnessFrac      = 0.0; // [0..1], normalized micro-surface wetness
        double RubberDeposit    = 0.0; // [0..1], static racing-line rubber density
        double DryLineFactor    = 0.0; // [0..1], vehicle-carved dynamic dry-line clearance
        double LocalMuScale     = 1.0; // dimensionless, rubber-inversion-aware local surface mu factor
        double RollingDragScale = 1.0; // dimensionless, baseline water rolling drag multiplier
        double RainExposure     = 1.0; // [0..1], 0 = under overhead bridge
        uint8  SurfaceKind      = 0;   // matches TourTire::ESurface / TourSlip::ESurfaceKind
        bool   bIsPuddle        = false;
    };

    // Lightweight non-owning AI read-only view over FTourWetnessSnapshot (zero heap alloc/tick).
    struct FTrackWetnessFieldView
    {
        const FTourWetnessSnapshot* Snapshot = nullptr;
        double DefaultHalfWidthM  = 7.5;  // m, fallback carriageway half-width when caller omits it
        double GlobalRainIntensity = 0.0; // [0..1]
        double MeanTrackWetness    = 0.0; // [0..1]
        bool   bWetActive          = false;

        FORCEINLINE bool IsWetActive() const
        {
            return bWetActive && Snapshot != nullptr && Snapshot->IsWetActive();
        }

        // O(1) lock-free Frenet query for AI 4.3 Lattice, 31-point braking lookahead & split-mu yaw guard.
        FORCEINLINE FSurfaceWetnessSample QuerySurfaceWetnessAndGrip(
            double StationM, double LateralM, double HalfWidthM = -1.0) const
        {
            FSurfaceWetnessSample Out;
            if (!IsWetActive())
            {
                return Out;
            }
            const double EffHalfW = (HalfWidthM > 0.5) ? HalfWidthM : DefaultHalfWidthM;
            const FTourWetnessSnapshot::FSample S = Snapshot->SampleFastM(StationM, LateralM, EffHalfW);
            Out.WaterFilmMm   = static_cast<double>(S.WaterDepthMm);
            Out.WetnessFrac   = static_cast<double>(S.SurfaceWetness);
            Out.RubberDeposit = static_cast<double>(S.RubberDensity);
            Out.DryLineFactor = static_cast<double>(S.DryLineClearance);
            Out.RainExposure  = static_cast<double>(S.RainExposure);
            Out.bIsPuddle     = (S.WaterDepthMm >= PuddleDepthThresholdMm);

            // Smooth dry->wet rubber-line grip inversion (+6% dry -> -13% wet at >= 0.25 mm).
            const double InvT = FMath::Clamp(Out.WaterFilmMm / static_cast<double>(RubberInversionDepthMm), 0.0, 1.0);
            const double SmoothT = InvT * InvT * (3.0 - 2.0 * InvT);
            const double RubberFactor = 1.0 + Out.RubberDeposit * FMath::Lerp(
                static_cast<double>(StaticRubberDryBonus),
                -static_cast<double>(StaticRubberWetPenalty),
                SmoothT);
            Out.LocalMuScale     = FMath::Max(0.25, RubberFactor);
            Out.RollingDragScale = 1.0 + 0.18 * Out.WetnessFrac;
            Out.SurfaceKind      = (Out.WetnessFrac >= 0.15) ? 1u : 0u; // 1=WetAsphalt, 0=DryAsphalt
            return Out;
        }
    };
}
