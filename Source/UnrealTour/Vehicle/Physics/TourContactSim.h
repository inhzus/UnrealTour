#pragma once
#include "TourContact.h"
#include "TourCollisionModel.h"
#include "../../Input/TourFfbChannel.h"
#include "../../Track/TourGroundSurfaceGrid.h"

namespace TourCircuit { struct FTourCircuitSurvey; }
namespace TourDrive { struct FRoute; }
struct FTourTiles;
class ATourTrack;
class ATourDriver;
class FTourContactSimManager;
class UPrimitiveComponent;

namespace TourContactSim
{
    // [Source] Matches CircuitRoad.cpp / TourDrive::FTrackLimits::KerbWidthCm (103 cm FIA concrete kerb width).
    inline constexpr double KerbPhysicalWidthCm = 103.0;     // cm, physical 3D concrete kerb width
    // [Source] Matches TourMode.cpp FTrackLimits longitudinal kerb envelope threshold (> 0.05).
    inline constexpr double KerbEnvelopeThreshold = 0.05;    // dimensionless, longitudinal bend kerb envelope threshold
    // [Tuned] Signed front left-vs-right 3D kerb relief kickback gain into 960 Hz FFB channel.
    inline constexpr double FfbKerbImpulseNmPerM = 60.0;     // N*m/m, kerb height-range differential kickback gain
    inline constexpr double FfbKerbImpulseMaxNm = 3.0;       // N*m, maximum transient kerb kickback impulse
    // [Real/Tuned] Bosch M5 GT3 ABS hydraulic pulse overlay on steering-wheel FFB (8-16 Hz).
    inline constexpr double FfbAbsPulseMaxNm = 0.90;         // N*m, peak ABS hydraulic wheel pulse amplitude
    inline constexpr double FfbAbsBaseHz = 8.0;              // Hz, Bosch M5 base solenoid pulse frequency
    inline constexpr double FfbAbsSpanHz = 8.0;              // Hz, Bosch M5 solenoid frequency span (8..16 Hz)
    // [Real/Tuned] FIA pea-gravel trap FFB stone chatter (23 + 39 Hz broadband) & asymmetric plowing tug.
    inline constexpr double FfbGravelChatterMaxNm = 1.65;    // N*m, peak broadband gravel stone chatter rim torque
    inline constexpr double FfbGravelPrimaryHz = 23.0;       // Hz, primary raked gravel ridge / stone impact carrier
    inline constexpr double FfbGravelSecondaryHz = 39.0;     // Hz, incommensurate loose pebble chatter harmonic
    inline constexpr double FfbGravelSecondaryWeight = 0.45; // dimensionless, secondary harmonic blend weight
    inline constexpr double FfbGravelSpeedOnsetMps = 2.0;    // m/s (7.2 km/h), gravel chatter speed gate onset
    inline constexpr double FfbGravelSpeedFullMps = 22.0;    // m/s (79.2 km/h), gravel chatter full amplitude speed
    inline constexpr double FfbGravelAsymTugMaxNm = 1.15;    // N*m, asymmetric L/R gravel plowing pull into rim torque
    inline constexpr double FfbSurfaceImpulseMaxNm = 3.50;   // N*m, legacy combined surface clamp reference
    // [Tuned] Physics 1.6 decoupled 5-channel clamps (Channel B continuous surface texture & Channel C physical wheel modal/flatspot).
    inline constexpr double FfbSurfaceTextureMaxNm = 2.40;   // N*m, Channel B soft-clamp (Gravel + Wet puddle texture)
    inline constexpr double FfbWheelModalMaxNm = 3.00;       // N*m, Channel C soft-clamp (Unsprung modal + Flatspot 1x harmonic)
    // [Tuned] Subtle bounded ABS-off front-tire braking lockup scrub chatter on 960 Hz DirectInput8 FFB (RFC Item 198 Sec. 4.2).
    inline constexpr double FfbFrontLockupOnset = 0.25;      // dimensionless, front LockupIntensity onset threshold
    inline constexpr double FfbFrontLockupMaxNm = 0.55;      // N*m, peak front-lockup scrub chatter rim torque
    inline constexpr double FfbFrontLockupMinHz = 22.0;      // Hz, lower front-lockup chatter frequency at onset
    inline constexpr double FfbFrontLockupMaxHz = 32.0;      // Hz, upper front-lockup chatter frequency at full lockup
    // [Real/Tuned] Wave 1B wet standing-water puddle FFB chatter (32/58 Hz broadband, <= 1.2 N*m)
    // routed through existing FTourFfbSnapshot::KerbImpulseNm (preserves sizeof(FTourFfbSnapshot) == 64).
    inline constexpr double FfbWetChatterMaxNm = 1.20;       // N*m, peak wet puddle splash chatter rim torque
    inline constexpr double FfbWetPrimaryHz = 32.0;          // Hz, primary puddle bow-wave impact frequency
    inline constexpr double FfbWetSecondaryHz = 58.0;        // Hz, secondary incommensurate spray chatter harmonic
    inline constexpr double FfbWetSecondaryWeight = 0.45;    // dimensionless, secondary harmonic blend weight
    inline constexpr double FfbWetDepthOnsetMm = 0.50;       // mm, water depth onset for puddle chatter
    inline constexpr double FfbWetDepthFullMm = 4.00;        // mm, water depth reaching full puddle chatter
    inline constexpr double FfbWetSpeedOnsetMps = 8.0;       // m/s (28.8 km/h), wet chatter speed gate onset
    inline constexpr double FfbWetSpeedFullMps = 55.0;       // m/s (198 km/h), wet chatter full amplitude speed

    // [Real] FIA painted track-edge white line band [-16, 0] cm (strictly outside FlatAsphaltMaxCornerBeyondCm = -25 cm)
    // and Monza anti-cut yellow sausage kerb band [146, 194] cm (matches MonzaCircuitBuilder.cpp).
    inline constexpr double PaintedEdgeLineInnerCm = -16.0;  // cm, inner edge of 16 cm FIA white boundary stripe
    inline constexpr double PaintedEdgeLineOuterCm = 0.0;    // cm, outer edge of white boundary stripe
    inline constexpr double MonzaSausageKerbStartCm = 146.0; // cm, Monza chicane anti-cut sausage kerb inner offset
    inline constexpr double MonzaSausageKerbEndCm = 194.0;   // cm, Monza chicane anti-cut sausage kerb outer offset

    // [Source/Rationale] Wave B-2 Flat-Asphalt Fast Path thresholds (cm, matching CenterBeyond units):
    // Wheel footprints strictly > 0.50 m inside the painted track edge (CenterBeyond < -50 cm)
    // have max corner reach -50 + 19.45 = -30.55 cm, strictly clear of painted lines ([-16, 0] cm),
    // FIA kerbs ([0, 103] cm), verges, and barriers.
    inline constexpr double FlatAsphaltFastPathMarginCm = -50.0;  // cm (-0.50 m inside track edge)
    inline constexpr double FlatAsphaltMaxCornerBeyondCm = -25.0; // cm (strict corner clearance inside white line)
    inline constexpr double FlatAsphaltTriFilterBeyondCm = -17.0; // cm (excludes white lines [-16..0], kerbs, verges)

    // [Real/Tuned] Wave 0 Figure-8 3D crossover multi-deck cell detection & lock-free Z-window constants.
    inline constexpr int32  MultiDeckMinRingGapEdges = 30;    // [Tuned] edges (> ~60 m along track) separating distinct crossing decks
    inline constexpr double MultiDeckMinDeltaZCm     = 300.0; // [Real] cm (3.0 m), < 0.42 * 720 cm bridge vertical separation
    inline constexpr double MultiDeckCeilingMarginCm = 220.0; // [Tuned] cm (+2.20 m above wheel center; rejects +7.2 m overpass while keeping underpass)

    // Physical track surface classification decoupled from camera sin(pi*Across/103) rumble taper:
    // 0 = dry asphalt, 2 = kerb (including Monza [146..194] cm sausage kerbs), 3 = grass,
    // 4 = gravel, 5 = paved runoff, 6 = painted line (when bIncludePaintedLine == true).
    bool IsMonzaSausageKerb(const TourCircuit::FTourCircuitSurvey& Survey, double AlongCm, double AcrossCm, double BeyondCm);
    double ComputePaintedLineFraction(const TourCircuit::FTourCircuitSurvey& Survey,
        double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm);
    int32 ClassifyTrackSurface(double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm);
    int32 ClassifyTrackSurface(const TourCircuit::FTourCircuitSurvey& Survey, double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm);
    int32 ClassifyTrackSurface(const TourCircuit::FTourCircuitSurvey& Survey,
        const TourCircuit::FGroundSurfaceGrid* SurfaceGrid,
        double WorldXCm, double WorldYCm,
        double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm);
    int32 ClassifyTrackSurfaceWithPaint(const TourCircuit::FTourCircuitSurvey& Survey,
        const TourCircuit::FGroundSurfaceGrid* SurfaceGrid,
        double WorldXCm, double WorldYCm,
        double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm,
        bool bIncludePaintedLine);

    // Deterministic 960 Hz FFB gravel stone chatter + L/R asymmetric plowing tug (N*m).
    // Returns exact 0.0 when both front gravel fractions are 0 (zero dry-asphalt/kerb change).
    double ComputeFfbGravelChatterNm(double LeftGravelFrac, double RightGravelFrac, double SpeedMps, double TimeS);

    // Deterministic 960 Hz DirectInput8 FFB front-lockup scrub chatter (22-32 Hz, <= 0.55 N*m).
    // Returns exact 0.0 when ABS is active or max front LockupIntensity <= FfbFrontLockupOnset (0.25).
    double ComputeFfbFrontLockupChatterNm(double LeftFrontLockup, double RightFrontLockup, bool bAbsActive, double TimeS);

    // Deterministic 960 Hz FFB wet standing-water puddle splash chatter (32/58 Hz, <= 1.20 N*m).
    // Returns exact 0.0 when both front water depths <= FfbWetDepthOnsetMm (0.50 mm).
    double ComputeFfbWetChatterNm(double LeftWaterDepthMm, double RightWaterDepthMm, double SpeedMps, double TimeS);

    // Runtime diagnostics for the single world-scoped batched Chaos FTourContactSimManager.
    struct FBatchStats
    {
        int32 ActiveManagers = 0;
        int32 RegisteredCars = 0;
        double LastBatchWallMs = 0.0;
        int32 LastBatchCars = 0;
    };
    FBatchStats GetBatchStats();

    // Test/benchmark toggles (default: parallel=true, fast-path=true).
    void SetForceSequentialForTest(bool bSequential);
    bool IsForceSequentialForTest();
    void SetFlatAsphaltFastPathEnabledForTest(bool bEnabled);
    bool IsFlatAsphaltFastPathEnabledForTest();

    // Immutable FTourTiles unit-test helpers (parity & speedup verification across Silverstone & Spa).
    TSharedPtr<const ::FTourTiles> CreateTilesFromFieldForTest(
        const TourContactGeometry::FTriangleField& Field,
        const TourDrive::FRoute& Route,
        const TSharedRef<const TourCircuit::FTourCircuitSurvey>& Survey,
        TSharedPtr<const TourCircuit::FGroundSurfaceGrid> SurfaceGrid = nullptr,
        bool bUseReferenceLinearScan = false);
    TSharedPtr<const ::FTourTiles> GetOrBuildTrackTiles(ATourTrack* Track, const TourDrive::FRoute& Route);
    bool CompareTilesBitIdenticalForTest(const ::FTourTiles& A, const ::FTourTiles& B, FString& OutDiff);
    bool SaveTilesToCacheForTest(const ::FTourTiles& Tiles, const FString& FileName, uint64 BuilderHash);
    TSharedPtr<const ::FTourTiles> LoadTilesFromCacheForTest(
        const FString& FileName, uint64 BuilderHash,
        const TourDrive::FRoute& Route,
        const TSharedRef<const TourCircuit::FTourCircuitSurvey>& Survey,
        TSharedPtr<const TourCircuit::FGroundSurfaceGrid> SurfaceGrid = nullptr);
    void QueryTilesFootprintForTest(
        const ::FTourTiles& Tiles,
        const FVector& CenterM,
        const FVector& LongAxis,
        const FVector& LatAxis,
        double HalfLengthM,
        double HalfWidthM,
        int32 Edge,
        bool bAllowFastPath,
        TourContactGeometry::FFootprint& Out,
        bool* bOutUsedFastPath = nullptr);
    void QueryTilesFootprintWithWetnessForTest(
        const ::FTourTiles& Tiles,
        const FVector& CenterM,
        const FVector& LongAxis,
        const FVector& LatAxis,
        double HalfLengthM,
        double HalfWidthM,
        int32 Edge,
        bool bAllowFastPath,
        const TourWetness::FTourWetnessSnapshot* WetnessSnapshot,
        TourContactGeometry::FFootprint& Out,
        TourBrakeSurface::FSubstepWetContact& OutWet,
        bool* bOutUsedFastPath = nullptr);
    void GetTilesAsphaltStatsForTest(
        const ::FTourTiles& Tiles,
        int32& OutTotalCells,
        int32& OutFastSafeCells,
        int32& OutTotalFaces,
        int32& OutAsphaltCellFaceRefs);
    int32 GetTilesMultiDeckCellCountForTest(const ::FTourTiles& Tiles);
}

struct FTourContactSim
{
    explicit FTourContactSim(ATourDriver& Driver, TSharedPtr<const FTourTiles> SharedTiles = nullptr);
    ~FTourContactSim();
    FTourContactSim(const FTourContactSim&) = delete;
    FTourContactSim& operator=(const FTourContactSim&) = delete;

#if WITH_DEV_AUTOMATION_TESTS
    static ATourDriver* SpawnTestDriverForTest(UWorld* World, ATourTrack* Track, const TourDrive::FRoute& Route,
        const FTransform& SlotTx, const FVector& InitialVelCm);
    static ATourDriver* SpawnCollisionTestDriverForTest(UWorld* World, ATourTrack* Track, const TourDrive::FRoute& Route,
        ETourVehicleId VehicleId, const FTransform& SlotTx, const FVector& InitialVelCm);
    static void RegisterTestBarrierComponentForTest(UWorld* World, UPrimitiveComponent* Component);
    static void UnregisterTestBarrierComponentForTest(UWorld* World, UPrimitiveComponent* Component);
    static void TeleportTestDriverForTest(ATourDriver* Driver, const FTransform& SlotTx, const FVector& VelCm);
    static void GetTestDriverMotionForTest(const ATourDriver* Driver, FVector& OutPosCm, FVector& OutVelCm,
        FVector& OutAngVelRad, FQuat& OutRot);
    static void DestroyTestDriverForTest(ATourDriver* Driver);
#endif

    TSharedPtr<const FTourTiles> GetTiles() const { return Tiles; }
    TSharedRef<FTourFfbChannel> GetFfbChannel() const { return FfbChannel; }
    void SetFfbConfig(bool bInActive, float InGain, float InDamping, bool bInInvert,
        float InRoadDetailGain = TourFfbConstants::DefaultFfbRoadDetailGain)
    {
        bFfbActive = bInActive;
        FfbGain = InGain;
        FfbDamping = InDamping;
        bFfbInvert = bInInvert;
        FfbRoadDetailGain = InRoadDetailGain;
    }
    void Stop();
    bool Begin(bool Active,int32 Edge,const TourContact::FControls& Controls);
    void Finish(double Dt);
    void Invalidate();
    int32 Contacts=4;
    double Slip=0.,Kerb=0.,Beyond[4]={},Amount[4]={};
    int32 SubstepsLast=0;
    int32 SubstepsFrame=0;
    int32 CallbacksLast=0;
    double CallbackDtMs=0.;
    double InnerStepMs=0.;
    double BatchWallMsLast=0.;
    int32 BatchCarsLast=0;
    bool bSolverClamped=false;
    int32 ClampedFrames=0;
    int32 SolverInnerHz=960;
    uint64 Epoch=1;
    TourContact::FForceLedger Ledger;
    TourContact::FContactPatchInfo PatchInfo[4];
    TourUltra::FContact Patches[4]{};
    FTourCollisionEvent LastCollisionEvent;
private:
    ATourDriver& Car;
    TSharedPtr<FTourContactSimManager> Manager;
    uint64 CarId=0;
    TSharedPtr<const struct FTourTiles> Tiles;
    TSharedRef<FTourFfbChannel> FfbChannel;
    TourPhysics::FStepPolicy Policy;
    uint64 Serial=0;
    bool bActive=false;
    bool bFfbActive=false;
    float FfbGain=TourFfbConstants::DefaultFfbGain;
    float FfbDamping=TourFfbConstants::DefaultFfbDamping;
    float FfbRoadDetailGain=TourFfbConstants::DefaultFfbRoadDetailGain;
    bool bFfbInvert=false;
};

// Appended loop/force telemetry (power.csv and telemetry.csv). The production
// ContactSim path reports the averaged callback force ledger; the legacy
// straight path reports an equivalent force-only estimate from the same
// per-wheel/contact/aero terms so the columns stay meaningful in both modes.
namespace TourLoopTelemetry
{
struct FValues
{
    double InnerMs=0.;
    int32 Clamped=0;
    double ForceFwd=0.,ForceRight=0.,ForceUp=0.;
    double TorqueFwd=0.,TorqueRight=0.,TorqueYaw=0.;
    double TireFx=0.,TireFy=0.,Normal=0.,AeroDown=0.,AeroDrag=0.,Kerb=0.,Floor=0.,Gravity=0.;
    double AlignTorque=0.;
    int32 ForceLagFrames=0;
    double CallbackDtMs=0.;
    int32 Callbacks=0,SubstepsFrame=0;
    uint64 Epoch=0;
};
inline FValues FromLedger(const TourContact::FForceLedger& L,double InnerMs,bool bClamped,const FQuat& Q,
    int32 ForceLagFrames=0,double CallbackDtMs=0.,int32 Callbacks=0,int32 SubstepsFrame=0,uint64 Epoch=0)
{
    FValues V;
    const FVector Fwd=Q.GetForwardVector(),Right=Q.GetRightVector(),Up=Q.GetUpVector();
    V.InnerMs=InnerMs;
    V.Clamped=bClamped?1:0;
    V.ForceFwd=L.Applied|Fwd;
    V.ForceRight=L.Applied|Right;
    V.ForceUp=L.Applied|Up;
    V.TorqueFwd=L.Torque|Fwd;
    V.TorqueRight=L.Torque|Right;
    V.TorqueYaw=L.Torque|Up;
    double SumFx=0.,SumFy=0.;
    for (int32 I=0; I<4; ++I) { SumFx+=L.WheelFx[I]; SumFy+=L.WheelFy[I]; }
    V.TireFx=SumFx;
    V.TireFy=SumFy;
    V.Normal=L.NormalSumN;
    V.AeroDown=L.DownforceN;
    V.AeroDrag=L.DragN;
    V.Kerb=L.Kerb|Up;
    V.Floor=L.Floor|Up;
    V.Gravity=L.GravityN;
    V.AlignTorque=L.AlignTorqueSumNm;
    V.ForceLagFrames=ForceLagFrames;
    V.CallbackDtMs=CallbackDtMs;
    V.Callbacks=Callbacks;
    V.SubstepsFrame=SubstepsFrame;
    V.Epoch=Epoch;
    return V;
}
inline TourContact::FForceLedger EstimateStraightLedger(const FQuat& Q,
    const TourUltra::FOutput& A,const TourUltra::FContact (&Patches)[4])
{
    TourContact::FForceLedger L;
    const FVector Fwd=Q.GetForwardVector(),Right=Q.GetRightVector(),Up=Q.GetUpVector();
    const FVector Fwd2=Fwd.GetSafeNormal2D();
    const FVector LatDir=FVector::UpVector^Fwd2;
    for (int32 I=0; I<4; ++I)
    {
        const FVector Fl=Fwd2*A.Wheel[I].LongitudinalN();
        const FVector Flat=LatDir*A.Wheel[I].LateralN;
        const FVector Fn=FVector::UpVector*Patches[I].LoadN;
        FVector Arm=Q.RotateVector(FVector(
            TourContact::Constants::CmToM*SU7Layout.Axle(I).X,
            TourContact::Constants::CmToM*SU7Layout.Axle(I).Y,0.));
        Arm.Z-=TourContact::NominalChassisOriginHeightM;
        L.TireLongitudinal+=Fl;
        L.TireLateral+=Flat;
        L.Normal+=Fn;
        L.TorqueTire+=Arm^(Fl+Flat);
        L.TorqueNormal+=Arm^Fn;
        L.WheelFx[I]=A.Wheel[I].LongitudinalN();
        L.WheelFy[I]=A.Wheel[I].LateralN;
        L.WheelFz[I]=Patches[I].LoadN;
        L.NormalSumN+=Patches[I].LoadN;
    }
    L.AeroDrag=-Fwd2*A.DragN;
    if (A.AeroWheelDownN[0]+A.AeroWheelDownN[1]+A.AeroWheelDownN[2]+A.AeroWheelDownN[3]>0.)
    {
        for (int32 I=0; I<4; ++I)
        {
            const FVector Fdw=-Up*A.AeroWheelDownN[I];
            const FVector Arm=Q.RotateVector(FVector(
                TourContact::Constants::CmToM*SU7Layout.Axle(I).X,
                TourContact::Constants::CmToM*SU7Layout.Axle(I).Y,0.));
            L.AeroDownforce+=Fdw;
            L.TorqueAero+=Arm^Fdw;
        }
    }
    else
    {
        L.AeroDownforce=-Up*A.DownN;
        const FVector Arm=Q.RotateVector(FVector(
            TourContact::Constants::CmToM*(TourContact::LegacySu7FrontAeroShare*SU7Layout.Base()-SU7Layout.Rear),0.,0.));
        L.TorqueAero+=Arm^L.AeroDownforce;
    }
    L.AeroSide=Right*A.AeroSideN;
    L.TorqueAero+=FVector(0.,0.,A.AeroYawMomentNm);
    L.DownforceN=A.DownN;
    L.DragN=A.DragN;
    L.Applied=L.TireLongitudinal+L.TireLateral+L.Normal+L.AeroDrag+L.AeroDownforce+L.AeroSide;
    L.Torque=L.TorqueTire+L.TorqueNormal+L.TorqueAero+L.TorqueKerb+L.TorqueFloor;
    L.Gravity=FVector(0.,0.,-TourUltra::FSpec::Mass*TourContact::DefaultGravityAccelMps2);
    L.GravityN=TourUltra::FSpec::Mass*TourContact::DefaultGravityAccelMps2;
    L.Total=L.Applied+L.Gravity;
    L.AppliedDriveN=A.AppliedDriveN;
    L.BrakeN=A.BrakeN;
    L.RollingN=A.RollingN;
    L.RegenN=A.RegenN;
    return L;
}
}
