#include "TourContactSim.h"
#include "TourContact.h"
#include "TourBrakeSurface.h"
#include "TourHaptics.h"
#include "TourRoadRoughness.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourRacingDriver.h"
#include "../../TourRoute.h"
#include "../../Track/CircuitVerge.h"
#include "../../Track/MonzaCircuitBuilder.h"
#include "../../Track/SpaCircuitBuilder.h"
#include "../../Track/SuzukaCircuitBuilder.h"
#include "../../Track/TourGroundSurfaceGrid.h"
#include "../../Track/TourTrack.h"
#include "../../Track/TourTrackRegistry.h"
#include "Engine/World.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
TourUltra::FVehicleProfile MakeProfileById(ETourVehicleId Id)
{
    return TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Id));
}

TourUltra::FContact MakeFlatContact(double LoadN, double SpeedMps, int32 SurfaceKind,
    double SlipAngleRad = 0.0, double GravelFrac = 0.0, double GrassFrac = 0.0,
    double KerbFrac = 0.0, double OffTrackFrac = 0.0)
{
    TourUltra::FContact C;
    C.LoadN = LoadN;
    C.SpeedMps = SpeedMps;
    C.SlipAngleRad = SlipAngleRad;
    C.Asphalt = (SurfaceKind == int32(TourTire::ESurface::DryAsphalt));
    C.GripScale = 1.0;
    C.SurfaceKind = SurfaceKind;
    C.GravelFraction = GravelFrac;
    C.GrassFraction = GrassFrac;
    C.KerbFraction = KerbFrac;
    C.OffTrackFraction = OffTrackFrac;
    return C;
}

// Deterministic 1D straight-ahead 960 Hz gravel trap coast-through & braking integration.
struct FGravelTrapRunResult
{
    double InitialKph = 0.0;
    double FinalKph = 0.0;
    double SpeedShedKph = 0.0;
    double AvgDecelG = 0.0;
    double MaxPlowDragN = 0.0;
    double DistanceM = 0.0;
};

FGravelTrapRunResult SimulateGravelTrapEntry(ETourVehicleId Id, double EntryKph,
    double TrapLengthM, double BrakePedal, double SlipAngleDeg = 0.0)
{
    TourUltra::FVehicleState VS;
    VS.ApplyProfile(MakeProfileById(Id));
    if (VS.Profile.bGT3())
    {
        // Realistic 150 km/h (41.67 m/s) corner-entry gear (4th gear, ~6200 RPM, clutch engaged).
        VS.Gear = 4;
        VS.PendingGear = 4;
        VS.EngineRpm = 6200.0;
        VS.ClutchEngagement = 1.0;
    }
    TourUltra::FBattery Bat;
    const double MassKg = VS.Profile.MassKg;
    const double FrontShare = VS.Profile.StaticFrontShare;
    const double RearShare = 1.0 - FrontShare;
    const double AlphaRad = FMath::DegreesToRadians(SlipAngleDeg);

    double V = EntryKph / 3.6;
    double DistM = 0.0;
    double MaxPlowN = 0.0;
    constexpr double Dt = 1.0 / 960.0;
    double ElapsedS = 0.0;
    const double V0 = V;

    for (int32 StepIdx = 0; StepIdx < 960 * 10 && DistM < TrapLengthM && V > 0.5; ++StepIdx)
    {
        const double Q = 0.5 * 1.225 * V * V;
        const double ClA = VS.Profile.bGT3() ? VS.Profile.BaseClA : TourUltra::FSpec::DownArea;
        const double DownN = Q * ClA;
        const double FrontDownShare = VS.Profile.bGT3() ? VS.Profile.FrontAeroBalance : 0.44;
        const double FrontLoadEach = 0.5 * (MassKg * 9.81 * FrontShare + DownN * FrontDownShare);
        const double RearLoadEach = 0.5 * (MassKg * 9.81 * RearShare + DownN * (1.0 - FrontDownShare));

        TourUltra::FContact C[4] = {
            MakeFlatContact(FrontLoadEach, V, int32(TourTire::ESurface::Gravel), AlphaRad, 1.0, 0.0, 0.0, 1.0),
            MakeFlatContact(FrontLoadEach, V, int32(TourTire::ESurface::Gravel), AlphaRad, 1.0, 0.0, 0.0, 1.0),
            MakeFlatContact(RearLoadEach,  V, int32(TourTire::ESurface::Gravel), AlphaRad, 1.0, 0.0, 0.0, 1.0),
            MakeFlatContact(RearLoadEach,  V, int32(TourTire::ESurface::Gravel), AlphaRad, 1.0, 0.0, 0.0, 1.0),
        };
        const TourUltra::FOutput Out = TourUltra::Step(C, V, 0.0, BrakePedal, Bat, &VS, Dt);
        MaxPlowN = FMath::Max(MaxPlowN, Out.PlowDragN);
        double SumFx = 0.0;
        for (int32 I = 0; I < 4; ++I) SumFx += Out.Wheel[I].Fx;
        const double TotalForceN = SumFx - Out.DragN;
        const double AccelMps2 = TotalForceN / MassKg;
        const double VNext = FMath::Max(0.0, V + AccelMps2 * Dt);
        DistM += 0.5 * (V + VNext) * Dt;
        V = VNext;
        ElapsedS += Dt;
    }

    FGravelTrapRunResult R;
    R.InitialKph = EntryKph;
    R.FinalKph = V * 3.6;
    R.SpeedShedKph = R.InitialKph - R.FinalKph;
    R.AvgDecelG = (ElapsedS > 1.e-6) ? ((V0 - V) / (ElapsedS * 9.81)) : 0.0;
    R.MaxPlowDragN = MaxPlowN;
    R.DistanceM = DistM;
    return R;
}

// Deterministic standstill straight-wheel escape check (with pre-dirtied tires!).
double SimulateStandstillGravelEscapeSpeedKph(ETourVehicleId Id, double Seconds)
{
    TourUltra::FVehicleState VS;
    VS.ApplyProfile(MakeProfileById(Id));
    // Pre-dirty all 4 tires to 100% (worst-case post-stop gravel escape).
    VS.BrakeSurfaceState.bInitialized = true;
    VS.BrakeSurfaceState.Debris = 1.0;
    for (int32 I = 0; I < 4; ++I) VS.BrakeSurfaceState.WheelDebris[I] = 1.0;

    TourUltra::FBattery Bat;
    const double MassKg = VS.Profile.MassKg;
    const double FrontShare = VS.Profile.StaticFrontShare;
    const double RearShare = 1.0 - FrontShare;
    double V = 0.0;
    constexpr double Dt = 1.0 / 240.0;
    const int32 Steps = FMath::RoundToInt32(Seconds / Dt);

    for (int32 K = 0; K < Steps; ++K)
    {
        const double FrontLoadEach = 0.5 * MassKg * 9.81 * FrontShare;
        const double RearLoadEach = 0.5 * MassKg * 9.81 * RearShare;
        TourUltra::FContact C[4] = {
            MakeFlatContact(FrontLoadEach, V, int32(TourTire::ESurface::Gravel), 0.0, 1.0, 0.0, 0.0, 1.0),
            MakeFlatContact(FrontLoadEach, V, int32(TourTire::ESurface::Gravel), 0.0, 1.0, 0.0, 0.0, 1.0),
            MakeFlatContact(RearLoadEach,  V, int32(TourTire::ESurface::Gravel), 0.0, 1.0, 0.0, 0.0, 1.0),
            MakeFlatContact(RearLoadEach,  V, int32(TourTire::ESurface::Gravel), 0.0, 1.0, 0.0, 0.0, 1.0),
        };
        // Smooth progressive straight-wheel escape throttle (0.50 pedal).
        const TourUltra::FOutput Out = TourUltra::Step(C, V, 0.50, 0.0, Bat, &VS, Dt);
        double SumFx = 0.0;
        for (int32 I = 0; I < 4; ++I) SumFx += Out.Wheel[I].Fx;
        const double Accel = (SumFx - Out.DragN) / MassKg;
        V = FMath::Max(0.0, V + Accel * Dt);
    }
    return V * 3.6;
}
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGravelOptionBPhysicsTest, "UnrealTour.Drive.GravelOptionB",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGravelOptionBPhysicsTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR GRAVEL_OPT_B %s"), *Msg);
    };

    // -------------------------------------------------------------------------
    // 1. Named SI Constant Provenance & Bounds (Owner's Hard Physics Rule)
    // -------------------------------------------------------------------------
    {
        TestEqual(TEXT("PavedRunoffMuFraction = 0.95"), TourTire::PavedRunoffMuFraction, 0.95, 1e-12);
        TestEqual(TEXT("PavedRunoffRolling = 0.014"), TourTire::PavedRunoffRolling, 0.014, 1e-12);
        TestEqual(TEXT("PavedRunoffRelaxScale = 1.02"), TourTire::PavedRunoffRelaxScale, 1.02, 1e-12);
        TestEqual(TEXT("TourRoadRoughness ClassD PSD = 1024e-6 m^3"), TourRoadRoughness::Constants::ClassDPsdM3, 1024.0e-6, 1e-12);

        TestEqual(TEXT("GravelPlowLowSpeedCoeff = 0.14"), TourUltra::GravelPlowLowSpeedCoeff, 0.14, 1e-12);
        TestEqual(TEXT("GravelPlowHighSpeedCoeff = 0.34"), TourUltra::GravelPlowHighSpeedCoeff, 0.34, 1e-12);
        TestEqual(TEXT("GravelPlowRampStartMps = 2.0"), TourUltra::GravelPlowRampStartMps, 2.0, 1e-12);
        TestEqual(TEXT("GravelPlowRampFullMps = 18.0"), TourUltra::GravelPlowRampFullMps, 18.0, 1e-12);
        TestEqual(TEXT("GravelPlowYawFactor = 0.85"), TourUltra::GravelPlowYawFactor, 0.85, 1e-12);
        TestEqual(TEXT("GravelPlowSpinDigOnset = 0.25"), TourUltra::GravelPlowSpinDigOnset, 0.25, 1e-12);
        TestEqual(TEXT("GravelPlowSpinDigFull = 0.80"), TourUltra::GravelPlowSpinDigFull, 0.80, 1e-12);
        TestEqual(TEXT("GravelPlowSpinDigGain = 0.35"), TourUltra::GravelPlowSpinDigGain, 0.35, 1e-12);
        TestEqual(TEXT("GravelPlowDirSmoothMps = 0.60"), TourUltra::GravelPlowDirSmoothMps, 0.60, 1e-12);
        TestEqual(TEXT("GrassLooseSurfaceBlend = 0.45"), TourUltra::GrassLooseSurfaceBlend, 0.45, 1e-12);
        TestEqual(TEXT("GravelSu7PeakSlipAngleRad = 18 deg"), FMath::RadiansToDegrees(TourUltra::GravelSu7PeakSlipAngleRad), 18.0, 1e-9);

        TestEqual(TEXT("GravelBaseSinkageM = 18 mm"), TourContact::GravelBaseSinkageM, 0.018, 1e-12);
        TestEqual(TEXT("GravelLoadSinkageM = 16 mm"), TourContact::GravelLoadSinkageM, 0.016, 1e-12);
        TestEqual(TEXT("GravelSinkageLoadRefN = 4000 N"), TourContact::GravelSinkageLoadRefN, 4000.0, 1e-12);
        TestEqual(TEXT("GravelSinkageMinM = 15 mm"), TourContact::GravelSinkageMinM, 0.015, 1e-12);
        TestEqual(TEXT("GravelSinkageMaxM = 45 mm"), TourContact::GravelSinkageMaxM, 0.045, 1e-12);
        TestEqual(TEXT("GravelSinkageSkimStartMps = 10 m/s"), TourContact::GravelSinkageSkimStartMps, 10.0, 1e-12);
        TestEqual(TEXT("GravelSinkageSkimFullMps = 45 m/s"), TourContact::GravelSinkageSkimFullMps, 45.0, 1e-12);
        TestEqual(TEXT("GravelSinkageSkimReduction = 0.35"), TourContact::GravelSinkageSkimReduction, 0.35, 1e-12);
        TestEqual(TEXT("GravelSinkageTauS = 60 ms"), TourContact::GravelSinkageTauS, 0.060, 1e-12);
        TestEqual(TEXT("GravelBedStiffnessScale = 0.55"), TourContact::GravelBedStiffnessScale, 0.55, 1e-12);
        TestEqual(TEXT("GravelBedDampingScale = 1.60"), TourContact::GravelBedDampingScale, 1.60, 1e-12);
        TestEqual(TEXT("GravelSteerPlowArmM = 18 mm"), TourContact::GravelSteerPlowArmM, 0.018, 1e-12);
        TestEqual(TEXT("GravelSteerPlowSpeedFloorMps = 1.5 m/s"), TourContact::GravelSteerPlowSpeedFloorMps, 1.5, 1e-12);
        TestEqual(TEXT("GravelSteerPlowSpeedFullMps = 12 m/s"), TourContact::GravelSteerPlowSpeedFullMps, 12.0, 1e-12);
        TestEqual(TEXT("GravelSteerPlowMaxRimNm = 3.2 N*m"), TourContact::GravelSteerPlowMaxRimNm, 3.20, 1e-12);

        TestEqual(TEXT("MF62 LooseSurfaceCyTarget = 1.28"), TourTireMF62::Constants::LooseSurfaceCyTarget, 1.28, 1e-12);
        TestEqual(TEXT("MF62 LooseSurfaceEyTarget = -0.35"), TourTireMF62::Constants::LooseSurfaceEyTarget, -0.35, 1e-12);
        TestEqual(TEXT("MF62 LooseSurfaceLatStiffScale = 0.50"), TourTireMF62::Constants::LooseSurfaceLatStiffScale, 0.50, 1e-12);
        TestEqual(TEXT("MF62 LooseSurfaceCxTarget = 1.25"), TourTireMF62::Constants::LooseSurfaceCxTarget, 1.25, 1e-12);
        TestEqual(TEXT("MF62 LooseSurfaceExTarget = -0.35"), TourTireMF62::Constants::LooseSurfaceExTarget, -0.35, 1e-12);
        TestEqual(TEXT("MF62 LooseSurfaceLongStiffScale = 0.55"), TourTireMF62::Constants::LooseSurfaceLongStiffScale, 0.55, 1e-12);

        TestEqual(TEXT("DebrisMaxGripLoss = 22%"), TourBrakeSurface::Constants::DebrisMaxGripLoss, 0.22, 1e-12);
        TestEqual(TEXT("DebrisMinGripScale = 0.70"), TourBrakeSurface::Constants::DebrisMinGripScale, 0.70, 1e-12);
        TestEqual(TEXT("DebrisMaxCoolingLoss = 50%"), TourBrakeSurface::Constants::DebrisMaxCoolingLoss, 0.50, 1e-12);
        TestEqual(TEXT("DebrisMinCoolingScale = 0.35"), TourBrakeSurface::Constants::DebrisMinCoolingScale, 0.35, 1e-12);
        TestEqual(TEXT("DebrisPickupSpeedRefMps = 20 m/s"), TourBrakeSurface::Constants::DebrisPickupSpeedRefMps, 20.0, 1e-12);
        TestEqual(TEXT("DebrisPickupMaxSpeedMult = 1.5"), TourBrakeSurface::Constants::DebrisPickupMaxSpeedMult, 1.50, 1e-12);
        TestEqual(TEXT("DebrisScrubDistanceM = 300 m"), TourBrakeSurface::Constants::DebrisScrubDistanceM, 300.0, 1e-12);
        TestEqual(TEXT("DebrisLatSlipScrubWeight = 1.5"), TourBrakeSurface::Constants::DebrisLatSlipScrubWeight, 1.50, 1e-12);
        TestEqual(TEXT("DebrisSlipScrubGain = 2.0"), TourBrakeSurface::Constants::DebrisSlipScrubGain, 2.00, 1e-12);
        TestEqual(TEXT("DebrisMaxSlipScrubMag = 0.50"), TourBrakeSurface::Constants::DebrisMaxSlipScrubMag, 0.50, 1e-12);
        TestEqual(TEXT("DebrisWarningThreshold = 0.25"), TourBrakeSurface::Constants::DebrisWarningThreshold, 0.25, 1e-12);

        TestEqual(TEXT("FfbGravelChatterMaxNm = 1.65 N*m"), TourContactSim::FfbGravelChatterMaxNm, 1.65, 1e-12);
        TestEqual(TEXT("FfbGravelPrimaryHz = 23 Hz"), TourContactSim::FfbGravelPrimaryHz, 23.0, 1e-12);
        TestEqual(TEXT("FfbGravelSecondaryHz = 39 Hz"), TourContactSim::FfbGravelSecondaryHz, 39.0, 1e-12);
        TestEqual(TEXT("FfbGravelSecondaryWeight = 0.45"), TourContactSim::FfbGravelSecondaryWeight, 0.45, 1e-12);
        TestEqual(TEXT("FfbGravelSpeedOnsetMps = 2 m/s"), TourContactSim::FfbGravelSpeedOnsetMps, 2.0, 1e-12);
        TestEqual(TEXT("FfbGravelSpeedFullMps = 22 m/s"), TourContactSim::FfbGravelSpeedFullMps, 22.0, 1e-12);
        TestEqual(TEXT("FfbGravelAsymTugMaxNm = 1.15 N*m"), TourContactSim::FfbGravelAsymTugMaxNm, 1.15, 1e-12);
        TestEqual(TEXT("FfbSurfaceImpulseMaxNm = 3.50 N*m"), TourContactSim::FfbSurfaceImpulseMaxNm, 3.50, 1e-12);

        TestEqual(TEXT("Haptics GravelHeavyFreqHz = 21 Hz"), TourHaptics::Defaults::GravelHeavyFreqHz, 21.0, 1e-12);
        TestEqual(TEXT("Haptics GravelLightFreqHz = 37 Hz"), TourHaptics::Defaults::GravelLightFreqHz, 37.0, 1e-12);
        TestEqual(TEXT("Haptics GravelHeavyMaxAmp = 0.62"), TourHaptics::Defaults::GravelHeavyMaxAmp, 0.62, 1e-12);
        TestEqual(TEXT("Haptics GravelLightMaxAmp = 0.48"), TourHaptics::Defaults::GravelLightMaxAmp, 0.48, 1e-12);
        TestEqual(TEXT("Haptics GrassHeavyMaxAmp = 0.22"), TourHaptics::Defaults::GrassHeavyMaxAmp, 0.22, 1e-12);
        TestEqual(TEXT("Haptics GrassLightMaxAmp = 0.14"), TourHaptics::Defaults::GrassLightMaxAmp, 0.14, 1e-12);

        TestEqual(TEXT("AI AiSurfaceActiveThreshold = 0.02"), TourDrive::AiSurfaceActiveThreshold, 0.02, 1e-12);
        TestEqual(TEXT("AI AiGravelSteerCapRad = 0.22"), TourDrive::AiGravelSteerCapRad, 0.22, 1e-12);
        TestEqual(TEXT("AI AiGravelThrottleCap = 0.55"), TourDrive::AiGravelThrottleCap, 0.55, 1e-12);
        TestEqual(TEXT("AI AiGravelEscapeSpeedMps = 14.0"), TourDrive::AiGravelEscapeSpeedMps, 14.0, 1e-12);
        TestEqual(TEXT("AI AiDirtyTireCornerSpeedMargin = 0.11"), TourDrive::AiDirtyTireCornerSpeedMargin, 0.11, 1e-12);
    }

    // -------------------------------------------------------------------------
    // 2. Real GroundSurfaceGrid & FTourTiles Classification (Silverstone, Spa, Suzuka & Monza)
    // -------------------------------------------------------------------------
    {
        // 2a. Synthetic grid + FTourTiles footprint test across all 5 surfaces.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TArray<uint8> SyntheticFlags;
        constexpr int32 GN = 20;
        SyntheticFlags.Init(0u, GN * GN);
        // Cell (2, 2) = PavedRunoff, Cell (5, 5) = Gravel, Cell (8, 8) = Grass
        SyntheticFlags[2 * GN + 2] = 1u;
        SyntheticFlags[5 * GN + 5] = 2u;
        const TSharedRef<TourCircuit::FGroundSurfaceGrid> SynthGrid =
            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(0.0, 0.0, 100.0, GN, GN, SyntheticFlags, 1u, 2u);
        TestTrue(TEXT("Synthetic FGroundSurfaceGrid valid"), SynthGrid->IsValid());

        const int32 SAsph = TourContactSim::ClassifyTrackSurface(*SilverSurvey, &SynthGrid.Get(), 550.0, 550.0, 0.0, 100.0, 750.0, -10.0);
        const int32 SPaved = TourContactSim::ClassifyTrackSurface(*SilverSurvey, &SynthGrid.Get(), 250.0, 250.0, 0.0, 1100.0, 750.0, 350.0);
        const int32 SGravel = TourContactSim::ClassifyTrackSurface(*SilverSurvey, &SynthGrid.Get(), 550.0, 550.0, 0.0, 1100.0, 750.0, 350.0);
        const int32 SGrass = TourContactSim::ClassifyTrackSurface(*SilverSurvey, &SynthGrid.Get(), 850.0, 850.0, 0.0, 1100.0, 750.0, 350.0);
        const auto& Bend0 = SilverSurvey->Bends[0];
        const double MidS = 0.5 * (Bend0.EntryCm + Bend0.ExitCm);
        const double HalfW = SilverSurvey->NominalHalfWidthCm;
        const double InSign = Bend0.SignedAngleRad >= 0.0 ? 1.0 : -1.0;
        const int32 SKerb = TourContactSim::ClassifyTrackSurface(*SilverSurvey, &SynthGrid.Get(), 550.0, 550.0, MidS, InSign * (HalfW + 50.0), HalfW, 50.0);
        TestTrue(TEXT("ClassifyTrackSurface distinguishes DryAsphalt(0), Kerb(2), Grass(3), Gravel(4), PavedRunoff(5)"),
            SAsph == 0 && SKerb == 2 && SGrass == 3 && SGravel == 4 && SPaved == 5);

        // 2b. Real Spa-Francorchamps FSpaGroundMask -> FGroundSurfaceGrid classification.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        TourCircuit::FSpaBuildGeometry SpaGeo;
        TourCircuit::FSpaGroundMask SpaMask;
        TourCircuit::FSpaTerrainEvaluator SpaTerrain;
        TourCircuit::BuildSpaGeometry(*SpaSurvey, SpaGeo, &SpaMask, &SpaTerrain, false);
        const TSharedRef<TourCircuit::FGroundSurfaceGrid> SpaGrid =
            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
                SpaMask.MinX, SpaMask.MinY, TourCircuit::FSpaGroundMask::CellCm,
                SpaMask.NX, SpaMask.NY, SpaMask.Flags,
                TourCircuit::FSpaGroundMask::FlagPaved, TourCircuit::FSpaGroundMask::FlagGravel);
        const int64 SpaGravelCells = SpaGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodeGravel);
        const int64 SpaPavedCells = SpaGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodePavedRunoff);
        TestTrue(TEXT("Spa GroundSurfaceGrid has real FIA gravel traps & paved runoffs"),
            SpaGrid->IsValid() && SpaGravelCells > 2000 && SpaPavedCells > 4000);

        // Sample actual Spa gravel triangle centroid & paved runoff centroid through ClassifyTrackSurface!
        bool bSpaGravelHit = false, bSpaPavedHit = false, bSpaGrassHit = false;
        if (SpaGeo.RunoffGravel.Indices.Num() >= 3)
        {
            const FVector& A = SpaGeo.RunoffGravel.Points[SpaGeo.RunoffGravel.Indices[0]];
            const FVector& B = SpaGeo.RunoffGravel.Points[SpaGeo.RunoffGravel.Indices[1]];
            const FVector& C = SpaGeo.RunoffGravel.Points[SpaGeo.RunoffGravel.Indices[2]];
            const FVector Mid = (A + B + C) / 3.0;
            bSpaGravelHit = TourContactSim::ClassifyTrackSurface(*SpaSurvey, &SpaGrid.Get(), Mid.X, Mid.Y, 0.0, 2000.0, 750.0, 1250.0) == 4;
        }
        if (SpaGeo.RunoffAsphalt.Indices.Num() >= 3)
        {
            for (int32 K = 0; K + 2 < SpaGeo.RunoffAsphalt.Indices.Num(); K += 30)
            {
                const FVector& A = SpaGeo.RunoffAsphalt.Points[SpaGeo.RunoffAsphalt.Indices[K]];
                const FVector& B = SpaGeo.RunoffAsphalt.Points[SpaGeo.RunoffAsphalt.Indices[K + 1]];
                const FVector& C = SpaGeo.RunoffAsphalt.Points[SpaGeo.RunoffAsphalt.Indices[K + 2]];
                const FVector Mid = (A + B + C) / 3.0;
                if (TourContactSim::ClassifyTrackSurface(*SpaSurvey, &SpaGrid.Get(), Mid.X, Mid.Y, 0.0, 1500.0, 750.0, 750.0) == 5)
                {
                    bSpaPavedHit = true;
                    break;
                }
            }
        }
        // Far grass corner inside Spa grid
        bSpaGrassHit = TourContactSim::ClassifyTrackSurface(*SpaSurvey, &SpaGrid.Get(),
            SpaMask.MinX + 500.0, SpaMask.MinY + 500.0, 0.0, 5000.0, 750.0, 4250.0) == 3;
        TestTrue(TEXT("Spa ClassifyTrackSurface accurately emits Gravel(4), PavedRunoff(5), and Grass(3)"),
            bSpaGravelHit && bSpaPavedHit && bSpaGrassHit);

        // 2c. Real Silverstone GP ATourTrack GroundSurfaceGrid verification (all 5 surfaces!).
        UWorld* TestWorld = UWorld::CreateWorld(EWorldType::Game, false);
        ATourTrack* SilvTrack = TestWorld ? TestWorld->SpawnActor<ATourTrack>() : nullptr;
        if (SilvTrack && !SilvTrack->GetGroundSurfaceGrid().IsValid())
        {
            SilvTrack->BuildSilverstoneWorld(*SilverSurvey);
        }
        TSharedPtr<const TourCircuit::FGroundSurfaceGrid> SilvGrid = SilvTrack ? SilvTrack->GetGroundSurfaceGrid() : nullptr;
        const int64 SilvGravelCells = SilvGrid.IsValid() ? SilvGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodeGravel) : 0;
        const int64 SilvPavedCells = SilvGrid.IsValid() ? SilvGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodePavedRunoff) : 0;
        bool bSilvGravelHit = false, bSilvPavedHit = false, bSilvGrassHit = false;
        if (SilvGrid.IsValid())
        {
            for (int32 Iy = 0; Iy < SilvGrid->NY && (!bSilvGravelHit || !bSilvPavedHit || !bSilvGrassHit); Iy += 8)
            {
                for (int32 Ix = 0; Ix < SilvGrid->NX && (!bSilvGravelHit || !bSilvPavedHit || !bSilvGrassHit); Ix += 8)
                {
                    const double Wx = SilvGrid->MinXCm + (Ix + 0.5) * SilvGrid->CellCm;
                    const double Wy = SilvGrid->MinYCm + (Iy + 0.5) * SilvGrid->CellCm;
                    const int32 Kind = TourContactSim::ClassifyTrackSurface(*SilverSurvey, SilvGrid.Get(), Wx, Wy, 0.0, 2000.0, 750.0, 1250.0);
                    if (Kind == 4) bSilvGravelHit = true;
                    else if (Kind == 5) bSilvPavedHit = true;
                    else if (Kind == 3) bSilvGrassHit = true;
                }
            }
        }
        Print(FString::Printf(TEXT("grids: Silverstone gravel=%lld paved=%lld | Spa gravel=%lld paved=%lld"),
            SilvGravelCells, SilvPavedCells, SpaGravelCells, SpaPavedCells));
        TestTrue(TEXT("Silverstone ATourTrack GroundSurfaceGrid distinguishes Gravel(4), PavedRunoff(5), and Grass(3)"),
            SilvGrid.IsValid() && SilvGravelCells > 2000 && SilvPavedCells > 5000 &&
            bSilvGravelHit && bSilvPavedHit && bSilvGrassHit);
        if (TestWorld) TestWorld->DestroyWorld(false);

        // 2d. Real Suzuka Circuit FSuzukaGroundMask -> FGroundSurfaceGrid 5-surface verification
        //     (including zero gravel within +/-80 m of crossover and zero overpass FlagStructure bleed!).
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzukaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        TourCircuit::FSuzukaBuildGeometry SuzukaGeo;
        TourCircuit::FSuzukaGroundMask SuzukaMask;
        TourCircuit::FSuzukaTerrainEvaluator SuzukaTerrain;
        TourCircuit::BuildSuzukaGeometry(*SuzukaSurvey, SuzukaGeo, &SuzukaMask, &SuzukaTerrain, false);
        const TSharedRef<TourCircuit::FGroundSurfaceGrid> SuzukaGrid =
            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
                SuzukaMask.MinX, SuzukaMask.MinY, TourCircuit::FSuzukaGroundMask::CellCm,
                SuzukaMask.NX, SuzukaMask.NY, SuzukaMask.Flags,
                TourCircuit::FSuzukaGroundMask::FlagPaved, TourCircuit::FSuzukaGroundMask::FlagGravel);
        const int64 SuzukaGravelCells = SuzukaGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodeGravel);
        const int64 SuzukaPavedCells = SuzukaGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodePavedRunoff);
        TestTrue(TEXT("Suzuka GroundSurfaceGrid has real FIA gravel traps & paved runoffs"),
            SuzukaGrid->IsValid() && SuzukaGravelCells > 2000 && SuzukaPavedCells > 4000);

        bool bSuzGravelHit = false, bSuzPavedHit = false, bSuzGrassHit = false;
        if (SuzukaGeo.RunoffGravel.Indices.Num() >= 3)
        {
            const FVector& A = SuzukaGeo.RunoffGravel.Points[SuzukaGeo.RunoffGravel.Indices[0]];
            const FVector& B = SuzukaGeo.RunoffGravel.Points[SuzukaGeo.RunoffGravel.Indices[1]];
            const FVector& C = SuzukaGeo.RunoffGravel.Points[SuzukaGeo.RunoffGravel.Indices[2]];
            const FVector Mid = (A + B + C) / 3.0;
            bSuzGravelHit = TourContactSim::ClassifyTrackSurface(*SuzukaSurvey, &SuzukaGrid.Get(), Mid.X, Mid.Y, 0.0, 2000.0, 750.0, 1250.0) == 4;
        }
        if (SuzukaGeo.RunoffAsphalt.Indices.Num() >= 3)
        {
            for (int32 K = 0; K + 2 < SuzukaGeo.RunoffAsphalt.Indices.Num(); K += 30)
            {
                const FVector& A = SuzukaGeo.RunoffAsphalt.Points[SuzukaGeo.RunoffAsphalt.Indices[K]];
                const FVector& B = SuzukaGeo.RunoffAsphalt.Points[SuzukaGeo.RunoffAsphalt.Indices[K + 1]];
                const FVector& C = SuzukaGeo.RunoffAsphalt.Points[SuzukaGeo.RunoffAsphalt.Indices[K + 2]];
                const FVector Mid = (A + B + C) / 3.0;
                if (TourContactSim::ClassifyTrackSurface(*SuzukaSurvey, &SuzukaGrid.Get(), Mid.X, Mid.Y, 0.0, 1500.0, 750.0, 750.0) == 5)
                {
                    bSuzPavedHit = true;
                    break;
                }
            }
        }
        bSuzGrassHit = TourContactSim::ClassifyTrackSurface(*SuzukaSurvey, &SuzukaGrid.Get(),
            SuzukaMask.MinX + 500.0, SuzukaMask.MinY + 500.0, 0.0, 5000.0, 750.0, 4250.0) == 3;
        const uint8 UnderpassFlags = SuzukaMask.SampleFlags(
            TourCircuit::SuzukaMeta::CrossingXCm, TourCircuit::SuzukaMeta::CrossingYCm);
        TestTrue(TEXT("Suzuka underpass crossing stays FlagRoad with zero FlagStructure & zero FlagGravel bleed"),
            (UnderpassFlags & TourCircuit::FSuzukaGroundMask::FlagRoad) != 0u &&
            (UnderpassFlags & TourCircuit::FSuzukaGroundMask::FlagStructure) == 0u &&
            (UnderpassFlags & TourCircuit::FSuzukaGroundMask::FlagGravel) == 0u);
        TestTrue(TEXT("Suzuka ClassifyTrackSurface accurately emits Gravel(4), PavedRunoff(5), and Grass(3)"),
            bSuzGravelHit && bSuzPavedHit && bSuzGrassHit);

        // 2e. Real Monza GP FMonzaGroundMask -> FGroundSurfaceGrid 5-surface verification
        //     (including Sopraelevata overhead viaduct isolation: Serraglio road stays FlagRoad
        //      with zero FlagStructure & zero FlagGravel bleed!).
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        TourCircuit::FMonzaBuildGeometry MonzaGeo;
        TourCircuit::FMonzaGroundMask MonzaMask;
        TourCircuit::FMonzaTerrainEvaluator MonzaTerrain;
        TourCircuit::BuildMonzaGeometry(*MonzaSurvey, MonzaGeo, &MonzaMask, &MonzaTerrain, false);
        const TSharedRef<TourCircuit::FGroundSurfaceGrid> MonzaGrid =
            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
                MonzaMask.MinX, MonzaMask.MinY, TourCircuit::FMonzaGroundMask::CellCm,
                MonzaMask.NX, MonzaMask.NY, MonzaMask.Flags,
                TourCircuit::FMonzaGroundMask::FlagPaved, TourCircuit::FMonzaGroundMask::FlagGravel);
        const int64 MonzaGravelCells = MonzaGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodeGravel);
        const int64 MonzaPavedCells = MonzaGrid->CountCells(TourCircuit::FGroundSurfaceGrid::CodePavedRunoff);
        Print(FString::Printf(TEXT("grids: Suzuka gravel=%lld paved=%lld | Monza gravel=%lld paved=%lld"),
            SuzukaGravelCells, SuzukaPavedCells, MonzaGravelCells, MonzaPavedCells));
        TestTrue(TEXT("Monza GroundSurfaceGrid has real FIA gravel traps & paved runoffs"),
            MonzaGrid->IsValid() && MonzaGravelCells > 2000 && MonzaPavedCells > 4000);

        bool bMonzaGravelHit = false, bMonzaPavedHit = false, bMonzaGrassHit = false;
        if (MonzaGeo.RunoffGravel.Indices.Num() >= 3)
        {
            const FVector& A = MonzaGeo.RunoffGravel.Points[MonzaGeo.RunoffGravel.Indices[0]];
            const FVector& B = MonzaGeo.RunoffGravel.Points[MonzaGeo.RunoffGravel.Indices[1]];
            const FVector& C = MonzaGeo.RunoffGravel.Points[MonzaGeo.RunoffGravel.Indices[2]];
            const FVector Mid = (A + B + C) / 3.0;
            bMonzaGravelHit = TourContactSim::ClassifyTrackSurface(*MonzaSurvey, &MonzaGrid.Get(), Mid.X, Mid.Y, 0.0, 2000.0, 640.0, 1360.0) == 4;
        }
        if (MonzaGeo.RunoffAsphalt.Indices.Num() >= 3)
        {
            for (int32 K = 0; K + 2 < MonzaGeo.RunoffAsphalt.Indices.Num(); K += 30)
            {
                const FVector& A = MonzaGeo.RunoffAsphalt.Points[MonzaGeo.RunoffAsphalt.Indices[K]];
                const FVector& B = MonzaGeo.RunoffAsphalt.Points[MonzaGeo.RunoffAsphalt.Indices[K + 1]];
                const FVector& C = MonzaGeo.RunoffAsphalt.Points[MonzaGeo.RunoffAsphalt.Indices[K + 2]];
                const FVector Mid = (A + B + C) / 3.0;
                if (TourContactSim::ClassifyTrackSurface(*MonzaSurvey, &MonzaGrid.Get(), Mid.X, Mid.Y, 0.0, 1500.0, 640.0, 860.0) == 5)
                {
                    bMonzaPavedHit = true;
                    break;
                }
            }
        }
        bMonzaGrassHit = TourContactSim::ClassifyTrackSurface(*MonzaSurvey, &MonzaGrid.Get(),
            MonzaMask.MinX + 500.0, MonzaMask.MinY + 500.0, 0.0, 5000.0, 640.0, 4360.0) == 3;
        const uint8 SopraelevataRoadFlags = MonzaMask.SampleFlags(
            TourCircuit::MonzaMeta::SopraelevataXCm, TourCircuit::MonzaMeta::SopraelevataYCm);
        TestTrue(TEXT("Monza Serraglio under Sopraelevata stays FlagRoad with zero FlagStructure & zero FlagGravel bleed"),
            (SopraelevataRoadFlags & TourCircuit::FMonzaGroundMask::FlagRoad) != 0u &&
            (SopraelevataRoadFlags & TourCircuit::FMonzaGroundMask::FlagStructure) == 0u &&
            (SopraelevataRoadFlags & TourCircuit::FMonzaGroundMask::FlagGravel) == 0u);
        TestTrue(TEXT("Monza ClassifyTrackSurface accurately emits Gravel(4), PavedRunoff(5), and Grass(3)"),
            bMonzaGravelHit && bMonzaPavedHit && bMonzaGrassHit);
    }

    // -------------------------------------------------------------------------
    // 3. Gravel Plowing Drag (0.50-0.70 g off-brake, additive braking, yaw, escape)
    //    Verified across ALL 3 cars: HuracanGt3, Porsche992Gt3R, Su7Ultra
    // -------------------------------------------------------------------------
    {
        const FGravelTrapRunResult HurCoast = SimulateGravelTrapEntry(ETourVehicleId::HuracanGt3, 150.0, 40.0, 0.0, 0.0);
        const FGravelTrapRunResult PorCoast = SimulateGravelTrapEntry(ETourVehicleId::Porsche992Gt3R, 150.0, 40.0, 0.0, 0.0);
        const FGravelTrapRunResult Su7Coast = SimulateGravelTrapEntry(ETourVehicleId::Su7Ultra, 150.0, 40.0, 0.0, 0.0);
        const FGravelTrapRunResult HurYaw = SimulateGravelTrapEntry(ETourVehicleId::HuracanGt3, 150.0, 40.0, 0.0, 25.0);
        const FGravelTrapRunResult HurBrake = SimulateGravelTrapEntry(ETourVehicleId::HuracanGt3, 150.0, 40.0, 1.0, 0.0);

        Print(FString::Printf(
            TEXT("40m@150kph coast: Huracan=%.3fg (-%.1fkph) Porsche992=%.3fg (-%.1fkph) SU7=%.3fg (-%.1fkph) | HurYaw25=%.3fg | HurFullBrake=%.3fg plow=%.0fN"),
            HurCoast.AvgDecelG, HurCoast.SpeedShedKph,
            PorCoast.AvgDecelG, PorCoast.SpeedShedKph,
            Su7Coast.AvgDecelG, Su7Coast.SpeedShedKph,
            HurYaw.AvgDecelG, HurBrake.AvgDecelG, HurBrake.MaxPlowDragN));

        TestTrue(TEXT("Huracan GT3 150 kph off-brake 40 m gravel trap decel in 0.50-0.70 g & sheds 20-26 kph"),
            HurCoast.AvgDecelG >= 0.50 && HurCoast.AvgDecelG <= 0.70 &&
            HurCoast.SpeedShedKph >= 20.0 && HurCoast.SpeedShedKph <= 26.0);
        TestTrue(TEXT("Porsche 992 GT3 R 150 kph off-brake 40 m gravel trap decel in 0.50-0.70 g & sheds 20-26 kph"),
            PorCoast.AvgDecelG >= 0.50 && PorCoast.AvgDecelG <= 0.70 &&
            PorCoast.SpeedShedKph >= 20.0 && PorCoast.SpeedShedKph <= 26.0);
        TestTrue(TEXT("SU7 Ultra 150 kph off-brake 40 m gravel trap decel >= 0.42 g and sheds > 15 kph"),
            Su7Coast.AvgDecelG >= 0.42 && Su7Coast.SpeedShedKph >= 15.0);
        TestTrue(TEXT("Yaw/sideslip (25 deg) increases gravel plowing drag (>+12%) and decel strictly over straight-ahead"),
            HurYaw.MaxPlowDragN > HurCoast.MaxPlowDragN * 1.12 && HurYaw.AvgDecelG > HurCoast.AvgDecelG);
        TestTrue(TEXT("Under full braking, gravel plowing drag stays strictly additive (NOT zeroed by Capacity-|BrakeN|)"),
            HurBrake.MaxPlowDragN > 4000.0 && HurBrake.AvgDecelG > HurCoast.AvgDecelG + 0.15);

        // Wheelspin digging increases plowing drag strictly over zero-slip rolling.
        const double PlowClean = TourUltra::ComputeGravelPlowDragN(1.0, 4000.0, 15.0, 0.0, 0.05);
        const double PlowSpin = TourUltra::ComputeGravelPlowDragN(1.0, 4000.0, 15.0, 0.0, 0.65);
        TestTrue(TEXT("Wheelspin digging raises gravel plowing drag strictly over smooth rolling"),
            PlowSpin > PlowClean * 1.15);

        // Playable straight-wheel low-speed escape from 0 km/h (even with 100% dirty tires!).
        const double HurEscKph = SimulateStandstillGravelEscapeSpeedKph(ETourVehicleId::HuracanGt3, 3.0);
        const double PorEscKph = SimulateStandstillGravelEscapeSpeedKph(ETourVehicleId::Porsche992Gt3R, 3.0);
        const double Su7EscKph = SimulateStandstillGravelEscapeSpeedKph(ETourVehicleId::Su7Ultra, 3.0);
        Print(FString::Printf(TEXT("standstill 3s escape (dirty tires): Huracan=%.1fkph Porsche992=%.1fkph SU7=%.1fkph"),
            HurEscKph, PorEscKph, Su7EscKph));
        TestTrue(TEXT("All 3 cars escape gravel straight-wheeled from standstill without permanent lockup"),
            HurEscKph >= 6.0 && PorEscKph >= 6.0 && Su7EscKph >= 15.0);

        // Soft-bed vertical wheel sinkage stays within 15-45 mm on gravel and exact 0 on asphalt.
        const double SinkSlow = TourContact::ComputeGravelTargetSinkageM(1.0, 3800.0, 2.0);
        const double SinkFast = TourContact::ComputeGravelTargetSinkageM(1.0, 3800.0, 42.0);
        const double SinkAsph = TourContact::ComputeGravelTargetSinkageM(0.0, 3800.0, 42.0);
        TestTrue(TEXT("Gravel soft-bed sinkage in 15-45 mm, deeper at low speed than high speed, exact 0 on asphalt"),
            SinkSlow >= 0.015 && SinkSlow <= 0.045 &&
            SinkFast >= 0.015 && SinkFast <= 0.045 &&
            SinkSlow > SinkFast && SinkAsph == 0.0);
    }

    // -------------------------------------------------------------------------
    // 4. Loose-Surface MF6.2 Wide Slip-Angle Curve (16-20 deg) & SU7 Widening
    // -------------------------------------------------------------------------
    {
        const TourTireMF62::FMF62Params Axles[4] = {
            TourTireMF62::FMF62Params::PirelliDheGT3Front(),
            TourTireMF62::FMF62Params::PirelliDheGT3Rear(),
            TourTireMF62::FMF62Params::PirelliDhePorsche992Front(),
            TourTireMF62::FMF62Params::PirelliDhePorsche992Rear()
        };
        const TCHAR* AxleNames[4] = { TEXT("HuracanF"), TEXT("HuracanR"), TEXT("Porsche992F"), TEXT("Porsche992R") };
        for (int32 A = 0; A < 4; ++A)
        {
            const double DryPeakDeg = FMath::RadiansToDegrees(
                TourTireMF62::FindPeakLateralSlipAngleRad(Axles[A].NominalLoadN, 0.0, Axles[A], nullptr, 1.0, 0.0));
            const double GravelPeakDeg = FMath::RadiansToDegrees(
                TourTireMF62::FindPeakLateralSlipAngleRad(Axles[A].NominalLoadN, 0.0, Axles[A], nullptr, 0.58 / 1.58, 1.0));
            Print(FString::Printf(TEXT("MF62 %s alpha_peak: dry=%.2f deg gravel=%.2f deg"),
                AxleNames[A], DryPeakDeg, GravelPeakDeg));
            TestTrue(FString::Printf(TEXT("MF62 %s dry peak stays sharp (6.0-8.0 deg)"), AxleNames[A]),
                DryPeakDeg >= 6.0 && DryPeakDeg <= 8.0);
            TestTrue(FString::Printf(TEXT("MF62 %s loose gravel peak widens to 16-20 deg"), AxleNames[A]),
                GravelPeakDeg >= 16.0 && GravelPeakDeg <= 20.0);
        }

        // Verify SU7 Ultra widens peak slip angle to 18 deg on gravel.
        TourUltra::FVehicleState Su7VS;
        Su7VS.ApplyProfile(MakeProfileById(ETourVehicleId::Su7Ultra));
        TourUltra::FBattery Bat;
        TourUltra::FContact GravC[4];
        for (int32 I = 0; I < 4; ++I)
            GravC[I] = MakeFlatContact(6000.0, 25.0, int32(TourTire::ESurface::Gravel), -0.15, 1.0, 0.0, 0.0, 1.0);
        const TourUltra::FOutput Su7Out = TourUltra::Step(GravC, 25.0, 0.0, 0.0, Bat, &Su7VS, 1.0 / 960.0);
        TestTrue(TEXT("SU7 Ultra widens peak slip angle to 18 deg on gravel"),
            FMath::IsNearlyEqual(Su7Out.Wheel[0].EffectiveAlphaPeakDeg, 18.0, 0.1));
    }

    // -------------------------------------------------------------------------
    // 5. Per-Wheel Distance/Slip-Scrubbed Dirty Tires & 0% Debris on Paved Runoff
    // -------------------------------------------------------------------------
    {
        TourBrakeSurface::FState SurfState;
        TourBrakeSurface::ResetState(SurfState);
        TourBrakeSurface::FStepInput In;
        In.SpeedMps = 30.0;
        In.Dt = 1.0 / 60.0;
        for (int32 I = 0; I < 4; ++I)
        {
            In.LoadN[I] = 4000.0;
            In.WheelSpeedMps[I] = 30.0;
        }
        // Dip ONLY left wheels (0, 2) into gravel for 2.0 s; right wheels (1, 3) stay on dry asphalt!
        In.Surface[0] = int32(TourBrakeSurface::EBrakeSurface::Gravel);
        In.Surface[1] = int32(TourBrakeSurface::EBrakeSurface::DryAsphalt);
        In.Surface[2] = int32(TourBrakeSurface::EBrakeSurface::Gravel);
        In.Surface[3] = int32(TourBrakeSurface::EBrakeSurface::DryAsphalt);
        TourBrakeSurface::FEnvironmentOutput Out;
        for (int32 K = 0; K < 120; ++K) Out = TourBrakeSurface::Step(SurfState, In);

        TestTrue(TEXT("Left wheels pick up full dirty-tire contamination (-20..-25% grip loss)"),
            Out.WheelDebris[0] >= 0.99 && Out.WheelDebris[2] >= 0.99 &&
            Out.WheelDebrisGripScale[0] >= 0.75 && Out.WheelDebrisGripScale[0] <= 0.80);
        TestTrue(TEXT("Right wheels on asphalt remain strictly clean (0% debris, 100% grip)"),
            Out.WheelDebris[1] == 0.0 && Out.WheelDebris[3] == 0.0 &&
            Out.WheelDebrisGripScale[1] == 1.0 && Out.WheelDebrisGripScale[3] == 1.0);

        // Stationary hold on asphalt for 10 s: ZERO clock-time decay!
        for (int32 I = 0; I < 4; ++I)
        {
            In.Surface[I] = int32(TourBrakeSurface::EBrakeSurface::DryAsphalt);
            In.WheelSpeedMps[I] = 0.0;
        }
        In.SpeedMps = 0.0;
        const double BeforePark = SurfState.WheelDebris[0];
        for (int32 K = 0; K < 600; ++K) Out = TourBrakeSurface::Step(SurfState, In);
        TestEqual(TEXT("Dirty tires do NOT decay while parked stationary (no clock timer)"),
            SurfState.WheelDebris[0], BeforePark, 1e-12);

        // Straight rolling on asphalt at 30 m/s: still dirty at 150 m, cleanly 0% at 300 m!
        In.SpeedMps = 30.0;
        for (int32 I = 0; I < 4; ++I) In.WheelSpeedMps[I] = 30.0;
        for (int32 K = 0; K < 300; ++K) Out = TourBrakeSurface::Step(SurfState, In); // 5.0 s * 30 m/s = 150 m
        const double At150M = SurfState.WheelDebris[0];
        for (int32 K = 0; K < 300; ++K) Out = TourBrakeSurface::Step(SurfState, In); // +150 m = 300 m total
        const double At300M = SurfState.WheelDebris[0];
        TestTrue(TEXT("Straight asphalt rolling scrubs dirty tires ~50% at 150 m and 0% by 300 m"),
            At150M > 0.40 && At150M < 0.60 && At300M <= 1e-6);

        // Cornering lateral scrub clears strictly faster than straight rolling (~250 m vs 300 m).
        TourBrakeSurface::ResetState(SurfState);
        SurfState.WheelDebris[0] = 1.0;
        SurfState.Debris = 1.0;
        In.SlipAngleRad[0] = FMath::DegreesToRadians(5.0);
        double ScrubDistM = 0.0;
        for (int32 K = 0; K < 1200 && SurfState.WheelDebris[0] > 1e-6; ++K)
        {
            TourBrakeSurface::Step(SurfState, In);
            ScrubDistM += 30.0 * In.Dt;
        }
        Print(FString::Printf(TEXT("dirty tire scrub distance: straight=300.0m cornering5deg=%.1fm"), ScrubDistM));
        TestTrue(TEXT("Cornering lateral scrub clears dirty tires in 200-280 m (faster than 300 m straight)"),
            ScrubDistM >= 200.0 && ScrubDistM <= 280.0);

        // Clean PavedRunoff (SurfaceKind = 5) triggers 0% debris and retains ~95% dry grip!
        TourUltra::FVehicleState Gt3PavedVS;
        Gt3PavedVS.ApplyProfile(MakeProfileById(ETourVehicleId::HuracanGt3));
        TourUltra::FBattery Bat;
        TourUltra::FContact PavedC[4];
        for (int32 I = 0; I < 4; ++I)
            PavedC[I] = MakeFlatContact(3500.0, 40.0, int32(TourTire::ESurface::PavedRunoff), 0.0, 0.0, 0.0, 0.0, 1.0);
        TourUltra::FOutput PavedOut;
        for (int32 K = 0; K < 180; ++K) PavedOut = TourUltra::Step(PavedC, 40.0, 0.0, 0.0, Bat, &Gt3PavedVS, 1.0 / 60.0);
        TestTrue(TEXT("Clean PavedRunoff produces 0% debris, 0 N plowing drag, and ~95% dry grip (NOT grass 29%!)"),
            PavedOut.MaxTireDebris == 0.0 && PavedOut.PlowDragN == 0.0 &&
            PavedOut.Wheel[0].SurfaceMuScale >= 0.90 && PavedOut.Wheel[0].SurfaceMuScale <= 0.98);
    }

    // -------------------------------------------------------------------------
    // 6. TourRoadRoughness ClassD + FFB Gravel Chatter + Gamepad Haptics Gravel
    // -------------------------------------------------------------------------
    {
        TestTrue(TEXT("TourRoadRoughness maps Gravel(4)->ClassD and PavedRunoff(5)->ClassB"),
            TourRoadRoughness::SurfaceClassFromTrackKind(4, true) == TourRoadRoughness::ESurfaceClass::ClassD &&
            TourRoadRoughness::SurfaceClassFromTrackKind(5, true) == TourRoadRoughness::ESurfaceClass::ClassB);
        const double RmsC = TourRoadRoughness::TheoreticalRmsHeightM(TourRoadRoughness::ESurfaceClass::ClassC);
        const double RmsD = TourRoadRoughness::TheoreticalRmsHeightM(TourRoadRoughness::ESurfaceClass::ClassD);
        TestEqual(TEXT("ClassD analytical ISO-8608 RMS = exact 2x ClassC (~14.20 mm)"), RmsD, 2.0 * RmsC, 1e-9);
        double MinNzD = 1.0;
        for (int32 K = 0; K < 500; ++K)
        {
            const auto S = TourRoadRoughness::EvaluateTrack(K * 0.5, 0.0, TourRoadRoughness::ESurfaceClass::ClassD);
            MinNzD = FMath::Min(MinNzD, S.Normal.Z);
        }
        TestTrue(TEXT("ClassD roughness normals remain safe (N.Z >= MinSafeNormalZ 0.94)"),
            MinNzD >= TourRoadRoughness::Constants::MinSafeNormalZ);

        // FFB gravel chatter & directional L/R tug.
        const double FfbDry = TourContactSim::ComputeFfbGravelChatterNm(0.0, 0.0, 35.0, 0.25);
        double FfbRightMax = -1e9, FfbLeftMin = 1e9, FfbBothPeak = 0.0;
        for (int32 K = 0; K < 120; ++K)
        {
            const double T = K * 0.002;
            FfbRightMax = FMath::Max(FfbRightMax, TourContactSim::ComputeFfbGravelChatterNm(0.0, 1.0, 30.0, T));
            FfbLeftMin = FMath::Min(FfbLeftMin, TourContactSim::ComputeFfbGravelChatterNm(1.0, 0.0, 30.0, T));
            FfbBothPeak = FMath::Max(FfbBothPeak, FMath::Abs(TourContactSim::ComputeFfbGravelChatterNm(1.0, 1.0, 30.0, T)));
        }
        TestTrue(TEXT("FFB gravel chatter is exact 0 on dry asphalt, nonzero on gravel, and directional on L/R dip"),
            FfbDry == 0.0 && FfbBothPeak > 0.8 && FfbRightMax > 1.0 && FfbLeftMin < -1.0);

        // Gamepad haptics gravel rumble (spatially split L/R, exact 0 delta on dry asphalt).
        TourHaptics::FHapticsConfig HCfg;
        TourHaptics::FHapticsState HStateDry, HStateLeftGrav;
        TourHaptics::FHapticsInput HInDry;
        HInDry.SpeedMps = 25.0;
        HInDry.Contacts = 4;
        for (int32 I = 0; I < 4; ++I) HInDry.WheelLoadN[I] = 3500.0;
        TourHaptics::FHapticsInput HInLeftGrav = HInDry;
        HInLeftGrav.WheelGravelFraction[0] = 1.0;
        HInLeftGrav.WheelGravelFraction[2] = 1.0;
        TourHaptics::FHapticsOutput OutDry, OutGrav;
        for (int32 K = 0; K < 30; ++K)
        {
            OutDry = TourHaptics::Step(HInDry, 1.0 / 60.0, HCfg, HStateDry);
            OutGrav = TourHaptics::Step(HInLeftGrav, 1.0 / 60.0, HCfg, HStateLeftGrav);
        }
        TestTrue(TEXT("Gamepad haptics outputs strong spatially split L/R gravel rumble while right/dry stays silent"),
            OutDry.IsZero() && OutGrav.LeftLarge > 0.25f && OutGrav.LeftSmall > 0.15f &&
            OutGrav.RightLarge <= 1e-4f && OutGrav.RightSmall <= 1e-4f);
    }

    // -------------------------------------------------------------------------
    // 7. AI Gravel-Escape Awareness & 100% Bit-Identical Dry Asphalt Zero Regression
    // -------------------------------------------------------------------------
    {
        // Dry asphalt zero regression across ALL 3 cars: PlowDragN == 0, WheelDebris == 0,
        // MF6.2 LooseSurfaceBlend == 0 produces bit-identical forces.
        const ETourVehicleId AllCars[3] = {
            ETourVehicleId::Su7Ultra, ETourVehicleId::HuracanGt3, ETourVehicleId::Porsche992Gt3R
        };
        for (ETourVehicleId CarId : AllCars)
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(MakeProfileById(CarId));
            TourUltra::FBattery Bat;
            TourUltra::FContact DryC[4];
            for (int32 I = 0; I < 4; ++I)
                DryC[I] = MakeFlatContact(3500.0, 50.0, int32(TourTire::ESurface::DryAsphalt), -0.08, 0.0, 0.0, 0.0, 0.0);
            const TourUltra::FOutput DryOut = TourUltra::Step(DryC, 50.0, 0.75, 0.0, Bat, &VS, 1.0 / 960.0);
            TestTrue(TEXT("Dry asphalt produces exact 0 PlowDragN, 0 TireDebris, 0 GravelSinkageM across all 3 cars"),
                DryOut.PlowDragN == 0.0 && DryOut.MaxTireDebris == 0.0 &&
                VS.GravelSinkageM[0] == 0.0 && VS.GravelSinkageM[1] == 0.0 &&
                VS.GravelSinkageM[2] == 0.0 && VS.GravelSinkageM[3] == 0.0);
        }

        // AI gravel-escape awareness: bit-identical when Gravel==0 & Debris==0, smooth cap on gravel.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TArray<FVector> CenterPts;
        ATourTrack::BuildCenterline(CenterPts, TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute Route;
        Route.Init(CenterPts, SilverSurvey->NominalHalfWidthCm);
        Route.Survey = SilverSurvey;
        TourDrive::FVehicleEnvelope Env;
        TourUltra::FVehicleState Gt3VS;
        Gt3VS.ApplyProfile(MakeProfileById(ETourVehicleId::HuracanGt3));
        Env.UseGT3(1.0, Gt3VS);

        TourDrive::FRacingDriver BaseAi, GravelAi;
        BaseAi.Plan(Route, Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);
        GravelAi.Plan(Route, Env, 0.0, TourDrive::EAIDifficulty::High, TourDrive::EAIPersonality::Balanced);

        const FVector2D StartPos = Route.Points[0];
        const FVector2D StartFwd = (Route.Points[1] - Route.Points[0]).GetSafeNormal();
        const FVector2D StartVel = StartFwd * 10.0;
        float SteerBase = 0.f, ThrBase = 0.f, BrkBase = 0.f;
        float SteerZero = 0.f, ThrZero = 0.f, BrkZero = 0.f;
        double TgtBase = 0.0, TgtZero = 0.0;
        BaseAi.Drive(1.0 / 60.0, 0, StartPos, StartFwd, StartVel, 0.0, 0.0, 1.45, 2.65, 25.0,
            SteerBase, ThrBase, BrkBase, TgtBase);
        GravelAi.SetSurfaceFeedback(0.0, 0.0);
        GravelAi.Drive(1.0 / 60.0, 0, StartPos, StartFwd, StartVel, 0.0, 0.0, 1.45, 2.65, 25.0,
            SteerZero, ThrZero, BrkZero, TgtZero);
        TestTrue(TEXT("AI with SetSurfaceFeedback(0, 0) is 100% bit-identical on dry asphalt"),
            SteerBase == SteerZero && ThrBase == ThrZero && BrkBase == BrkZero && TgtBase == TgtZero);

        // Push AI off-track into gravel at low speed -> smooth capped throttle & bounded steering!
        GravelAi.SetSurfaceFeedback(1.0, 0.9);
        float SteerGrav = 0.f, ThrGrav = 0.f, BrkGrav = 0.f;
        double TgtGrav = 0.0;
        const FVector2D RightDir(-StartFwd.Y, StartFwd.X);
        const FVector2D OffTrackPos = StartPos + RightDir * 1400.0; // 14 m wide in gravel trap
        for (int32 Tick = 0; Tick < 20; ++Tick)
        {
            GravelAi.Drive(1.0 / 60.0, 0, OffTrackPos, StartFwd, StartFwd * 8.0, 0.0, 0.02, 1.45, 2.65, 25.0,
                SteerGrav, ThrGrav, BrkGrav, TgtGrav);
        }
        Print(FString::Printf(TEXT("AI gravel escape: steer=%.3f (%.2f deg) thr=%.3f brk=%.3f"),
            SteerGrav, double(SteerGrav) * 25.0, ThrGrav, BrkGrav));
        TestTrue(TEXT("AI in gravel trap caps aggressive throttle & maintains smooth positive straight escape"),
            ThrGrav > 0.25f && ThrGrav <= float(TourDrive::AiGravelThrottleCap) + 1e-4f &&
            FMath::Abs(double(SteerGrav) * 25.0) <= FMath::RadiansToDegrees(TourDrive::AiGravelSteerCapRad) + 0.5);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
