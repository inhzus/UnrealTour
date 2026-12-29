#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"
#include "TourAero.h"
#include "TourCollisionModel.h"
#include "TourContact.h"
#include "TourContactSim.h"
#include "TourDamage.h"
#include "TourPhysicsCore.h"
#include "TourPhysicsFeelAudit.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "TourWheelModal.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "../../TourMode.h"
#include "../../Track/CircuitCollisions.h"
#include "../../Track/TourTrack.h"
#include "../../Track/TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "ProceduralMeshComponent.h"

namespace TourPhysics20Wave2TestInternal
{
inline constexpr ETourVehicleId AllGt3Ids[5] = {
    ETourVehicleId::HuracanGt3,
    ETourVehicleId::Porsche992Gt3R,
    ETourVehicleId::MercedesAmgGt3Evo,
    ETourVehicleId::BmwM4Gt3,
    ETourVehicleId::McLaren720SGt3
};

struct FScopedChaosTrackWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;
    TourDrive::FRoute Route;
    TSharedPtr<const FTourTiles> SharedTiles;

    FScopedChaosTrackWorld(const TCHAR* WorldName, TourTrackRegistry::ETourCircuitId CircuitId)
    {
        UWorld::InitializationValues IVS;
        IVS.InitializeScenes(true)
           .AllowAudioPlayback(false)
           .RequiresHitProxies(false)
           .CreatePhysicsScene(true)
           .CreateNavigation(false)
           .CreateAISystem(false)
           .ShouldSimulatePhysics(true)
           .EnableTraceCollision(true);

        World = UWorld::CreateWorld(EWorldType::Game, false, FName(WorldName),
            nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World) return;
        FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
        Context.SetCurrentWorld(World);

        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->bShouldSimulatePhysics = true;
        World->BeginPlay();

        Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
        if (Track)
        {
            Track->SetTrackId(CircuitId);
            Track->FinishSpawning(FTransform::Identity);
            Route.InitFromSurvey(Track->GetSurvey());
            SharedTiles = TourContactSim::GetOrBuildTrackTiles(Track, Route);
        }
    }

    ~FScopedChaosTrackWorld()
    {
        SharedTiles.Reset();
        if (World)
        {
            if (Track && !Track->IsActorBeingDestroyed())
            {
                Track->Destroy();
                Track = nullptr;
            }
            GEngine->DestroyWorldContext(World);
            World->DestroyWorld(false);
            World = nullptr;
        }
    }

    void StepWorld(float Dt) const
    {
        if (!World) return;
        ++GFrameCounter;
        World->Tick(LEVELTICK_All, Dt);
    }
};

struct FChaosCarRig
{
    ATourDriver* Driver = nullptr;
    TSharedPtr<FTourContactSim> Sim;
    int32 LastEdge = 0;

    bool Spawn(FScopedChaosTrackWorld& Env, ETourVehicleId VehicleId,
               const FTransform& SlotTx, const FVector& InitialVelCm)
    {
        Driver = FTourContactSim::SpawnCollisionTestDriverForTest(
            Env.World, Env.Track, Env.Route, VehicleId, SlotTx, InitialVelCm);
        if (!Driver) return false;
        LastEdge = Env.Route.Project3D(SlotTx.GetLocation()).Edge;
        Sim = MakeShared<FTourContactSim>(*Driver, Env.SharedTiles);
        return Sim.IsValid();
    }

    void BeginStep(const FScopedChaosTrackWorld& Env, const TourContact::FControls& Ctrl)
    {
        if (!Driver || !Sim) return;
        const FVector Pos = Driver->GetActorLocation();
        LastEdge = Env.Route.Project3D(Pos, LastEdge).Edge;
        Sim->Begin(true, LastEdge, Ctrl);
    }

    void FinishStep(float Dt)
    {
        if (Sim) Sim->Finish(Dt);
    }

    void Destroy()
    {
        if (Sim) { Sim->Stop(); Sim.Reset(); }
        if (Driver) { FTourContactSim::DestroyTestDriverForTest(Driver); Driver = nullptr; }
    }

    ~FChaosCarRig() { Destroy(); }
};
} // namespace TourPhysics20Wave2TestInternal

// ============================================================================
// 1. Physics 2.0 Wave 2 — Seams #1, #2, #3, #4 Unit & 960 Hz Solver Suite
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics20Wave2SeamsTest,
    "UnrealTour.Physics.Physics20Wave2Seams",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics20Wave2SeamsTest::RunTest(const FString&)
{
    using namespace TourPhysics20Wave2TestInternal;
    constexpr double Dt960 = 1.0 / 960.0;
    constexpr double Dt60 = 1.0 / 60.0;

    auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS20_W2 %s"), *Line);
    };
    auto FlatRoad = [](FVector, double& Beyond) -> double { Beyond = -1.0; return 0.0; };
    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};

    auto MakeGt3Body = [](const TourVehicleRegistry::FVehicleEntry& Entry,
                          const TourUltra::FVehicleProfile& Prof, double SpeedMps, double GroundZ = 0.0) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, GroundZ + 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    // -------------------------------------------------------------------------
    // Seam #1: Series spring stiffness conversion, 5-car static ride height &
    // 1g roll gradient parity (<= +-0.03 deg), true unilateral UnsprungTireLoadN
    // coupling to MF6.2 & WheelModalNm FFB, and exact FForceLedger closure.
    // -------------------------------------------------------------------------
    {
        TestTrue(TEXT("W2-S1 SeriesMinMarginRatio named constant == 0.15"),
            FMath::IsNearlyEqual(TourVehicle::Unsprung::SeriesMinMarginRatio, 0.15, 1e-12));
        TestTrue(TEXT("W2-S1 Progressive carcass & Maxwell damping named constants"),
            FMath::IsNearlyEqual(TourVehicle::Unsprung::MaxCarcassDynamicSpikeN, 5200.0, 1e-6)
            && FMath::IsNearlyEqual(TourVehicle::Unsprung::CarcassProgStartM, 0.009, 1e-12)
            && FMath::IsNearlyEqual(TourVehicle::Unsprung::CarcassProgBlendM, 0.005, 1e-12)
            && FMath::IsNearlyEqual(TourVehicle::Unsprung::CarcassProgMaxExtraK, 225000.0, 1e-6)
            && FMath::IsNearlyEqual(TourVehicle::Unsprung::SeriesFrontPackerStartScale, 0.85, 1e-12)
            && FMath::IsNearlyEqual(TourVehicle::Unsprung::MaxwellBodyDampCompGain, 1.48, 1e-12)
            && FMath::IsNearlyEqual(TourVehicle::Unsprung::MaxwellHeaveOnsetMps, 0.06, 1e-12));
        {
            double F0 = -1., K0 = -1., F12 = 0., K12 = 0., F20 = 0., K20 = 0.;
            TourVehicle::Unsprung::EvaluateProgressiveCarcass(0.008, F0, K0);
            TourVehicle::Unsprung::EvaluateProgressiveCarcass(0.012, F12, K12);
            TourVehicle::Unsprung::EvaluateProgressiveCarcass(0.020, F20, K20);
            TestTrue(TEXT("W2-S1 EvaluateProgressiveCarcass exact zero <= 9mm, C1 ramp, & bounded slope > 14mm"),
                F0 == 0.0 && K0 == 0.0
                && F12 > 0.0 && K12 > 0.0 && K12 < TourVehicle::Unsprung::CarcassProgMaxExtraK
                && FMath::IsNearlyEqual(K20, TourVehicle::Unsprung::CarcassProgMaxExtraK, 1e-6)
                && FMath::IsNearlyEqual(F20, 225000.0 * (0.011 - 0.0025), 1e-6));
        }

        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const auto& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
            const TourVehicle::FSuspensionSpec Eff = TourVehicle::FSuspensionSpec::ForVehicle(Id);
            const auto NomF = TourVehicle::Unsprung::ResolveAxleUnsprungParams(Id, true, false);
            const auto NomR = TourVehicle::Unsprung::ResolveAxleUnsprungParams(Id, false, false);
            const TourVehicle::FSuspensionSpec Ser = TourVehicle::Unsprung::ConvertToSeries2DofSpec(
                Eff, NomF.TireRateNPerM, NomR.TireRateNPerM);

            // Exact series heave & roll spring identities.
            const double CheckHeaveF = (Ser.FrontWheelRateNPerM * NomF.TireRateNPerM)
                / (Ser.FrontWheelRateNPerM + NomF.TireRateNPerM);
            const double CheckHeaveR = (Ser.RearWheelRateNPerM * NomR.TireRateNPerM)
                / (Ser.RearWheelRateNPerM + NomR.TireRateNPerM);
            const double KrollEffF = Eff.FrontWheelRateNPerM + 2.0 * Eff.AntiRollFrontNPerM;
            const double KrollSerF = Ser.FrontWheelRateNPerM + 2.0 * Ser.AntiRollFrontNPerM;
            const double CheckRollF = (KrollSerF * NomF.TireRateNPerM) / (KrollSerF + NomF.TireRateNPerM);
            const double KrollEffR = Eff.RearWheelRateNPerM + 2.0 * Eff.AntiRollRearNPerM;
            const double KrollSerR = Ser.RearWheelRateNPerM + 2.0 * Ser.AntiRollRearNPerM;
            const double CheckRollR = (KrollSerR * NomR.TireRateNPerM) / (KrollSerR + NomR.TireRateNPerM);

            TestTrue(FString::Printf(TEXT("W2-S1 %s exact series heave & roll stiffness"), Entry.Id),
                FMath::IsNearlyEqual(CheckHeaveF, Eff.FrontWheelRateNPerM, 1e-6)
                && FMath::IsNearlyEqual(CheckHeaveR, Eff.RearWheelRateNPerM, 1e-6)
                && FMath::IsNearlyEqual(CheckRollF, KrollEffF, 1e-6)
                && FMath::IsNearlyEqual(CheckRollR, KrollEffR, 1e-6));

            // Static ride height zero bounce at Z = 0.0 m.
            TourUltra::FVehicleState VSStat;
            VSStat.ApplyProfile(Prof);
            TourContact::FBody BStat = MakeGt3Body(Entry, Prof, 0.0, 0.0);
            TourUltra::FBattery PackStat;
            double MaxPosErrM = 0.0;
            for (int32 F = 0; F < 30; ++F)
            {
                TourContact::FControls C;
                TourContact::FResult R;
                TourContact::Solve(BStat, C, PackStat, Dt60, 16, FlatRoad, NoOpObserve, R, &VSStat);
                TestTrue(TEXT("W2-S1 static FForceLedger valid"), R.Ledger.Validate());
                BStat.Advance(R.Force, R.Torque, Dt60);
                MaxPosErrM = FMath::Max(MaxPosErrM, FMath::Abs(BStat.X.Z - 0.50));
            }
            TestTrue(FString::Printf(TEXT("W2-S1 %s static ride height preserved (< 1e-5 m, got %.2e)"), Entry.Id, MaxPosErrM),
                MaxPosErrM < 1e-5);

            // 1g steady-state cornering roll gradient parity: compare true 2-DOF (bUnsprungDynamics=true)
            // vs rigid-hub baseline (bUnsprungDynamics=false) -> must stay within +-0.03 deg/g.
            auto MeasureRollGradientDegPerG = [&](bool bUnsprung) -> double
            {
                TourUltra::FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.bUnsprungDynamics = bUnsprung;
                VS.Gear = 3; VS.PendingGear = 3; VS.ClutchEngagement = 1.0;
                const double SpeedMps = 36.0;
                VS.EngineRpm = FMath::Clamp((SpeedMps / Prof.WheelRadiusForCorner(2)) * Prof.GearRatios[2] * Prof.FinalDrive * (30.0 / UE_DOUBLE_PI), Prof.IdleRpm, Prof.RedlineRpm - 300.0);
                for (int32 I = 0; I < 4; ++I) { VS.WheelOmega[I] = SpeedMps / Prof.WheelRadiusForCorner(I); VS.WheelDynInitialized[I] = true; }
                TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                TourUltra::FBattery Pack;
                double SumRollDeg = 0.0, SumAyG = 0.0;
                int32 Count = 0;
                for (int32 F = 0; F < 120; ++F)
                {
                    TourContact::FControls C;
                    C.Steer = 2.4f;
                    C.Pedal = float(FMath::Clamp(0.20 + 0.15 * (SpeedMps - B.V.Size2D()), 0.0, 0.55));
                    TourContact::FResult R;
                    TourContact::Solve(B, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, R, &VS);
                    B.Advance(R.Force, R.Torque, Dt60);
                    if (F >= 80)
                    {
                        const double RollDeg = FMath::Abs(FMath::RadiansToDegrees(
                            FMath::Asin(FMath::Clamp(B.R.GetRightVector().Z, -1.0, 1.0))));
                        const double AyG = FMath::Abs(B.W.Z * B.V.Size2D()) / 9.81;
                        if (AyG > 0.3)
                        {
                            SumRollDeg += RollDeg;
                            SumAyG += AyG;
                            ++Count;
                        }
                    }
                }
                return (Count > 0 && SumAyG > 0.0) ? (SumRollDeg / SumAyG) : 0.0;
            };

            const double Roll2Dof = MeasureRollGradientDegPerG(true);
            const double RollRef = MeasureRollGradientDegPerG(false);
            const double RollDelta = FMath::Abs(Roll2Dof - RollRef);
            Print(FString::Printf(TEXT("seam1_roll %s 2dof=%.4f deg/g ref=%.4f deg/g delta=%.4f deg/g"),
                Entry.Id, Roll2Dof, RollRef, RollDelta));
            TestTrue(FString::Printf(TEXT("W2-S1 %s 1g roll gradient within +-0.03 deg/g (delta=%.4f)"), Entry.Id, RollDelta),
                RollDelta <= 0.03);
        }

        // Verify 49.5 mm serrated kerb strike couples UnsprungTireLoadN directly into MF6.2
        // (eliminating the Wave 1 47.6 pp ripple lag) and drives WheelModalNm FFB cleanly.
        const TourPhysicsFeelAudit::FFeelAuditReport Audit = TourPhysicsFeelAudit::RunFullAudit();
        TestTrue(TEXT("W2-S1 FeelAudit all gates pass"), Audit.bAllGatesPass);
        if (Audit.KerbHopBaseline.Num() >= 2)
        {
            const auto& K120 = Audit.KerbHopBaseline[0];
            const auto& K180 = Audit.KerbHopBaseline[1];
            const double Gap120 = FMath::Abs(K120.LoadRipplePct - K120.UnsprungRipplePct);
            const double Gap180 = FMath::Abs(K180.LoadRipplePct - K180.UnsprungRipplePct);
            Print(FString::Printf(TEXT("seam1_kerb 120kph: MF62=%.1f%% vs Unsprung=%.1f%% (gap=%.1fpp) | 180kph: MF62=%.1f%% vs Unsprung=%.1f%% (gap=%.1fpp)"),
                K120.LoadRipplePct, K120.UnsprungRipplePct, Gap120,
                K180.LoadRipplePct, K180.UnsprungRipplePct, Gap180));
            TestTrue(TEXT("W2-S1 120 kph MF6.2 kerb load ripple closely matches wheel-end UnsprungTireLoadN (gap < 15 pp vs 47.6 pp Wave 1)"),
                Gap120 < 15.0 && K120.LoadRipplePct > 205.0);
            TestTrue(TEXT("W2-S1 180 kph MF6.2 kerb load ripple closely matches wheel-end UnsprungTireLoadN (gap < 15 pp)"),
                Gap180 < 15.0);
        }
        TestEqual(TEXT("W2-S1 FeelAudit ForceLedger 0 failures"), Audit.PerfAndIntegrity.LedgerFailures, 0);
        TestTrue(TEXT("W2-S1 FeelAudit 960 Hz single-car avg <= 20.0 us/step"),
            Audit.PerfAndIntegrity.SingleStepAvgUs <= TourPhysicsFeelAudit::Constants::SingleStepBudgetUs);
        TestTrue(TEXT("W2-S1 FeelAudit 12-car parallel batch < 2.5 ms/frame"),
            Audit.PerfAndIntegrity.Batch12CarFrameMs < TourPhysicsFeelAudit::Constants::Batch12CarBudgetMs);
    }

    // -------------------------------------------------------------------------
    // Seam #2: Coupled aero pitch-ride-height formula (no dive double-counting),
    // static reference (58, 74 mm) < 0.1%, front-splitter stall diffuser washout (8-12%).
    // -------------------------------------------------------------------------
    {
        using namespace TourAero;
        TestTrue(TEXT("W2-S2 FiaSplitterStallDiffuserWashout in [0.08, 0.12]"),
            FiaSplitterStallDiffuserWashout >= 0.08 && FiaSplitterStallDiffuserWashout <= 0.12);

        const FAeroMap Su7Map = FAeroMap::GTRoadCar();
        TestFalse(TEXT("W2-S2 SU7 GTRoadCar leaves coupled pitch disabled (0-ULP EV parity)"), Su7Map.bCoupledPitchRideHeight);
        TestEqual(TEXT("W2-S2 SU7 GTRoadCar leaves diffuser washout 0.0"), Su7Map.SplitterStallDiffuserWashout, 0.0, 0.0);

        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const auto& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
            const FAeroMap Map = FAeroMap::ForVehicle(Prof);
            TestTrue(FString::Printf(TEXT("W2-S2 %s coupled pitch & diffuser washout enabled"), Entry.Id),
                Map.bCoupledPitchRideHeight && FMath::IsNearlyEqual(Map.SplitterStallDiffuserWashout, FiaSplitterStallDiffuserWashout, 1e-12));

            // Static reference match (< 0.1% -> exact 0.0%).
            const FAeroState Ref = LevelState(250.0 / 3.6, Map);
            const FAeroOutput OutRef = Evaluate(Ref, Map);
            const double ExpectedDownN = 0.5 * Map.AirDensity * Map.DownArea * FMath::Square(250.0 / 3.6);
            const double RelErr = FMath::Abs(OutRef.DownforceN - ExpectedDownN) / ExpectedDownN;
            TestTrue(FString::Printf(TEXT("W2-S2 %s static ref matches < 0.1%% (err=%.2e)"), Entry.Id, RelErr),
                RelErr < 1e-3 && FMath::IsNearlyEqual(OutRef.DiffuserWashoutFactor, 1.0, 1e-12));

            // Physical braking dive: Pitch = -1.2 deg accompanied by consistent geometric h_F drop & h_R rise.
            const double DiveRad = FMath::DegreesToRadians(-1.2);
            FAeroState DiveState = Ref;
            DiveState.PitchRad = DiveRad;
            DiveState.RideHeightFrontM = Map.RideHeightRefFrontM + DiveRad * Map.CgFromFrontAxleM;
            DiveState.RideHeightRearM = Map.RideHeightRefRearM - DiveRad * (Map.WheelbaseM - Map.CgFromFrontAxleM);
            const FAeroOutput OutDive = Evaluate(DiveState, Map);
            TestTrue(FString::Printf(TEXT("W2-S2 %s braking dive eliminates double-counting (PitchFactorFront=%.4f == 1.0)"), Entry.Id, OutDive.PitchFactorFront),
                FMath::IsNearlyEqual(OutDive.PitchFactorFront, 1.0, 1e-4)
                && FMath::IsNearlyEqual(OutDive.PitchFactorRear, 1.0, 1e-4)
                && OutDive.RideHeightFactorFront > 1.02
                && OutDive.FrontBalanceEff > OutRef.FrontBalanceEff);

            // Front splitter stall (< 22 mm -> 14 mm) smoothly attenuates rear diffuser downforce by 8-12% (10.0%).
            FAeroState At22 = Ref; At22.RideHeightFrontM = 0.022;
            FAeroState At18 = Ref; At18.RideHeightFrontM = 0.018;
            FAeroState At14 = Ref; At14.RideHeightFrontM = 0.014;
            const FAeroOutput O22 = Evaluate(At22, Map);
            const FAeroOutput O18 = Evaluate(At18, Map);
            const FAeroOutput O14 = Evaluate(At14, Map);
            const double RearLossPct = (1.0 - O14.DiffuserWashoutFactor) * 100.0;
            Print(FString::Printf(TEXT("seam2_aero %s divePitchF=%.4f stallWashout(22/18/14mm)=%.3f/%.3f/%.3f (rearLoss=%.1f%%)"),
                Entry.Id, OutDive.PitchFactorFront, O22.DiffuserWashoutFactor, O18.DiffuserWashoutFactor, O14.DiffuserWashoutFactor, RearLossPct));
            TestTrue(FString::Printf(TEXT("W2-S2 %s diffuser washout smooth & in [8%%, 12%%]"), Entry.Id),
                FMath::IsNearlyEqual(O22.DiffuserWashoutFactor, 1.0, 1e-12)
                && O18.DiffuserWashoutFactor < 1.0 && O18.DiffuserWashoutFactor > O14.DiffuserWashoutFactor
                && RearLossPct >= 8.0 && RearLossPct <= 12.0
                && O14.FrontBalanceEff < O22.FrontBalanceEff);
        }
    }

    // -------------------------------------------------------------------------
    // Seam #3: Tire pressure -> 3-zone crown load (|DeltaT_mid - DeltaT_shoulder|
    // sign flip >= 3.0 C between +0.25 bar and -0.25 bar) & 3-zone wear -> grip SSOT.
    // -------------------------------------------------------------------------
    {
        using namespace TourTireMF62;
        TestTrue(TEXT("W2-S3 PressureCrownShiftGain named constant == 0.72"),
            FMath::IsNearlyEqual(Constants::PressureCrownShiftGain, 0.72, 1e-12));

        auto RunPressureStint = [&](double DeltaBar, double& OutMidMinusShoulderC, double& OutMidShare)
        {
            FThermal3ZoneParams P;
            P.ColdPressureKPa = Constants::Gt3ColdPressureKPa + DeltaBar * 100.0;
            FThermal3ZoneState St;
            St.Init(82.0, 75.0, P);
            FThermal3ZoneInput In;
            In.SlipPowerW = 7500.0;
            In.RollingPowerW = 850.0;
            In.ForwardSpeedMps = 45.0;
            In.InwardCamberRad = 0.0;
            In.LateralLoadShift = 0.0;
            In.BrakeRotorTempC = 320.0;
            for (int32 K = 0; K < 1200; ++K) // 20 s at 60 Hz
            {
                StepThermal3Zone(St, In, P, Dt60);
            }
            const double ShoulderAvgC = 0.5 * (St.TreadC[0] + St.TreadC[2]);
            OutMidMinusShoulderC = St.TreadC[1] - ShoulderAvgC;
            OutMidShare = St.ZoneLoadShare[1];
        };

        double OverDeltaC = 0.0, OverMidShare = 0.0;
        double UnderDeltaC = 0.0, UnderMidShare = 0.0;
        RunPressureStint(+0.25, OverDeltaC, OverMidShare);
        RunPressureStint(-0.25, UnderDeltaC, UnderMidShare);
        const double SignFlipSpanC = OverDeltaC - UnderDeltaC;
        Print(FString::Printf(TEXT("seam3_pressure +0.25bar: dT=%+.2fC (midShare=%.3f) | -0.25bar: dT=%+.2fC (midShare=%.3f) | flip=%.2fC"),
            OverDeltaC, OverMidShare, UnderDeltaC, UnderMidShare, SignFlipSpanC));
        TestTrue(TEXT("W2-S3 Overpressure heats center (>0) and underpressure heats shoulders (<0) with sign-flip >= 3.0 C"),
            OverDeltaC > 1.5 && UnderDeltaC < -1.5 && SignFlipSpanC >= 3.0 && OverMidShare > UnderMidShare + 0.08);

        // 3-zone load-weighted wear -> local grip degradation + uniform parity.
        FThermal3ZoneState UniformSt;
        UniformSt.ZoneWear[0] = UniformSt.ZoneWear[1] = UniformSt.ZoneWear[2] = 0.50;
        TourTire::FTireState RefScalar;
        RefScalar.Wear = 0.50;
        TourTire::FParams Gt3TP;
        Gt3TP.bUseThreePhaseGt3WearCurve = true;
        const double Uniform3z = EvaluateThermal3ZoneWearGripScale(UniformSt, Gt3TP.WearGripLoss, Gt3TP.MinWearGripScale, true);
        const double UniformSc = TourTire::WearGripScale(RefScalar, Gt3TP);
        TestTrue(TEXT("W2-S3 Uniform 3-zone wear grip matches scalar TourTire::WearGripScale"),
            FMath::IsNearlyEqual(Uniform3z, UniformSc, 1e-12));

        FThermal3ZoneState AsymOuterLoad, AsymInnerLoad;
        AsymOuterLoad.ZoneWear[0] = 0.08; AsymOuterLoad.ZoneWear[1] = 0.15; AsymOuterLoad.ZoneWear[2] = 0.90;
        AsymOuterLoad.ZoneLoadShare[0] = 0.14; AsymOuterLoad.ZoneLoadShare[1] = 0.31; AsymOuterLoad.ZoneLoadShare[2] = 0.55;
        AsymInnerLoad = AsymOuterLoad;
        AsymInnerLoad.ZoneLoadShare[0] = 0.55; AsymInnerLoad.ZoneLoadShare[1] = 0.31; AsymInnerLoad.ZoneLoadShare[2] = 0.14;
        const double GripOnWornOuter = EvaluateThermal3ZoneWearGripScale(AsymOuterLoad, Gt3TP.WearGripLoss, Gt3TP.MinWearGripScale, true);
        const double GripOnFreshInner = EvaluateThermal3ZoneWearGripScale(AsymInnerLoad, Gt3TP.WearGripLoss, Gt3TP.MinWearGripScale, true);
        Print(FString::Printf(TEXT("seam3_wear_grip wornOuterLoaded=%.4f vs freshInnerLoaded=%.4f"),
            GripOnWornOuter, GripOnFreshInner));
        TestTrue(TEXT("W2-S3 Loading worn outer zone reduces local grip more than loading fresh inner zone"),
            GripOnWornOuter < GripOnFreshInner - 0.05);
    }

    // -------------------------------------------------------------------------
    // Seam #4 Unit: Armco elastoplastic yield & slide drag, dual CarCar+Barrier
    // damage preservation, tiered light door-rub de-sticking.
    // -------------------------------------------------------------------------
    {
        using namespace TourCollisionModel;

        // Armco constants & speed-dependent guardrail slide drag.
        TestTrue(TEXT("W2-S4 Armco yield offset constants in [0.15, 0.25] m"),
            FMath::IsNearlyEqual(ArmcoYieldMinOffsetM, 0.15, 1e-9)
            && FMath::IsNearlyEqual(ArmcoYieldMaxOffsetM, 0.25, 1e-9)
            && FMath::IsNearlyEqual(ComputeArmcoYieldAllowedOffsetM(8.0), 0.15, 1e-9)
            && FMath::IsNearlyEqual(ComputeArmcoYieldAllowedOffsetM(30.0), 0.25, 1e-9));

        const double MuSlow = EvaluateArmcoSlideFrictionMu(2.0);
        const double MuMid = EvaluateArmcoSlideFrictionMu(18.0);
        const double MuFast = EvaluateArmcoSlideFrictionMu(45.0);
        TestTrue(TEXT("W2-S4 Armco slide friction increases smoothly with tangential scrape speed"),
            FMath::IsNearlyEqual(MuSlow, ArmcoSlideDragBaseMu, 1e-9)
            && MuMid > MuSlow + 0.03
            && MuFast > MuMid
            && MuFast <= ArmcoSlideDragBaseMu + ArmcoSlideDragMaxExtraMu + 1e-9);

        // Dual CarCar + Barrier contact preservation -> 0 dropped secondary zone damage.
        FStepContactAccumulator DualAcc;
        // Left-side car impact (Y < 0) + right-side Armco pinch (Y > 0) in same step.
        DualAcc.Record(FVector(0.6, -0.95, 0.0), 7.5, 12.0, 1300.0, ECollisionSurface::CarChassis, true);
        DualAcc.Record(FVector(0.6, +0.95, 0.0), 9.5, 16.0, 0.0, ECollisionSurface::ArmcoBarrier, true);
        FTourCollisionEvent PrimaryEv, SecondaryEv;
        const bool bHasDual = DualAcc.BuildDualCollisionEvents(FVector(-3.0, -8.0, 0.0), PrimaryEv, SecondaryEv);
        TestTrue(TEXT("W2-S4 FStepContactAccumulator preserves both CarCar and Barrier contacts"),
            bHasDual && PrimaryEv.bValid && SecondaryEv.bValid
            && PrimaryEv.Material == static_cast<uint8>(ECollisionSurface::ArmcoBarrier)
            && SecondaryEv.Material == static_cast<uint8>(ECollisionSurface::CarChassis));

        TourDamage::FState Dmg;
        Dmg.Reset(TourDamage::EDamageMode::Realistic);
        TourDamage::FConfig DmgCfg;
        TourDamage::AccumulateCollision(Dmg, PrimaryEv, DmgCfg, 1.0);
        TourDamage::AccumulateCollision(Dmg, SecondaryEv, DmgCfg, 1.0);
        Print(FString::Printf(TEXT("seam4_dual_damage FL=%.4f FR=%.4f (both non-zero)"),
            Dmg.CornerSusp[0], Dmg.CornerSusp[1]));
        TestTrue(TEXT("W2-S4 Dual CarCar + Armco pinch damages BOTH left (FL) and right (FR) corners (0 dropped secondary damage)"),
            Dmg.CornerSusp[0] > 0.005 && Dmg.CornerSusp[1] > 0.01);

        // Tiered PostImpactDamping yaw drag: light 0.6-1.5 m/s door rub is non-sticky vs 4.5 m/s shunt.
        FPostImpactDampingState LightRub, HeavyShunt;
        TestTrue(TEXT("W2-S4 Light 1.0 m/s rub triggers vertical/roll settling"),
            TriggerPostImpactDamping(LightRub, 1.0));
        TestTrue(TEXT("W2-S4 Heavy 4.5 m/s shunt triggers full damping"),
            TriggerPostImpactDamping(HeavyShunt, 4.5));
        FVector ImpLight, DelWLight, ImpHeavy, DelWHeavy;
        ComputePostImpactDampingStep(LightRub, FVector(30.0, 0.0, 1.0), FVector(1.0, 1.0, 1.5),
            FQuat::Identity, 1300.0, 1.0 / 120.0, ImpLight, DelWLight);
        ComputePostImpactDampingStep(HeavyShunt, FVector(30.0, 0.0, 1.0), FVector(1.0, 1.0, 1.5),
            FQuat::Identity, 1300.0, 1.0 / 120.0, ImpHeavy, DelWHeavy);
        const double YawRatio = FMath::Abs(DelWLight.Z) / FMath::Max(1e-9, FMath::Abs(DelWHeavy.Z));
        Print(FString::Printf(TEXT("seam4_rub_destick lightYawDelta=%.5f heavyYawDelta=%.5f ratio=%.4f"),
            FMath::Abs(DelWLight.Z), FMath::Abs(DelWHeavy.Z), YawRatio));
        TestTrue(TEXT("W2-S4 Light 1.0 m/s door rub applies < 5% of heavy-shunt yaw drag (non-sticky)"),
            YawRatio < 0.05 && FMath::Abs(DelWLight.X) > FMath::Abs(DelWLight.Z) * 15.0);
    }

    // -------------------------------------------------------------------------
    // Hard Gates: sizeof(FTourFfbSnapshot) == 64 & SU7 EV Hash 0xABADB4E0010E52CC
    // -------------------------------------------------------------------------
    {
        TestEqual(TEXT("W2-Gate sizeof(FTourFfbSnapshot) == 64 B"), int32(sizeof(FTourFfbSnapshot)), 64);

        // Canonical 570-frame SU7 EV deterministic FNV-1a telemetry hash lock (0 ULP).
        const auto& Su7Entry = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Su7Ultra);
        const TourUltra::FVehicleProfile Su7Prof = TourVehicleRegistry::MakeProfile(Su7Entry);
        TourUltra::FVehicleState Su7VS;
        Su7VS.ApplyProfile(Su7Prof);
        TourContact::FBody Su7B;
        Su7B.X = FVector(0.0, 0.0, 0.50);
        Su7B.V = FVector::ZeroVector;
        Su7B.W = FVector::ZeroVector;
        Su7B.R = FQuat::Identity;
        Su7B.MassKg = TourUltra::FSpec::Mass;
        Su7B.Moment = FVector(
            TourUltra::FSpec::Mass * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
            TourUltra::FSpec::Mass * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
            TourUltra::FSpec::Mass * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        Su7B.Gravity = -9.81;
        TourUltra::FBattery Pack;
        uint64 Su7Hash = 1469598103934665603ull;
        constexpr int32 TotalSu7Frames = 570;
        for (int32 K = 0; K < TotalSu7Frames; ++K)
        {
            const double T = K * Dt60;
            TourContact::FControls C;
            if (T < 4.0)      { C.Pedal = 1.0; }
            else if (T < 6.5) { C.Pedal = 0.28; C.Steer = 2.5; }
            else              { C.Brake = 1.0; }
            TourContact::FResult R;
            TourContact::Solve(Su7B, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, R, &Su7VS);
            Su7B.Advance(R.Force, R.Torque, Dt60);
            if ((K % 6) == 0 || K == TotalSu7Frames - 1)
            {
                const double Row[18] = {
                    Su7B.X.X, Su7B.X.Y, Su7B.X.Z,
                    Su7B.V.X, Su7B.V.Y, Su7B.V.Z,
                    Su7B.W.X, Su7B.W.Y, Su7B.W.Z,
                    Su7B.R.X, Su7B.R.Y, Su7B.R.Z, Su7B.R.W,
                    R.Force.X, R.Force.Y, R.Force.Z,
                    Pack.Soc,
                    R.Power.FfbNormalized
                };
                Su7Hash = TourPhysics::HashDoubles(Row, UE_ARRAY_COUNT(Row), Su7Hash);
            }
        }
        static constexpr uint64 ExpectedSu7Hash = 0xABADB4E0010E52CCull;
        TestEqual(TEXT("W2-Gate SU7 EV deterministic FNV-1a hash locked at 0xABADB4E0010E52CC (0 ULP)"),
            Su7Hash, ExpectedSu7Hash);
    }

    return !HasAnyErrors();
}

// ============================================================================
// 2. Physics 2.0 Wave 2 — Real UE Chaos Barrier Hierarchy & 12-Car Grid T1 Stress
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics20Wave2Chaos12CarGridT1Test,
    "UnrealTour.Physics.Physics20Wave2Chaos12CarGridT1",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics20Wave2Chaos12CarGridT1Test::RunTest(const FString&)
{
    using namespace TourPhysics20Wave2TestInternal;
    auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS20_W2_CHAOS12 %s"), *Line);
    };

    // -------------------------------------------------------------------------
    // Part A: Real UE Chaos Barrier Peak Deceleration Hierarchy
    //         ConcreteWall > ArmcoBarrier > TyreBarrier
    // -------------------------------------------------------------------------
    {
        FScopedChaosTrackWorld Env(TEXT("W2BarrierHierarchyWorld"), TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        if (!TestNotNull(TEXT("W2-ChaosA Silverstone world created"), Env.World) ||
            !TestNotNull(TEXT("W2-ChaosA Silverstone track created"), Env.Track))
        {
            return false;
        }

        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
        const int32 StraightK = Survey->SampleIndex(8000.0);
        const FVector TrackFwd = Survey->Along2D(StraightK).GetSafeNormal2D();
        const FVector WallOutNormal = -TrackFwd;
        const FVector WallCenter = Survey->Offset(StraightK, 0.0, 90.0);
        const FVector WallFacePoint = WallCenter + WallOutNormal * 60.0; // Box half-thickness = 60 cm

        auto RunChaosBarrierHit = [&](const TCHAR* Label, FName BarrierTag,
                                      TourCollisionModel::ECollisionSurface ExpectedSurf,
                                      double& OutPeakG, double& OutMaxPenCm, bool& OutSawEvent)
        {
            OutPeakG = 0.0;
            OutMaxPenCm = 0.0;
            OutSawEvent = false;

            const double SpeedMps = 110.0 / 3.6;
            const FVector LaunchXY = WallFacePoint - TrackFwd * 600.0;
            double GroundZCm = WallCenter.Z - 90.0;
            FHitResult GroundHit;
            if (Env.Track->TraceGround(GroundHit, FVector(LaunchXY.X, LaunchXY.Y, WallCenter.Z + 300.0), 800.0))
            {
                GroundZCm = GroundHit.ImpactPoint.Z;
            }
            const FTransform CarTx(TrackFwd.Rotation(), FVector(LaunchXY.X, LaunchXY.Y, GroundZCm + 51.0));
            // Spawn car FIRST so FTourContactSim holds a strong reference to FTourContactSimManager
            // before registering the temporary test barrier component.
            FChaosCarRig Rig;
            const bool bSpawned = Rig.Spawn(Env, ETourVehicleId::HuracanGt3, CarTx, TrackFwd * (SpeedMps * 100.0));
            TestTrue(FString::Printf(TEXT("W2-ChaosA spawned car for %s"), Label), bSpawned);

            FActorSpawnParameters WallParams;
            WallParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
            AActor* WallActor = Env.World->SpawnActor<AActor>(AActor::StaticClass(), WallCenter, TrackFwd.Rotation(), WallParams);
            UBoxComponent* WallBox = NewObject<UBoxComponent>(WallActor, Label);
            WallBox->SetMobility(EComponentMobility::Static);
            WallBox->InitBoxExtent(FVector(60.0f, 1200.0f, 150.0f));
            WallBox->SetCollisionProfileName(TEXT("BlockAll"));
            WallBox->SetGenerateOverlapEvents(false);
            WallBox->ComponentTags.Add(TourTrackCollision::TagBarrier);
            if (BarrierTag != TourTrackCollision::TagBarrier)
            {
                WallBox->ComponentTags.Add(BarrierTag);
            }
            WallActor->SetRootComponent(WallBox);
            WallBox->SetWorldLocationAndRotation(WallCenter, TrackFwd.Rotation());
            WallBox->RegisterComponent();
            FTourContactSim::RegisterTestBarrierComponentForTest(Env.World, WallBox);

            if (bSpawned)
            {
                constexpr float Dt120 = 1.f / 120.f;
                const double NoseAheadCm = TourVehicleRegistry::ByKind(ETourVehicleId::HuracanGt3).ChamferedHullSpec.FrontNoseXCm;
                TourContact::FControls Coast;
                Coast.Grip = 1.0;
                FVector PrevVelMps = TrackFwd * SpeedMps;
                int32 FirstHitStep = -1;
                for (int32 Step = 0; Step < 80; ++Step)
                {
                    Rig.BeginStep(Env, Coast);
                    Env.StepWorld(Dt120);
                    Rig.FinishStep(Dt120);

                    FVector P, V, W; FQuat R;
                    FTourContactSim::GetTestDriverMotionForTest(Rig.Driver, P, V, W, R);
                    const FVector CurVelMps = V * 0.01;
                    const double StepG = (CurVelMps - PrevVelMps).Size() / double(Dt120) / 9.81;
                    const FTourCollisionEvent& Ev = Rig.Driver->GetLastCollisionEvent();
                    if (Ev.bValid && Ev.Material == static_cast<uint8>(ExpectedSurf))
                    {
                        if (!OutSawEvent) { OutSawEvent = true; FirstHitStep = Step; }
                    }
                    if (OutSawEvent)
                    {
                        OutPeakG = FMath::Max(OutPeakG, StepG);
                    }
                    const FVector NoseWorld = P + R.RotateVector(FVector(NoseAheadCm, 0.0, 0.0));
                    const double PenCm = -((NoseWorld - WallFacePoint) | WallOutNormal);
                    OutMaxPenCm = FMath::Max(OutMaxPenCm, PenCm);
                    PrevVelMps = CurVelMps;
                    if (OutSawEvent && Step >= FirstHitStep + 24) break;
                }
            }

            Rig.Destroy();
            FTourContactSim::UnregisterTestBarrierComponentForTest(Env.World, WallBox);
            WallActor->Destroy();
        };

        double PeakGConcrete = 0.0, PenConcrete = 0.0; bool bHitConcrete = false;
        double PeakGArmco = 0.0, PenArmco = 0.0; bool bHitArmco = false;
        double PeakGTyre = 0.0, PenTyre = 0.0; bool bHitTyre = false;

        RunChaosBarrierHit(TEXT("ConcreteWall"), TourTrackCollision::TagConcreteBarrier,
            TourCollisionModel::ECollisionSurface::ConcreteWall, PeakGConcrete, PenConcrete, bHitConcrete);
        RunChaosBarrierHit(TEXT("ArmcoBarrier"), TourTrackCollision::TagBarrier,
            TourCollisionModel::ECollisionSurface::ArmcoBarrier, PeakGArmco, PenArmco, bHitArmco);
        RunChaosBarrierHit(TEXT("TyreBarrier"), TourTrackCollision::TagTyreBarrier,
            TourCollisionModel::ECollisionSurface::TyreBarrier, PeakGTyre, PenTyre, bHitTyre);

        Print(FString::Printf(TEXT("barrier_hierarchy@110kph Concrete=%.1fG(pen=%.1fcm) > Armco=%.1fG(pen=%.1fcm) > Tyre=%.1fG(pen=%.1fcm)"),
            PeakGConcrete, PenConcrete, PeakGArmco, PenArmco, PeakGTyre, PenTyre));
        TestTrue(TEXT("W2-ChaosA All 3 barrier types emitted matching surface collision events"),
            bHitConcrete && bHitArmco && bHitTyre);
        TestTrue(TEXT("W2-ChaosA Physical deceleration hierarchy ConcreteWall > ArmcoBarrier > TyreBarrier"),
            PeakGConcrete > PeakGArmco + 10.0 && PeakGArmco > PeakGTyre + 5.0);
        TestTrue(TEXT("W2-ChaosA Armco controlled yield penetration bounded without tunneling (< 55 cm)"),
            PenArmco > PenConcrete + 5.0 && PenArmco < 55.0);
    }

    // -------------------------------------------------------------------------
    // Part B: Real UE Chaos 12-Car Grid T1 Stress Test
    //         16-vertex chamfered boat hulls + real 3D Silverstone track barriers
    //         + 12-car parallel FTourContactSimManager @ 60 Hz / 960 Hz inner
    // -------------------------------------------------------------------------
    {
        FScopedChaosTrackWorld Env(TEXT("W2Chaos12CarGridT1World"), TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        if (!TestNotNull(TEXT("W2-Chaos12 Silverstone world created"), Env.World) ||
            !TestNotNull(TEXT("W2-Chaos12 Silverstone track created"), Env.Track))
        {
            return false;
        }

        constexpr int32 NumCars = 12;
        constexpr float Dt60 = 1.f / 60.f;
        constexpr int32 TotalFrames = 90; // 1.5 s = 17,280 car-substeps

        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
        // Place 12 cars in a tight 2x6 FIA grid pack approaching Abbey T1 (~220 m station -> Abbey bend ~280 m)
        // with staggered closing speeds and slight lateral converge so real Car-Car door rubs,
        // pack shunts, and 3D barrier contacts all occur inside live Chaos.
        TArray<TUniquePtr<FChaosCarRig>> Cars;
        Cars.Reserve(NumCars);
        const double BaseStationCm = 20500.0;
        const double RowSpacingCm = 680.0; // tight 6.8 m row spacing (only ~2 m bumper-to-bumper)
        const double BaseSpeedMps = 40.0;  // 144 km/h approaching Abbey T1

        for (int32 I = 0; I < NumCars; ++I)
        {
            const int32 Row = I / 2;
            const int32 Col = I % 2;
            const double StationCm = BaseStationCm - double(Row) * RowSpacingCm;
            const double AcrossCm = (Col == 0) ? -190.0 : +190.0; // tight 3.8 m center-to-center (1.75 m door gap)
            const int32 K = Survey->SampleIndex(StationCm);
            const FVector Fwd = Survey->Along2D(K).GetSafeNormal2D();
            const FVector Right = Survey->Right(K).GetSafeNormal2D();
            const FVector BasePos = Survey->Offset(K, AcrossCm, 51.0);
            double GroundZCm = BasePos.Z - 51.0;
            FHitResult Hit;
            if (Env.Track->TraceGround(Hit, BasePos + FVector(0.0, 0.0, 250.0), 600.0))
            {
                GroundZCm = Hit.ImpactPoint.Z;
            }
            const FTransform SlotTx(Fwd.Rotation(), FVector(BasePos.X, BasePos.Y, GroundZCm + 51.0));
            // Rear rows carry slightly higher entry speed and slight lateral squeeze to trigger genuine T1 pack contact.
            const double CarSpeedMps = BaseSpeedMps + double(Row) * 1.4;
            const double LatSqueezeMps = (Col == 0) ? +0.85 : -0.85;
            const FVector InitVelCm = (Fwd * CarSpeedMps + Right * LatSqueezeMps) * 100.0;

            TUniquePtr<FChaosCarRig> Rig = MakeUnique<FChaosCarRig>();
            const ETourVehicleId VehId = AllGt3Ids[I % 5];
            TestTrue(FString::Printf(TEXT("W2-Chaos12 spawned car %d (%s)"), I, TourVehicleRegistry::ByKind(VehId).Id),
                Rig->Spawn(Env, VehId, SlotTx, InitVelCm));
            if (Rig->Driver)
            {
                // Verify each car owns its real 16-vertex chamfered boat hull collider.
                const UProceduralMeshComponent* Hull = Rig->Driver->GetChassisCollider();
                TestNotNull(FString::Printf(TEXT("W2-Chaos12 car %d owns chamfered boat hull"), I), Hull);
                Rig->Driver->TireState.DamageState.SetMode(I == 0 ? TourDamage::EDamageMode::Realistic : TourDamage::EDamageMode::Light);
            }
            Cars.Add(MoveTemp(Rig));
        }

        int32 NanCount = 0;
        int32 TunnelCount = 0;
        int32 LaunchCount = 0;
        int32 LedgerChecks = 0;
        int32 LedgerFailures = 0;
        int32 CollisionEvents = 0;
        double MaxZLiftM = 0.0;
        double MaxRollDeg = 0.0;
        double MaxPitchDeg = 0.0;
        double SumBatchWallMs = 0.0;
        double PeakBatchWallMs = 0.0;
        int32 BatchSamples = 0;

        for (int32 Frame = 0; Frame < TotalFrames; ++Frame)
        {
            for (int32 I = 0; I < NumCars; ++I)
            {
                TourContact::FControls C;
                C.Grip = 1.0;
                // Braking & turning right into Abbey T1; outer cars squeeze slightly toward inner pack.
                if (Frame < 25)
                {
                    C.Pedal = (I >= 2) ? 0.45f : 0.0f;
                    C.Brake = (I < 2) ? 0.40f : 0.10f;
                    C.Steer = (I % 2 == 0) ? 1.8f : -1.2f;
                }
                else
                {
                    C.Pedal = 0.15f;
                    C.Brake = 0.45f;
                    C.Steer = 2.6f; // right-hand Abbey turn-in
                }
                Cars[I]->BeginStep(Env, C);
            }

            Env.StepWorld(Dt60);

            for (int32 I = 0; I < NumCars; ++I)
            {
                Cars[I]->FinishStep(Dt60);
                if (!Cars[I]->Driver || !Cars[I]->Sim) continue;

                ++LedgerChecks;
                if (!Cars[I]->Sim->Ledger.Validate())
                {
                    ++LedgerFailures;
                }

                FVector P, V, W; FQuat R;
                FTourContactSim::GetTestDriverMotionForTest(Cars[I]->Driver, P, V, W, R);
                if (!FMath::IsFinite(P.X) || !FMath::IsFinite(P.Y) || !FMath::IsFinite(P.Z) ||
                    !FMath::IsFinite(V.X) || !FMath::IsFinite(V.Y) || !FMath::IsFinite(V.Z) ||
                    !FMath::IsFinite(W.X) || !FMath::IsFinite(W.Y) || !FMath::IsFinite(W.Z) ||
                    !FMath::IsFinite(R.X) || !FMath::IsFinite(R.Y) || !FMath::IsFinite(R.Z) || !FMath::IsFinite(R.W))
                {
                    ++NanCount;
                    continue;
                }

                FHitResult GroundHit;
                double LocalRoadZCm = P.Z - 50.0;
                if (Env.Track->TraceGround(GroundHit, FVector(P.X, P.Y, P.Z + 300.0), 1000.0))
                {
                    LocalRoadZCm = GroundHit.ImpactPoint.Z;
                }
                const double ZLiftM = ((P.Z - 50.0) - LocalRoadZCm) * 0.01;
                MaxZLiftM = FMath::Max(MaxZLiftM, ZLiftM);
                if (ZLiftM < -0.50 || ZLiftM > 5.0)
                {
                    ++TunnelCount;
                }
                if (ZLiftM > 0.65)
                {
                    ++LaunchCount;
                }
                const FRotator Euler = R.Rotator();
                MaxRollDeg = FMath::Max(MaxRollDeg, FMath::Abs(Euler.Roll));
                MaxPitchDeg = FMath::Max(MaxPitchDeg, FMath::Abs(Euler.Pitch));
                if (FMath::Abs(Euler.Roll) > 65.0 || FMath::Abs(Euler.Pitch) > 45.0)
                {
                    ++LaunchCount;
                }

                if (Cars[I]->Driver->GetLastCollisionEvent().bValid)
                {
                    ++CollisionEvents;
                }
            }

            // Record parallel 12-car batch wall time after 10 warmup frames.
            if (Frame >= 10 && Cars[0]->Sim && Cars[0]->Sim->BatchCarsLast == NumCars)
            {
                const double WallMs = Cars[0]->Sim->BatchWallMsLast;
                SumBatchWallMs += WallMs;
                PeakBatchWallMs = FMath::Max(PeakBatchWallMs, WallMs);
                ++BatchSamples;
            }
        }

        const double AvgBatchWallMs = (BatchSamples > 0) ? (SumBatchWallMs / BatchSamples) : 0.0;
        Print(FString::Printf(
            TEXT("chaos12_grid_t1 cars=%d frames=%d collisions=%d nan=%d tunnel=%d launch=%d ledger=%d/%d maxZLift=%.3fm maxRoll=%.1fdeg maxPitch=%.1fdeg batchAvg=%.3fms batchPeak=%.3fms"),
            NumCars, TotalFrames, CollisionEvents, NanCount, TunnelCount, LaunchCount,
            LedgerChecks - LedgerFailures, LedgerChecks, MaxZLiftM, MaxRollDeg, MaxPitchDeg,
            AvgBatchWallMs, PeakBatchWallMs));

        TestEqual(TEXT("W2-Chaos12 0 NaN/Inf across all 12 cars"), NanCount, 0);
        TestEqual(TEXT("W2-Chaos12 0 tunneling across all 12 cars"), TunnelCount, 0);
        TestEqual(TEXT("W2-Chaos12 0 launches/rollovers across all 12 cars"), LaunchCount, 0);
        TestEqual(TEXT("W2-Chaos12 0 FForceLedger failures across all 12 cars"), LedgerFailures, 0);
        TestTrue(TEXT("W2-Chaos12 genuine multi-car/barrier contacts occurred"), CollisionEvents > 0);
        TestTrue(FString::Printf(TEXT("W2-Chaos12 parallel 12-car batch wall time < 2.5 ms/frame (got %.3f ms)"), AvgBatchWallMs),
            BatchSamples > 0 && AvgBatchWallMs < 2.5);

        for (auto& Rig : Cars) { Rig->Destroy(); }
    }

    return !HasAnyErrors();
}
#endif
