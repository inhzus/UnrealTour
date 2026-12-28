#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourContact.h"
#include "TourSuspensionGeometry.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 428 — Physics 1.0 Pillar B (physics-2): Deterministic unit tests for
// independent Front/Rear progressive dampers, exact zero-sum kinematic roll-center
// lateral load transfer + FForceLedger 10/10 closure, true 58 mm FIA rake aero
// pitch balance migration & Eau Rouge non-stall, rake-induced drag Cd(hF, hR),
// yaw-rate damping tuning, table-driven POD registries, and SU7 Ultra EV isolation.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics10ChassisAeroTests,
    "UnrealTour.Physics.Physics10ChassisAero",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics10ChassisAeroTests::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS10_PILLAR_B %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    auto FlatRoad = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };

    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};

    auto MakeGt3Body = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, TourContact::NominalChassisOriginHeightM);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -TourContact::DefaultGravityAccelMps2;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    // =========================================================================
    // 1. Independent Front/Rear Progressive Damper Zeta Targets (All 5 FIA GT3s)
    //    Target: zeta_LS_bump in [0.65, 0.72], zeta_LS_reb in [0.85, 0.95]
    //    independently on BOTH front and rear axles; fixes Porsche 992 front
    //    rebound overdamping (1.103 -> ~0.91) & rear bump underdamping (0.564 -> ~0.69).
    // =========================================================================
    {
        static constexpr double MinBumpZeta = 0.65;
        static constexpr double MaxBumpZeta = 0.72;
        static constexpr double MinRebZeta = 0.85;
        static constexpr double MaxRebZeta = 0.95;
        static constexpr double LowVelProbeMps = 0.05;
        static constexpr double HighVelLoMps = 0.25;
        static constexpr double HighVelHiMps = 0.65;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);

            const double CornerMassF = Prof.MassKg * Prof.StaticFrontShare * 0.5;
            const double CornerMassR = Prof.MassKg * (1.0 - Prof.StaticFrontShare) * 0.5;
            const double CCritF = 2.0 * FMath::Sqrt(Spec.FrontWheelRateNPerM * CornerMassF);
            const double CCritR = 2.0 * FMath::Sqrt(Spec.RearWheelRateNPerM * CornerMassR);

            const double CBumpF = TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, +LowVelProbeMps, true).Damper / LowVelProbeMps;
            const double CRebF  = -TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, -LowVelProbeMps, true).Damper / LowVelProbeMps;
            const double CBumpR = TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, +LowVelProbeMps, false).Damper / LowVelProbeMps;
            const double CRebR  = -TourVehicle::CornerLoadSpec(Spec, 5000.0, 0.0, -LowVelProbeMps, false).Damper / LowVelProbeMps;

            const double ZetaBumpF = CBumpF / CCritF;
            const double ZetaRebF  = CRebF  / CCritF;
            const double ZetaBumpR = CBumpR / CCritR;
            const double ZetaRebR  = CRebR  / CCritR;

            // Verify high-speed digressive blow-off on both front and rear axles.
            const double HsBumpSlopeF = (TourVehicle::DamperForceSpec(Spec, HighVelHiMps, true) -
                TourVehicle::DamperForceSpec(Spec, HighVelLoMps, true)) / (HighVelHiMps - HighVelLoMps);
            const double HsBumpSlopeR = (TourVehicle::DamperForceSpec(Spec, HighVelHiMps, false) -
                TourVehicle::DamperForceSpec(Spec, HighVelLoMps, false)) / (HighVelHiMps - HighVelLoMps);
            const double HsRebSlopeF = (FMath::Abs(TourVehicle::DamperForceSpec(Spec, -HighVelHiMps, true)) -
                FMath::Abs(TourVehicle::DamperForceSpec(Spec, -HighVelLoMps, true))) / (HighVelHiMps - HighVelLoMps);
            const double HsRebSlopeR = (FMath::Abs(TourVehicle::DamperForceSpec(Spec, -HighVelHiMps, false)) -
                FMath::Abs(TourVehicle::DamperForceSpec(Spec, -HighVelLoMps, false))) / (HighVelHiMps - HighVelLoMps);

            // Verify DamperTangentSpec matches analytical low/high slopes on both axles.
            const double TanLowF = TourVehicle::DamperTangentSpec(Spec, LowVelProbeMps, true);
            const double TanHighR = TourVehicle::DamperTangentSpec(Spec, -HighVelHiMps, false);

            Print(FString::Printf(
                TEXT("damper car=%s cF=%.0f/%.0f cR=%.0f/%.0f zF=%.3f/%.3f zR=%.3f/%.3f hsFracF=%.2f/%.2f hsFracR=%.2f/%.2f"),
                Entry.Id, CBumpF, CRebF, CBumpR, CRebR,
                ZetaBumpF, ZetaRebF, ZetaBumpR, ZetaRebR,
                HsBumpSlopeF / CBumpF, HsRebSlopeF / CRebF,
                HsBumpSlopeR / CBumpR, HsRebSlopeR / CRebR));

            TestTrue(FString::Printf(
                    TEXT("%s front damper zeta in FIA GT3 band: bump=%.3f [0.65..0.72], reb=%.3f [0.85..0.95]"),
                    Entry.Id, ZetaBumpF, ZetaRebF),
                ZetaBumpF >= MinBumpZeta && ZetaBumpF <= MaxBumpZeta &&
                ZetaRebF  >= MinRebZeta  && ZetaRebF  <= MaxRebZeta);

            TestTrue(FString::Printf(
                    TEXT("%s rear damper zeta in FIA GT3 band: bump=%.3f [0.65..0.72], reb=%.3f [0.85..0.95]"),
                    Entry.Id, ZetaBumpR, ZetaRebR),
                ZetaBumpR >= MinBumpZeta && ZetaBumpR <= MaxBumpZeta &&
                ZetaRebR  >= MinRebZeta  && ZetaRebR  <= MaxRebZeta);

            TestTrue(FString::Printf(TEXT("%s independent front/rear damper rates differ per axle load"), Entry.Id),
                FMath::Abs(Spec.FrontLowSpeedBumpNsPerM - Spec.RearLowSpeedBumpNsPerM) >= 300.0 &&
                FMath::Abs(Spec.FrontLowSpeedReboundNsPerM - Spec.RearLowSpeedReboundNsPerM) >= 400.0);

            TestTrue(FString::Printf(TEXT("%s digressive high-speed blow-off active & tangent matches on both axles"), Entry.Id),
                FMath::IsNearlyEqual(HsBumpSlopeF, CBumpF * Spec.FrontHighSpeedBumpFraction, 1e-6) &&
                FMath::IsNearlyEqual(HsBumpSlopeR, CBumpR * Spec.RearHighSpeedBumpFraction, 1e-6) &&
                FMath::IsNearlyEqual(HsRebSlopeF,  CRebF  * Spec.FrontHighSpeedReboundFraction, 1e-6) &&
                FMath::IsNearlyEqual(HsRebSlopeR,  CRebR  * Spec.RearHighSpeedReboundFraction, 1e-6) &&
                FMath::IsNearlyEqual(TanLowF, Spec.FrontLowSpeedBumpNsPerM, 1e-6) &&
                FMath::IsNearlyEqual(TanHighR, Spec.RearLowSpeedReboundNsPerM * Spec.RearHighSpeedReboundFraction, 1e-6));
        }

        // Table-driven suspension geometry factory parity across all 5 GT3s + SU7.
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourSuspension::FVehicleGeometry Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);
            const auto& Lut = TourContact::GetSuspensionLutForVehicle(Id);
            Print(FString::Printf(TEXT("geom_rc car=%s rcF=%.4fm rcR=%.4fm wb=%.3fm trackF=%.3fm"),
                Entry.Id, Lut.RollCenterHeightM[0], Lut.RollCenterHeightM[2], Geom.WheelbaseM, Geom.TrackFrontM));
            TestTrue(FString::Printf(TEXT("%s table-driven suspension geometry yields finite positive RC & kinematics"), Entry.Id),
                FMath::IsFinite(Lut.RollCenterHeightM[0]) && FMath::IsFinite(Lut.RollCenterHeightM[2]) &&
                Lut.RollCenterHeightM[0] > 0.01 && Lut.RollCenterHeightM[0] < 0.15 &&
                Lut.RollCenterHeightM[2] > 0.005 && Lut.RollCenterHeightM[2] < 0.15 &&
                Geom.WheelbaseM > 2.4 && Geom.TrackFrontM > 1.5);
        }
    }

    // =========================================================================
    // 2. Exact Zero-Sum Kinematic Roll-Center Lateral Load Transfer &
    //    FForceLedger::Validate() 10/10 Closure
    // =========================================================================
    {
        // --- 2A: Pure formula & zero-sum conservation unit checks ---
        double L = 4000.0, R = 4000.0;
        const double FyRightTurnN = 9000.0; // +Y right turn loads outer left (+), unloads inner right (-)
        const double RcHeightM = 0.060;
        const double TrackM = 1.60;
        const double ExpectedDfz = (FyRightTurnN * RcHeightM) / TrackM; // 337.5 N
        const double Applied = TourContact::ApplyRollCenterLoadTransfer(FyRightTurnN, RcHeightM, TrackM, 0.42, 20000.0, L, R);

        TestEqual(TEXT("RC lateral load transfer equals exact (Fy_axle * h_RC) / T"), Applied, ExpectedDfz, 1e-9);
        TestEqual(TEXT("Right turn loads outer left wheel by +dFz_RC"), L, 4000.0 + ExpectedDfz, 1e-9);
        TestEqual(TEXT("Right turn unloads inner right wheel by -dFz_RC"), R, 4000.0 - ExpectedDfz, 1e-9);
        TestEqual(TEXT("RC transfer preserves exact zero-sum axle normal load"), L + R, 8000.0, 1e-9);

        // Mirror symmetry for left turn (-Fy).
        double LL = 4000.0, RL = 4000.0;
        const double AppliedLeft = TourContact::ApplyRollCenterLoadTransfer(-FyRightTurnN, RcHeightM, TrackM, 0.42, 20000.0, LL, RL);
        TestEqual(TEXT("Left turn RC load transfer mirrors right turn exactly"), AppliedLeft, -Applied, 1e-9);
        TestEqual(TEXT("Left turn loads outer right wheel symmetrically"), RL, L, 1e-9);
        TestEqual(TEXT("Left turn preserves exact zero-sum axle normal load"), LL + RL, 8000.0, 1e-9);

        // Extreme saturation: both unilateral 0 N inner floor & MaxLoadN outer ceiling remain strictly zero-sum.
        double LowL = 1000.0, LowR = 150.0;
        TourContact::ApplyRollCenterLoadTransfer(25000.0, 0.08, 1.60, 0.42, 20000.0, LowL, LowR);
        TestEqual(TEXT("RC transfer stays exact zero-sum when inner wheel hits 0 N floor"), LowL + LowR, 1150.0, 1e-9);
        TestTrue(TEXT("Inner wheel never goes negative under RC transfer"), LowR >= 0.0 && LowL <= 20000.0);

        double HiL = 19900.0, HiR = 4000.0;
        TourContact::ApplyRollCenterLoadTransfer(25000.0, 0.08, 1.60, 0.42, 20000.0, HiL, HiR);
        TestEqual(TEXT("RC transfer stays exact zero-sum when outer wheel hits MaxLoadN ceiling"), HiL + HiR, 23900.0, 1e-9);
        TestTrue(TEXT("Outer wheel stays <= MaxLoadN under RC ceiling clamp"), HiL <= 20000.0 + 1e-9 && HiR >= 0.0);

        // Non-finite / degenerate track safety.
        double SafeL = 3500.0, SafeR = 3500.0;
        const double BadApp = TourContact::ApplyRollCenterLoadTransfer(std::numeric_limits<double>::quiet_NaN(), 0.05, 1.60, 0.42, 20000.0, SafeL, SafeR);
        TestEqual(TEXT("Non-finite Fy returns exact 0 N RC transfer"), BadApp, 0.0, 1e-12);
        TestEqual(TEXT("Non-finite Fy leaves corner loads untouched"), SafeL + SafeR, 7000.0, 1e-12);

        // --- 2B: Closed-loop 960 Hz cornering + FForceLedger::Validate() 10/10 closure ---
        constexpr double Dt60 = 1.0 / 60.0;
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.Gear = 3;
            VS.PendingGear = 3;
            VS.ClutchEngagement = 1.0;
            VS.EngineRpm = 6200.0;
            TourContact::FBody B = MakeGt3Body(Entry, Prof, 45.0);
            FBattery Pack;

            int32 LedgerPassed = 0;
            for (int32 K = 0; K < 10; ++K)
            {
                TourContact::FControls C;
                C.Pedal = (K < 6) ? 0.55 : 0.0;
                C.Brake = (K >= 6) ? 0.50 : 0.0;
                C.Steer = (K % 2 == 0) ? 3.5 : -3.5;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                if (Res.Ledger.Validate())
                {
                    ++LedgerPassed;
                }
            }
            TestEqual(FString::Printf(TEXT("%s closed-loop RC transfer achieves 10/10 FForceLedger::Validate() closure"), Entry.Id),
                LedgerPassed, 10);
        }
    }

    // =========================================================================
    // 3. True 58 mm FIA Rake Aero: Static Coordinates, +2.2..3.0%/deg Braking
    //    Pitch Shift, Rake-Induced Drag Cd(hF, hR), Gentle 14-22 mm Stall
    //    Transition, Eau Rouge 3.1 G Non-Stall & Yaw-Rate Damping Tuning
    // =========================================================================
    {
        TestTrue(TEXT("Gt3YawRateDampingCoeff tuned cleanly into [2.60, 2.80]"),
            TourAero::Gt3YawRateDampingCoeff >= 2.60 && TourAero::Gt3YawRateDampingCoeff <= 2.80);

        const double V250 = 250.0 / 3.6;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourAero::FAeroMap Map = TourAero::FAeroMap::ForVehicle(Prof);

            double StaticF = 0.0, StaticR = 0.0;
            TourAero::GetStaticRideHeightsM(Id, StaticF, StaticR);

            // 3A: True FIA static 58 mm front splitter + 72-76 mm rear diffuser rake coordinates.
            TestTrue(FString::Printf(TEXT("%s static FIA aero heights: F=%.1fmm (58mm), R=%.1fmm (72-76mm), positive rake"),
                    Entry.Id, StaticF * 1000.0, StaticR * 1000.0),
                FMath::IsNearlyEqual(Map.RideHeightRefFrontM, 0.058, 1e-9) &&
                Map.RideHeightRefRearM >= 0.072 - 1e-9 && Map.RideHeightRefRearM <= 0.076 + 1e-9 &&
                Map.RideHeightRefRearM > Map.RideHeightRefFrontM &&
                FMath::IsNearlyEqual(StaticF, Map.RideHeightRefFrontM, 1e-12) &&
                FMath::IsNearlyEqual(StaticR, Map.RideHeightRefRearM, 1e-12));

            // 3B: Coupled 1-deg nose-down braking pitch + dynamic rake balance shift in [+2.2%, +3.0%].
            const TourAero::FAeroState LevelSt = TourAero::LevelState(V250, Map);
            const TourAero::FAeroOutput LevelOut = TourAero::Evaluate(LevelSt, Map);

            const double OneDegRad = FMath::DegreesToRadians(1.0);
            const double HalfWbDropM = 0.5 * Map.WheelbaseM * FMath::Sin(OneDegRad);
            TourAero::FAeroState BrakePitch1Deg = LevelSt;
            BrakePitch1Deg.PitchRad = -OneDegRad;
            BrakePitch1Deg.RideHeightFrontM = Map.RideHeightRefFrontM - HalfWbDropM;
            BrakePitch1Deg.RideHeightRearM  = Map.RideHeightRefRearM  + HalfWbDropM;
            const TourAero::FAeroOutput Brake1Out = TourAero::Evaluate(BrakePitch1Deg, Map);

            const double BalanceShiftPct = (Brake1Out.FrontBalanceEff - LevelOut.FrontBalanceEff) * 100.0;
            const double FrontDownGainPct = (Brake1Out.FrontDownN / FMath::Max(1.0, LevelOut.FrontDownN) - 1.0) * 100.0;

            // 3C: Rake-induced drag Cd(hF, hR): 0 at static ref, positive with higher rake, negative with squat.
            TourAero::FAeroState SquatSt = LevelSt;
            SquatSt.RideHeightRearM = Map.RideHeightRefRearM - 0.015; // high-speed rear squat reduces rake
            const TourAero::FAeroOutput SquatOut = TourAero::Evaluate(SquatSt, Map);

            // 3D: Gentle 14-22 mm C^1 stall transition: smooth non-cliff slope across 26 -> 12 mm.
            double PrevDown = TourAero::Evaluate(LevelSt, Map).DownforceN;
            double Max1MmDropPct = 0.0;
            for (int32 Mm = 57; Mm >= 12; --Mm)
            {
                TourAero::FAeroState Sweep = LevelSt;
                Sweep.RideHeightFrontM = Mm * 0.001;
                const TourAero::FAeroOutput O = TourAero::Evaluate(Sweep, Map);
                if (PrevDown > 1.0 && O.DownforceN < PrevDown)
                {
                    Max1MmDropPct = FMath::Max(Max1MmDropPct, 100.0 * (PrevDown - O.DownforceN) / PrevDown);
                }
                PrevDown = O.DownforceN;
            }
            bool bStallAt24 = false, bStallAt18 = false;
            const double F24 = TourAero::RideHeightFactor(0.024, Map.RideHeightRefFrontM, Map, true, &bStallAt24);
            const double F18 = TourAero::RideHeightFactor(0.018, Map.RideHeightRefFrontM, Map, true, &bStallAt18);
            const double F14 = TourAero::RideHeightFactor(0.014, Map.RideHeightRefFrontM, Map, true);

            Print(FString::Printf(
                TEXT("aero car=%s ref=%.0f/%.0fmm pitch1degBal=%+.2f%% frontDown=%+.2f%% rakeDrag=%+.1fN max1mmDrop=%.2f%% stallF(24/18/14)=%.3f/%.3f/%.3f"),
                Entry.Id, StaticF * 1000.0, StaticR * 1000.0,
                BalanceShiftPct, FrontDownGainPct, Brake1Out.RakeDragN, Max1MmDropPct, F24, F18, F14));

            TestTrue(FString::Printf(
                    TEXT("%s 1-deg braking pitch shifts front aero balance by +%.2f%% in [+2.2%%, +3.0%%]"),
                    Entry.Id, BalanceShiftPct),
                BalanceShiftPct >= 2.2 && BalanceShiftPct <= 3.0 && FrontDownGainPct > 3.5);

            TestTrue(FString::Printf(TEXT("%s rake-induced drag Cd(hF,hR) active: level=0, highRake=+%.1fN > 0"), Entry.Id, Brake1Out.RakeDragN),
                FMath::IsNearlyZero(LevelOut.RakeDragN, 1e-9) &&
                Brake1Out.RakeDragN > 10.0 &&
                Brake1Out.CdAEffective > LevelOut.CdAEffective &&
                SquatOut.RakeDragN < Brake1Out.RakeDragN);

            TestTrue(FString::Printf(TEXT("%s gentle 14-22 mm stall transition: no stall at 24 mm, smooth drop %.2f%% < 10%%"), Entry.Id, Max1MmDropPct),
                !bStallAt24 && bStallAt18 &&
                F24 > F18 && F18 > F14 &&
                FMath::IsNearlyEqual(F14, TourAero::FiaStallDownforceFactor, 1e-9) &&
                Max1MmDropPct < 10.0);

            // 3E: Live closed-loop TourContact::Solve feeds true FIA ~58/72-76 mm ride heights & Eau Rouge 3.1 G non-stall.
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bAeroGT = true;
            VS.Gear = 5; VS.PendingGear = 5; VS.ClutchEngagement = 1.0; VS.EngineRpm = 7200.0;
            TourContact::FBody B = MakeGt3Body(Entry, Prof, V250);
            FBattery Pack;

            // 1 static settle step -> ride height sits near 58 mm front / 72-76 mm rear (NOT legacy 100 mm!).
            {
                TourContact::FBody StaticBody = MakeGt3Body(Entry, Prof, 0.0);
                FVehicleState StaticVS;
                StaticVS.ApplyProfile(Prof);
                StaticVS.bAeroGT = true;
                FBattery StaticPack;
                TourContact::FControls ZeroC;
                TourContact::FResult StaticRes;
                TourContact::Solve(StaticBody, ZeroC, StaticPack, 1.0 / 60.0, 16, FlatRoad, NoOpObserve, StaticRes, &StaticVS);
                TestTrue(FString::Printf(
                        TEXT("%s TourContact feeds true FIA static aero heights (F=%.1fmm, R=%.1fmm, not 100mm)"),
                        Entry.Id, StaticVS.AeroRideHeightFrontM * 1000.0, StaticVS.AeroRideHeightRearM * 1000.0),
                    FMath::Abs(StaticVS.AeroRideHeightFrontM - 0.058) < 0.004 &&
                    FMath::Abs(StaticVS.AeroRideHeightRearM - StaticR) < 0.004 &&
                    StaticVS.AeroRideHeightRearM > StaticVS.AeroRideHeightFrontM + 0.010);
            }

            // 3.1 G Eau Rouge valley compression at 250 km/h: Cp - CG >= +0.02 m, zero cliff stall (< 10% drop).
            double MinCompCpM = 1.e9;
            double MaxCompDropPct = 0.0;
            double PrevClA = -1.0;
            for (int32 K = 0; K < 60; ++K)
            {
                const double T = K / 60.0;
                const double GLoad = (T < 0.35) ? 1.0 : FMath::Lerp(1.0, 3.1, FMath::Clamp((T - 0.35) / 0.15, 0.0, 1.0));
                B.Gravity = -9.81 * GLoad;
                TourContact::FControls C;
                C.Pedal = FMath::Clamp(0.55 + (V250 - B.V.Size2D()) * 0.15, 0.0, 1.0);
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, 1.0 / 60.0, 16, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, 1.0 / 60.0);

                if (T >= 0.35)
                {
                    const double VNow = B.V.Size();
                    TourAero::FAeroState LiveSt = TourAero::LevelState(VNow, Map);
                    LiveSt.RideHeightFrontM = VS.AeroRideHeightFrontM;
                    LiveSt.RideHeightRearM = VS.AeroRideHeightRearM;
                    LiveSt.PitchRad = VS.AeroPitchRad;
                    const TourAero::FAeroOutput LiveOut = TourAero::Evaluate(LiveSt, Map);
                    MinCompCpM = FMath::Min(MinCompCpM, LiveOut.CpBehindCgM);
                    const double Q = 0.5 * Map.AirDensity * VNow * VNow;
                    const double ClA = (Q > 1.0) ? (LiveOut.DownforceN / Q) : 0.0;
                    if (PrevClA > 0.1 && ClA < PrevClA)
                    {
                        MaxCompDropPct = FMath::Max(MaxCompDropPct, 100.0 * (PrevClA - ClA) / PrevClA);
                    }
                    PrevClA = ClA;
                }
            }
            TestTrue(FString::Printf(
                    TEXT("%s Eau Rouge 3.1 G compression non-stall: minCp=%.4fm >= +0.02m, maxDrop=%.2f%% < 10%%"),
                    Entry.Id, MinCompCpM, MaxCompDropPct),
                MinCompCpM >= 0.02 && MaxCompDropPct < 10.0);
        }
    }

    // =========================================================================
    // 4. Xiaomi SU7 Ultra EV Isolation Guard
    // =========================================================================
    {
        const TourVehicle::FSuspensionSpec Su7Susp = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::Su7Ultra);
        const TourAero::FAeroMap Su7Aero = TourAero::FAeroMap::GTRoadCar();
        const TourAero::FAeroMap ProdAero = TourAero::FAeroMap::Production();
        double Su7F = 0.0, Su7R = 0.0;
        TourAero::GetStaticRideHeightsM(ETourVehicleId::Su7Ultra, Su7F, Su7R);

        TestTrue(TEXT("SU7 Ultra EV keeps legacy suspension & road-car aero untouched"),
            !Su7Susp.bUseSpec &&
            FMath::IsNearlyEqual(Su7F, 0.10, 1e-12) &&
            FMath::IsNearlyEqual(Su7R, 0.10, 1e-12) &&
            Su7Aero.GroundEffectRefSpanM == 0.0 &&
            Su7Aero.StallTransitionHighM == 0.0 &&
            Su7Aero.RakeDragCoeffPerRad == 0.0 &&
            Su7Aero.HeaveDragCoeffPerM == 0.0 &&
            ProdAero.GroundEffectRefSpanM == 0.0 &&
            ProdAero.RakeDragCoeffPerRad == 0.0);
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
