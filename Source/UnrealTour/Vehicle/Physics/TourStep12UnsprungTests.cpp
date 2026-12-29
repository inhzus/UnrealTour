#include "TourContact.h"
#include "TourAero.h"
#include "TourVehicle.h"
#include "TourSuspensionGeometry.h"
#include "TourPhysicsCore.h"
#include "TourRoadRoughness.h"
#include "TourHaptics.h"
#include "../../Input/TourFfbChannel.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Step 12 Part 2 deterministic acceptance suite:
//   - Named SI unsprung constants & 10-15 Hz wheel-hop natural frequency
//   - Compliant vertical tire absorption on 49.5 mm 3D FIA kerb strike + 0 lift/bottoming
//   - Zero stationary 0 km/h bounce at Z=0.0 m & elevated Z=+7.30 m (Silverstone)
//   - AngularDamping == 0.0 (free-space spin conservation + natural GT3 yaw/roll settle)
//   - Exact 30 / 60 / 120 / 240 Hz multi-rate determinism & ForceLedger closure
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStep12UnsprungAndDampingTest,
    "UnrealTour.Drive.Step12UnsprungAndDamping",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStep12UnsprungAndDampingTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEP12 %s"), *Text);
    };

    const auto Gt3Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));

    auto MakeGt3Body = [&](double SpeedMps, double GroundZ = 0.0)
    {
        TourContact::FBody B;
        B.X = FVector(0., 0., GroundZ + 0.50);
        B.V = FVector(SpeedMps, 0., 0.);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.Moment = FVector(472.3, 2331.3, 2725.7);
        B.Gravity = -9.81;
        B.MassKg = Gt3Prof.MassKg;
        return B;
    };

    // -------------------------------------------------------------------------
    // 1. Named Constants & 10-15 Hz Wheel-Hop Natural Frequency (Analytical + Ringdown)
    // -------------------------------------------------------------------------
    {
        using namespace TourVehicle::Unsprung;
        TestTrue(TEXT("Named unsprung constants match Step 12 SI provenance spec"),
            FMath::IsNearlyEqual(MassKg, 45.0, 1e-9) &&
            FMath::IsNearlyEqual(TireRateNPerM, 220000.0, 1e-9) &&
            TireDampNsPerM >= 500.0 && TireDampNsPerM <= 800.0 &&
            FMath::IsNearlyEqual(StopRateMultiplier, 8.0, 1e-9) &&
            FMath::IsNearlyEqual(HubOverTravelMarginM, 0.02, 1e-9) &&
            FMath::IsNearlyEqual(MinStopBaseRateNPerM, 1000.0, 1e-9) &&
            FMath::IsNearlyEqual(TeleportResetThresholdM, 0.50, 1e-9) &&
            FMath::IsNearlyEqual(MinSlopeNormalZ, 0.20, 1e-9) &&
            FMath::IsNearlyEqual(TourVehicle::Gt3Susp::StaticRearToeInDeg, 0.25, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::DefaultAngularDampingPerS, 0.0, 1e-12) &&
            TourAero::Gt3YawRateDampingCoeff >= 0.5 && TourAero::Gt3YawRateDampingCoeff <= 4.0 &&
            FMath::IsNearlyEqual(TourAero::Gt3YawDampRefSpeedMps, 50.0, 1e-9) &&
            FMath::IsNearlyEqual(TourAero::MaxAeroYawRateRadS, 8.0, 1e-9));

        const double FHopTireOnly = FMath::Sqrt(TireRateNPerM / MassKg) / UE_DOUBLE_TWO_PI;
        const double FHopGt3Front = FMath::Sqrt((TireRateNPerM + TourVehicle::Gt3Susp::FrontWheelRateNPerM) / MassKg) / UE_DOUBLE_TWO_PI;
        const double FHopGt3Rear = FMath::Sqrt((TireRateNPerM + TourVehicle::Gt3Susp::RearWheelRateNPerM) / MassKg) / UE_DOUBLE_TWO_PI;
        const double FHopSu7 = FMath::Sqrt((TireRateNPerM + TourVehicle::WheelRateBase * TourVehicle::MassScale) / MassKg) / UE_DOUBLE_TWO_PI;
        Print(FString::Printf(TEXT("wheel_hop_analytical tireOnly=%.2fHz gt3F=%.2fHz gt3R=%.2fHz su7=%.2fHz"),
            FHopTireOnly, FHopGt3Front, FHopGt3Rear, FHopSu7));
        TestTrue(TEXT("Analytical wheel-hop natural frequency sits in 10-15 Hz for GT3 and SU7"),
            FHopTireOnly >= 10.0 && FHopTireOnly <= 15.0 &&
            FHopGt3Front >= 10.0 && FHopGt3Front <= 15.0 &&
            FHopGt3Rear >= 10.0 && FHopGt3Rear <= 15.0 &&
            FHopSu7 >= 10.0 && FHopSu7 <= 15.0);

        // Verify physical aerodynamic yaw-rate damping vanishes at V=0 and opposes rotation at speed.
        const auto Gt3AeroMap = TourAero::FAeroMap::GT3Race();
        TourAero::FAeroState AeroStill; AeroStill.SpeedMps = 0.0; AeroStill.YawRateRadS = 1.0;
        TourAero::FAeroState AeroFast; AeroFast.SpeedMps = 60.0; AeroFast.YawRateRadS = 0.5;
        const auto OutStill = TourAero::Evaluate(AeroStill, Gt3AeroMap);
        const auto OutFast = TourAero::Evaluate(AeroFast, Gt3AeroMap);
        TestTrue(TEXT("Aero yaw-rate damping vanishes at V=0 and opposes yaw rate at speed"),
            FMath::Abs(OutStill.YawMomentNm) < 1e-9 && OutFast.YawMomentNm < -100.0);

        // Measure actual damped ringdown frequency of StepUnsprungCoupled (light
        // damper so 4+ half-cycles are cleanly resolved at 960 Hz).
        double HubZ = 0.025; // +25 mm initial hub displacement
        double HubVz = 0.0;
        const double StaticLoad = 2700.0;
        const double WheelK = TourVehicle::Gt3Susp::FrontWheelRateNPerM;
        const double LightC = 120.0;
        const double H = 1.0 / 960.0;
        TArray<double> CrossTimes;
        double PrevZ = HubZ;
        for (int32 K = 1; K <= 960; ++K)
        {
            const double SuspForce = StaticLoad + WheelK * HubZ + LightC * HubVz;
            TourSuspension::StepUnsprungCoupled(HubZ, HubVz, true, 0.0, 0.0, 0.0, 0.0,
                StaticLoad, SuspForce, WheelK, LightC,
                MassKg, TireRateNPerM, 120.0,
                TourVehicle::TravelLimit, StopRateMultiplier, HubOverTravelMarginM, H);
            if (PrevZ * HubZ <= 0.0 && PrevZ != 0.0)
            {
                const double Frac = FMath::Abs(PrevZ) / FMath::Max(1e-12, FMath::Abs(PrevZ - HubZ));
                CrossTimes.Add((double(K - 1) + Frac) * H);
            }
            PrevZ = HubZ;
        }
        double MeasuredHz = 0.0;
        if (CrossTimes.Num() >= 4)
        {
            const double AvgHalfPeriod = (CrossTimes[3] - CrossTimes[0]) / 3.0;
            MeasuredHz = 0.5 / FMath::Max(1e-6, AvgHalfPeriod);
        }
        Print(FString::Printf(TEXT("wheel_hop_ringdown measured=%.2fHz expected=%.2fHz crossings=%d"),
            MeasuredHz, FHopGt3Front, CrossTimes.Num()));
        TestTrue(TEXT("Measured StepUnsprungCoupled ringdown frequency matches 10-15 Hz analytical mode"),
            MeasuredHz >= 10.0 && MeasuredHz <= 15.0 && FMath::Abs(MeasuredHz - FHopGt3Front) < 0.6);
    }

    // -------------------------------------------------------------------------
    // 2. 49.5 mm 3D FIA Kerb Compliance vs Rigid Strut, Zero Lift & Ledger Closure
    // -------------------------------------------------------------------------
    {
        // Verify on a 49.5 mm corrugated FIA kerb at 220 km/h: positive vertical
        // tire compliance (RoadZ - HubZ), 0 lift, 0 bottoming, exact ledger closure,
        // and mechanical attenuation of high-frequency 92 Hz sawtooth rib travel
        // ripple vs the rigid strut (11.13 Hz wheel-hop low-pass).
        auto RunKerbStrike = [&](bool bUnsprung, double& OutRibTravelRange, double& OutMaxTireDef,
            double& OutMinContacts, double& OutMaxTravel, double& OutFloorPeak, bool& OutLedgerValid)
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.bUnsprungDynamics = bUnsprung;
            VS.Gear = 5; VS.PendingGear = 5; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6800.0;
            TourContact::FBody B = MakeGt3Body(220.0 / 3.6); // 220 km/h
            TourUltra::FBattery Pack;
            // Raised 49.5 mm FIA kerb on left side (Y < -0.35 m, giving Huracan's real
            // 305 mm front slick full plateau clearance while staying >1.1 m clear of right wheels)
            // starting at X = 5 m, with chamfer ramp and 6.5 mm sawtooth ribs (0.6667 m pitch -> 91.7 Hz at 220 kph).
            auto KerbHeight = [](FVector P, double& Beyond)
            {
                Beyond = (P.Y < -0.35 && P.X >= 5.0 && P.X <= 30.0) ? 0.40 : -1.0;
                if (P.Y < -0.35 && P.X >= 5.0 && P.X <= 30.0)
                {
                    const double Ramp = FMath::Clamp((P.X - 5.0) / 0.30, 0.0, 1.0);
                    const double Rib = 0.00325 * FMath::Sin(UE_DOUBLE_TWO_PI * (P.X - 5.0) / 0.6667);
                    return 0.04625 * Ramp + Rib * Ramp;
                }
                return 0.0;
            };
            // Measure plateau 92 Hz sawtooth rib ripple per 0.667 m rib wavelength
            // (separating high-frequency 92 Hz rib attenuation from low-frequency 2.8 Hz
            // 2-DOF chassis roll/heave climb across X in [14..26] m).
            TArray<double> PlateauX;
            TArray<double> PlateauHubZ;
            OutMaxTireDef = 0.0;
            OutMinContacts = 4.0;
            OutMaxTravel = 0.0;
            OutFloorPeak = 0.0;
            OutLedgerValid = true;
            const double Dt = 1.0 / 120.0;
            for (int32 K = 0; K < 90; ++K) // 0.75 s (~46 m covering entry + full kerb ride + exit)
            {
                TourContact::FResult Res;
                TourContact::FControls C; C.Pedal = 0.30;
                int32 SupportedCount = 4;
                TourContact::Solve(B, C, Pack, Dt, 8, KerbHeight,
                    [&](int32, double, const TourContact::FBody&, const TourContact::FPoint* Pts, const TourContact::FResult&)
                    {
                        int32 Sup = 0;
                        for (int32 I = 0; I < 4; ++I)
                        {
                            if (Pts[I].Supported) ++Sup;
                            OutMaxTravel = FMath::Max(OutMaxTravel, FMath::Abs(Pts[I].Travel));
                            if (I == 0 && bUnsprung && Pts[I].Supported)
                            {
                                OutMaxTireDef = FMath::Max(OutMaxTireDef, Pts[I].Ground.Z - VS.UnsprungZ[0]);
                            }
                        }
                        SupportedCount = FMath::Min(SupportedCount, Sup);
                        if (B.X.X >= 14.0 && B.X.X <= 26.0)
                        {
                            PlateauX.Add(B.X.X);
                            PlateauHubZ.Add(bUnsprung ? VS.UnsprungZ[0] : Pts[0].Ground.Z);
                        }
                    }, Res, &VS);
                if (!Res.Ledger.Validate(1e-5)) OutLedgerValid = false;
                OutMinContacts = FMath::Min(OutMinContacts, double(SupportedCount));
                OutFloorPeak = FMath::Max(OutFloorPeak, FMath::Abs(Res.Ledger.Floor.Z));
                B.Advance(Res.Force, Res.Torque, Dt);
            }
            // High-pass detrend by removing the local +/-0.333 m (1 rib wavelength) moving average
            // so only the 92 Hz sawtooth rib component is compared between unsprung hub & rigid road.
            double MinHp = 1e9, MaxHp = -1e9;
            for (int32 Idx = 0; Idx < PlateauHubZ.Num(); ++Idx)
            {
                const double Xc = PlateauX[Idx];
                if (Xc < 14.5 || Xc > 25.5) continue;
                double Sum = 0.0;
                int32 Cnt = 0;
                for (int32 J = 0; J < PlateauHubZ.Num(); ++J)
                {
                    if (FMath::Abs(PlateauX[J] - Xc) <= 0.33335)
                    {
                        Sum += PlateauHubZ[J];
                        ++Cnt;
                    }
                }
                const double Hp = PlateauHubZ[Idx] - (Cnt > 0 ? Sum / double(Cnt) : PlateauHubZ[Idx]);
                MinHp = FMath::Min(MinHp, Hp);
                MaxHp = FMath::Max(MaxHp, Hp);
            }
            OutRibTravelRange = (MaxHp > MinHp) ? (MaxHp - MinHp) : 0.0;
        };

        double RibRangeU = 0., MaxTireDef = 0., MinContactsU = 0., MaxTravelU = 0., FloorU = 0.;
        double RibRangeR = 0., DummyDef = 0., MinContactsR = 0., MaxTravelR = 0., FloorR = 0.;
        bool bLedgerU = false, bLedgerR = false;
        RunKerbStrike(true, RibRangeU, MaxTireDef, MinContactsU, MaxTravelU, FloorU, bLedgerU);
        RunKerbStrike(false, RibRangeR, DummyDef, MinContactsR, MaxTravelR, FloorR, bLedgerR);
        Print(FString::Printf(TEXT("kerb_49.5mm@220kph unsprung(hubRibRange=%.2fmm tireDef=%.1fmm contacts=%.0f travel=%.1fmm floor=%.0fN) vs rigid(roadRibRange=%.2fmm)"),
            RibRangeU * 1000.0, MaxTireDef * 1000.0, MinContactsU, MaxTravelU * 1000.0, FloorU, RibRangeR * 1000.0));
        TestTrue(TEXT("Unsprung 49.5 mm kerb strike exhibits positive tire compliance, attenuates 92 Hz rib ripple, 0 lift, 0 bottoming, and exact ledger closure"),
            bLedgerU && MinContactsU == 4.0 && FloorU < 1.0 &&
            MaxTireDef > 0.005 && MaxTireDef < 0.055 &&
            RibRangeU < RibRangeR * 0.50 && MaxTravelU < 0.10);
    }

    // -------------------------------------------------------------------------
    // 3. Zero Stationary 0 km/h Bounce at Z=0.0 m & Elevated Z=+7.30 m (Silverstone)
    // -------------------------------------------------------------------------
    {
        for (double GroundZ : {0.0, 7.30})
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            TourContact::FBody B = MakeGt3Body(0.0, GroundZ);
            TourUltra::FBattery Pack;
            auto FlatAtZ = [GroundZ](FVector, double& Beyond) { Beyond = -1.0; return GroundZ; };
            double MaxPosErr = 0.0, MaxVz = 0.0, MaxHubErr = 0.0, MaxLoadErr = 0.0;
            const double Dt = 1.0 / 120.0;
            for (int32 K = 0; K < 120; ++K) // 1.0 s stationary
            {
                TourContact::FResult Res;
                TourContact::FControls C;
                TourContact::Solve(B, C, Pack, Dt, 8, FlatAtZ,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt);
                MaxPosErr = FMath::Max(MaxPosErr, FMath::Abs(B.X.Z - (GroundZ + 0.50)));
                MaxVz = FMath::Max(MaxVz, FMath::Abs(B.V.Z));
                MaxLoadErr = FMath::Max(MaxLoadErr, FMath::Abs(Res.Ledger.NormalSumN - Gt3Prof.MassKg * 9.81));
                for (int32 I = 0; I < 4; ++I)
                {
                    MaxHubErr = FMath::Max(MaxHubErr, FMath::Abs(VS.UnsprungZ[I] - GroundZ));
                }
            }
            Print(FString::Printf(TEXT("stationary Z=%.2fm posErr=%.2e vz=%.2e hubErr=%.2e loadErr=%.2e"),
                GroundZ, MaxPosErr, MaxVz, MaxHubErr, MaxLoadErr));
            TestTrue(FString::Printf(TEXT("Zero stationary bounce at GroundZ=%.2f m"), GroundZ),
                MaxPosErr < 1e-6 && MaxVz < 1e-6 && MaxHubErr < 1e-6 && MaxLoadErr < 1e-3);
        }
    }

    // -------------------------------------------------------------------------
    // 4. AngularDamping == 0.0: Free-Space Spin Conservation & Natural GT3 Settle
    // -------------------------------------------------------------------------
    {
        // 4a. Free-space spin conservation proves zero artificial viscous damping.
        TourContact::FBody FreeBody = MakeGt3Body(0.0);
        FreeBody.Gravity = 0.0;
        FreeBody.W = FVector(0.25, -0.35, 0.80);
        const FVector InitialW = FreeBody.W;
        for (int32 K = 0; K < 240; ++K)
        {
            FreeBody.Advance(FVector::ZeroVector, FVector::ZeroVector, 1.0 / 240.0);
        }
        TestTrue(TEXT("FBody::Advance has zero artificial angular damping (free-space W conserved)"),
            FreeBody.AngularDampingPerS == 0.0 && FreeBody.W.Equals(InitialW, 1e-12));

        // 4b. Live GT3 step-steer & release at 180 km/h settles naturally via tires/Ohlins/aero.
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Gt3Prof);
        VS.Gear = 4; VS.PendingGear = 4; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6200.0;
        TourContact::FBody B = MakeGt3Body(180.0 / 3.6);
        TourUltra::FBattery Pack;
        auto Flat = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
        const double Dt = 1.0 / 120.0;
        double PeakYawDps = 0.0, FinalYawDps = 0.0, FinalRollDeg = 0.0;
        int32 ZeroCrossingsAfterRelease = 0;
        double PrevYaw = 0.0;
        for (int32 K = 0; K < 240; ++K) // 0.5 s steer pulse + 1.5 s natural settle
        {
            const double T = K * Dt;
            TourContact::FControls C;
            C.Pedal = 0.25;
            C.Steer = (T < 0.50) ? 2.0 : 0.0;
            TourContact::FResult Res;
            TourContact::Solve(B, C, Pack, Dt, 8, Flat,
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS);
            B.Advance(Res.Force, Res.Torque, Dt);
            const double YawDps = FMath::RadiansToDegrees(B.W.Z);
            PeakYawDps = FMath::Max(PeakYawDps, FMath::Abs(YawDps));
            if (T > 0.80 && PrevYaw * YawDps < 0.0 && FMath::Abs(YawDps) > 0.5) ++ZeroCrossingsAfterRelease;
            PrevYaw = YawDps;
            if (K == 239)
            {
                FinalYawDps = FMath::Abs(YawDps);
                FinalRollDeg = FMath::Abs(FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(B.R.GetRightVector().Z, -1.0, 1.0))));
            }
        }
        Print(FString::Printf(TEXT("natural_damping@180kph peakYaw=%.2fdps finalYaw=%.3fdps finalRoll=%.3fdeg flips=%d"),
            PeakYawDps, FinalYawDps, FinalRollDeg, ZeroCrossingsAfterRelease));
        TestTrue(TEXT("GT3 settles naturally with AngularDamping=0 (no yaw/roll oscillation)"),
            PeakYawDps > 8.0 && FinalYawDps < 1.5 && FinalRollDeg < 0.5 && ZeroCrossingsAfterRelease <= 1);
    }

    // -------------------------------------------------------------------------
    // 5. Exact 30 / 60 / 120 / 240 Hz Fixed-Inner-Step Determinism
    // -------------------------------------------------------------------------
    {
        auto RunMultiRate = [&](int32 OuterHz, uint64& OutDigest, FVector& OutPos, double OutHubZ[4])
        {
            const int32 SubstepsPerFrame = 960 / OuterHz; // 32, 16, 8, 4
            const double H = 1.0 / 960.0;
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.Gear = 4; VS.PendingGear = 4; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6000.0;
            TourContact::FBody B = MakeGt3Body(40.0);
            TourUltra::FBattery Pack;
            auto Bump = [](FVector P, double& Beyond)
            {
                Beyond = -1.0;
                return (P.X >= 8.0 && P.X <= 12.0)
                    ? 0.015 * (1.0 - FMath::Cos(UE_DOUBLE_TWO_PI * (P.X - 8.0) / 4.0))
                    : 0.0;
            };
            uint64 Hash = 1469598103934665603ull;
            const int32 Frames = OuterHz / 2; // 0.5 s = 480 inner ticks at every outer rate
            for (int32 F = 0; F < Frames; ++F)
            {
                for (int32 S = 0; S < SubstepsPerFrame; ++S)
                {
                    const int32 GlobalTick = F * SubstepsPerFrame + S;
                    const double T = GlobalTick * H;
                    TourContact::FControls C;
                    C.Pedal = (T < 0.30) ? 0.50 : 0.0;
                    C.Brake = (T >= 0.30) ? 0.40 : 0.0;
                    C.Steer = (T >= 0.10 && T < 0.35) ? 1.5 : 0.0;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, H, 1, Bump,
                        [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                        Res, &VS);
                    B.Advance(Res.Force, Res.Torque, H);
                    const double Vals[10] = {
                        B.X.X, B.X.Y, B.X.Z, B.V.X, B.V.Z,
                        VS.UnsprungZ[0], VS.UnsprungZ[1], VS.UnsprungZ[2], VS.UnsprungZ[3],
                        Res.Ledger.NormalSumN
                    };
                    Hash = TourPhysics::HashDoubles(Vals, UE_ARRAY_COUNT(Vals), Hash);
                }
            }
            OutDigest = Hash;
            OutPos = B.X;
            for (int32 I = 0; I < 4; ++I) OutHubZ[I] = VS.UnsprungZ[I];
        };

        const int32 Rates[4] = {30, 60, 120, 240};
        uint64 Digests[4] = {};
        FVector Pos[4] = {};
        double Hubs[4][4] = {};
        for (int32 R = 0; R < 4; ++R) RunMultiRate(Rates[R], Digests[R], Pos[R], Hubs[R]);
        Print(FString::Printf(TEXT("determinism digests 30=%llu 60=%llu 120=%llu 240=%llu x=%.4f hub0=%.5f"),
            Digests[0], Digests[1], Digests[2], Digests[3], Pos[2].X, Hubs[2][0]));
        TestTrue(TEXT("30/60/120/240 Hz fixed-inner-step unsprung replay is bit-identical"),
            Digests[0] == Digests[1] && Digests[1] == Digests[2] && Digests[2] == Digests[3]);
    }

    // -------------------------------------------------------------------------
    // 6. Step 12 Integration: ISO-8608 Roughness + Unsprung + Step 11B FFB/Haptics
    // -------------------------------------------------------------------------
    {
        auto RunRoughnessCoupled = [&](int32 OuterHz, bool bEnableRoughness,
            uint64& OutDigest, double& OutMaxHubAbsM, double& OutMinContacts,
            double& OutFloorPeakN, bool& OutLedgerValid,
            double& OutMaxHeavyHaptics, double& OutMaxLoadRateNPerS,
            double& OutMaxFfbTorqueNm, double& OutMaxKerbImpulseNm)
        {
            const int32 SubstepsPerFrame = 960 / OuterHz;
            const double H = 1.0 / 960.0;
            const double FrameDt = 1.0 / double(OuterHz);
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.bUnsprungDynamics = true;
            VS.bRoadRoughnessActive = bEnableRoughness;
            VS.Gear = 5; VS.PendingGear = 5; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6800.0;
            TourContact::FBody B = MakeGt3Body(220.0 / 3.6); // 220 km/h
            TourUltra::FBattery Pack;
            FTourFfbChannel FfbChannel;
            TourHaptics::FHapticsConfig HapCfg;
            TourHaptics::FHapticsState HapState;
            auto FlatAsphalt = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
            auto ClassifyAsphalt = [](const TourContact::FPoint&) { return 0; }; // DryAsphalt -> ISO Class A

            uint64 Hash = 1469598103934665603ull;
            OutMaxHubAbsM = 0.0;
            OutMinContacts = 4.0;
            OutFloorPeakN = 0.0;
            OutLedgerValid = true;
            OutMaxHeavyHaptics = 0.0;
            OutMaxLoadRateNPerS = 0.0;
            OutMaxFfbTorqueNm = 0.0;
            OutMaxKerbImpulseNm = 0.0;

            double PrevWheelLoad[4] = {};
            bool bPrevLoadValid = false;
            double PostHubMin[4] = {1e9, 1e9, 1e9, 1e9};
            double PostHubMax[4] = {-1e9, -1e9, -1e9, -1e9};
            const int32 WarmupFrames = OuterHz / 2; // 0.5 s aero downforce squat settle
            const int32 TotalFrames = OuterHz;      // 1.0 s total (~61 m at 220 km/h)
            for (int32 F = 0; F < TotalFrames; ++F)
            {
                TourContact::FResult LastRes;
                int32 FrameContacts = 4;
                for (int32 S = 0; S < SubstepsPerFrame; ++S)
                {
                    TourContact::FControls C; C.Pedal = 0.25;
                    TourContact::FResult Res;
                    TourContact::SolveClassified(B, C, Pack, H, 1, FlatAsphalt,
                        [&](int32, double, const TourContact::FBody& BodyStep, const TourContact::FPoint* Pts, const TourContact::FResult& Step)
                        {
                            int32 Sup = 0;
                            for (int32 I = 0; I < 4; ++I)
                            {
                                if (Pts[I].Supported) ++Sup;
                                if (F >= WarmupFrames)
                                {
                                    PostHubMin[I] = FMath::Min(PostHubMin[I], VS.UnsprungZ[I]);
                                    PostHubMax[I] = FMath::Max(PostHubMax[I], VS.UnsprungZ[I]);
                                }
                            }
                            FrameContacts = FMath::Min(FrameContacts, Sup);
                            FTourFfbSnapshot Snap{};
                            Snap.bActive = 1;
                            Snap.SteeringWheelTorqueNm = Step.Power.SteeringWheelTorqueNm;
                            Snap.SpeedMps = BodyStep.V.Size2D();
                            Snap.KerbImpulseNm = (Step.Patch[1].HeightRangeM - Step.Patch[0].HeightRangeM) * 450.0;
                            FfbChannel.Publish(Snap);
                            if (F >= WarmupFrames)
                            {
                                OutMaxFfbTorqueNm = FMath::Max(OutMaxFfbTorqueNm, FMath::Abs(Snap.SteeringWheelTorqueNm));
                                OutMaxKerbImpulseNm = FMath::Max(OutMaxKerbImpulseNm, FMath::Abs(Snap.KerbImpulseNm));
                            }
                        }, Res, &VS, ClassifyAsphalt);
                    if (!Res.Ledger.Validate(1e-5)) OutLedgerValid = false;
                    OutFloorPeakN = FMath::Max(OutFloorPeakN, FMath::Abs(Res.Ledger.Floor.Z));
                    B.Advance(Res.Force, Res.Torque, H);
                    LastRes = Res;
                    const double Vals[10] = {
                        B.X.X, B.X.Y, B.X.Z, B.V.X, B.V.Z,
                        VS.UnsprungZ[0], VS.UnsprungZ[1], VS.UnsprungZ[2], VS.UnsprungZ[3],
                        Res.Ledger.NormalSumN
                    };
                    Hash = TourPhysics::HashDoubles(Vals, UE_ARRAY_COUNT(Vals), Hash);
                }
                OutMinContacts = FMath::Min(OutMinContacts, double(FrameContacts));
                TourHaptics::FHapticsInput HIn;
                HIn.SpeedMps = B.V.Size2D();
                HIn.Contacts = FrameContacts;
                HIn.PeakSlipAngleRad = VS.Params.PeakSlipAngle;
                for (int32 I = 0; I < 4; ++I)
                {
                    HIn.WheelLoadN[I] = LastRes.Tires[I].LoadN;
                    HIn.WheelSlipAngleRad[I] = LastRes.Tires[I].SlipAngleRad;
                    HIn.WheelSlipMeasured[I] = LastRes.Power.Wheel[I].WheelSlipMeasured;
                    HIn.WheelHeightRangeM[I] = LastRes.Patch[I].HeightRangeM;
                    HIn.WheelKerbFraction[I] = LastRes.Patch[I].KerbFraction;
                    if (bPrevLoadValid && F >= WarmupFrames)
                    {
                        OutMaxLoadRateNPerS = FMath::Max(OutMaxLoadRateNPerS,
                            FMath::Abs(HIn.WheelLoadN[I] - PrevWheelLoad[I]) / FrameDt);
                    }
                    PrevWheelLoad[I] = HIn.WheelLoadN[I];
                }
                bPrevLoadValid = true;
                HIn.KerbVerticalForceN = LastRes.Ledger.Kerb.Z;
                HIn.FloorVerticalForceN = LastRes.Ledger.Floor.Z;
                const TourHaptics::FHapticsOutput HOut = TourHaptics::Step(HIn, FrameDt, HapCfg, HapState);
                if (F >= WarmupFrames)
                {
                    OutMaxHeavyHaptics = FMath::Max(OutMaxHeavyHaptics, double(FMath::Max(HOut.LeftLarge, HOut.RightLarge)));
                }
            }
            for (int32 I = 0; I < 4; ++I)
            {
                if (PostHubMax[I] > PostHubMin[I])
                {
                    OutMaxHubAbsM = FMath::Max(OutMaxHubAbsM, PostHubMax[I] - PostHubMin[I]);
                }
            }
            OutDigest = Hash;
        };

        const int32 Rates[4] = {30, 60, 120, 240};
        uint64 RoughDigests[4] = {};
        double MaxHubRough = 0., MinContactsRough = 0., FloorRough = 0., HeavyHapRough = 0., LoadRateRough = 0., FfbTorqueRough = 0., KerbImpRough = 0.;
        bool bLedgerRough = false;
        for (int32 R = 0; R < 4; ++R)
        {
            RunRoughnessCoupled(Rates[R], true, RoughDigests[R], MaxHubRough, MinContactsRough,
                FloorRough, bLedgerRough, HeavyHapRough, LoadRateRough, FfbTorqueRough, KerbImpRough);
        }

        uint64 StraightDigest = 0;
        double MaxHubStraight = 0., MinContactsStraight = 0., FloorStraight = 0., HeavyHapStraight = 0., LoadRateStraight = 0., FfbTorqueStraight = 0., KerbImpStraight = 0.;
        bool bLedgerStraight = false;
        RunRoughnessCoupled(120, false, StraightDigest, MaxHubStraight, MinContactsStraight,
            FloorStraight, bLedgerStraight, HeavyHapStraight, LoadRateStraight, FfbTorqueStraight, KerbImpStraight);

        Print(FString::Printf(
            TEXT("roughness+unsprung+ffb@220kph hubP2p=%.2fmm(straight=%.3fmm) contacts=%.0f floor=%.1fN steadyLoadRate=%.0fN/s(straight=%.0fN/s) heavyHap=%.4f(straight=%.4f) ffbPeak=%.2fNm kerbImp=%.3fNm digests=%llu/%llu/%llu/%llu"),
            MaxHubRough * 1000.0, MaxHubStraight * 1000.0, MinContactsRough, FloorRough, LoadRateRough, LoadRateStraight,
            HeavyHapRough, HeavyHapStraight, FfbTorqueRough, KerbImpRough,
            RoughDigests[0], RoughDigests[1], RoughDigests[2], RoughDigests[3]));

        TestTrue(TEXT("ISO-8608 Class A roughness + unsprung is bit-identical across 30/60/120/240 Hz"),
            RoughDigests[0] == RoughDigests[1] && RoughDigests[1] == RoughDigests[2] && RoughDigests[2] == RoughDigests[3]);
        TestTrue(TEXT("ISO-8608 Class A excites realistic millimeter unsprung hub ripple while settled -TourStraight stays quiet"),
            bLedgerRough && bLedgerStraight && MinContactsRough == 4.0 && FloorRough < 1.0 &&
            MaxHubRough > 0.001 && MaxHubRough < 0.015 && MaxHubStraight < 0.001 &&
            MaxHubRough > MaxHubStraight * 5.0 && LoadRateRough > LoadRateStraight * 10.0);
        TestTrue(TEXT("Step 11B 960 Hz FFB and 4-ch gamepad haptics stay clean and non-noisy on Class A tarmac"),
            FMath::IsFinite(FfbTorqueRough) && FfbTorqueRough < 1.0 &&
            KerbImpRough < 1e-6 && HeavyHapRough < 0.05 && HeavyHapStraight < 1e-4);
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
