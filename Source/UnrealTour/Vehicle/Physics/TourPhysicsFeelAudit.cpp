#include "TourPhysicsFeelAudit.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourVehicle.h"
#include "TourWheelModal.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "Async/ParallelFor.h"
#include "HAL/PlatformTime.h"

namespace TourPhysicsFeelAudit
{
namespace
{
    inline constexpr ETourVehicleId AllGt3Ids[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3
    };

    TourContact::FBody MakeGt3Body(const TourVehicleRegistry::FVehicleEntry& Entry,
        const TourUltra::FVehicleProfile& Prof, double SpeedMps)
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, Constants::InitialCgHeightM);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -Constants::GravityMps2;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(
            Prof.MassKg, Entry.LengthM, Entry.WidthM, Constants::Gt3BodyHeightM);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    }

    void InitializeGt3AtSpeed(TourUltra::FVehicleState& VS,
        const TourUltra::FVehicleProfile& Prof, double SpeedMps, int32 Gear)
    {
        VS.ApplyProfile(Prof);
        VS.Gear = FMath::Clamp(Gear, 1, FMath::Max(1, Prof.NumForwardGears));
        VS.PendingGear = VS.Gear;
        VS.ClutchEngagement = 1.0;
        const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
        const double Ratio = (VS.Gear >= 1 && VS.Gear <= Prof.NumForwardGears) ? Prof.GearRatios[VS.Gear - 1] : 1.0;
        VS.EngineRpm = FMath::Clamp(
            (SpeedMps / RearR) * Ratio * Prof.FinalDrive * (30.0 / UE_DOUBLE_PI),
            Prof.IdleRpm, Prof.RedlineRpm - 200.0);
        for (int32 I = 0; I < 4; ++I)
        {
            const double R = FMath::Max(0.1, Prof.WheelRadiusForCorner(I));
            VS.WheelOmega[I] = SpeedMps / R;
            VS.WheelDynInitialized[I] = true;
        }
    }

    double ComputeLinearR2(const TArray<double>& X, const TArray<double>& Y)
    {
        const int32 N = FMath::Min(X.Num(), Y.Num());
        if (N < 2) return 1.0;
        double MeanX = 0.0, MeanY = 0.0;
        for (int32 I = 0; I < N; ++I) { MeanX += X[I]; MeanY += Y[I]; }
        MeanX /= N; MeanY /= N;
        double Sxx = 0.0, Sxy = 0.0, Syy = 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            const double Dx = X[I] - MeanX;
            const double Dy = Y[I] - MeanY;
            Sxx += Dx * Dx;
            Sxy += Dx * Dy;
            Syy += Dy * Dy;
        }
        if (Sxx <= 1.e-12 || Syy <= 1.e-12) return 1.0;
        const double R = Sxy / FMath::Sqrt(Sxx * Syy);
        return FMath::Clamp(R * R, 0.0, 1.0);
    }

    // -------------------------------------------------------------------------
    // Metric 1: Steering Honesty (80 / 150 / 240 km/h full-stick truncation)
    // -------------------------------------------------------------------------
    void AuditSteeringHonesty(TArray<FSteeringHonestyRow>& OutRows)
    {
        OutRows.Reset();
        const auto& HurSpec = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(HurSpec);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Prof);

        TourSteering::FInputFilter Filter;
        Filter.Deadzone = Constants::DefaultGamepadDeadzone;
        Filter.CurveExponent = Constants::DefaultGamepadCurveExp;
        Filter.LinearScale = 1.0;
        Filter.QuadraticMix = Constants::DefaultGamepadQuadraticMix;

        const double PeakAlphaDeg = FMath::RadiansToDegrees(VS.Params.PeakSlipAngle);
        const double AfterCurve = TourSteering::ApplyCurve(1.0, Filter);

        for (double SpeedKph : Constants::SteerProbeSpeedsKph)
        {
            const double SpeedMps = SpeedKph / Constants::KphPerMps;
            FSteeringHonestyRow Row;
            Row.SpeedKph = SpeedKph;
            Row.StaticMaxLockDeg = HurSpec.SteerMaxLockDeg;
            Row.AfterCurveNorm = AfterCurve;

            TourSteering::FLiveSteerEnvelopeInput EnvIn;
            EnvIn.SpeedMps = SpeedMps;
            EnvIn.WheelbaseM = Prof.WheelbaseM;
            EnvIn.MaxLockDeg = HurSpec.SteerMaxLockDeg;
            EnvIn.PeakSlipAngleDeg = PeakAlphaDeg;
            EnvIn.EffectiveMu = TourSteering::LiveEnvelopeConstants::DefaultDryEffectiveMu;
            EnvIn.MassKg = Prof.MassKg;
            EnvIn.AeroClA = HurSpec.BaseClA;
            EnvIn.Demand = AfterCurve;

            Row.PhysicalLimitDeg = TourSteering::LiveGripSteerEnvelopeDeg(EnvIn);
            // Physics 2.1 Pillar 2: zero stacked second-layer attenuation (1.0x authority).
            Row.HighSpeedScale = 1.0;
            Row.SteadyTargetDeg = Row.PhysicalLimitDeg * AfterCurve;

            // StepSteer normalized tracking across 150 ms at 60 Hz with high-speed rate damping
            TourSteering::FInputFilter SpeedFilter = Filter;
            TourSteering::ApplyHighSpeedRateDamping(SpeedFilter, SpeedMps, AfterCurve, 0.0, 0.0);
            TourSteering::FSteerState St;
            const int32 Steps = FMath::RoundToInt32(Constants::SteerTransientWindowS / Constants::Dt60S);
            for (int32 K = 0; K < Steps; ++K)
            {
                TourSteering::StepSteer(St, AfterCurve, Constants::Dt60S, /*bDigital=*/false, SpeedFilter);
            }
            Row.After150msDeg = St.AngleRad * Row.PhysicalLimitDeg;

            // Countersteer unlock check: Demand (+1.0) matching +6 deg sideslip unlocks full reserve
            TourSteering::FLiveSteerEnvelopeInput CsIn = EnvIn;
            CsIn.YawRateRadS = -0.35;
            CsIn.SideslipRad = FMath::DegreesToRadians(Constants::CountersteerTestSideslipDeg);
            Row.CountersteerUnlockDeg = TourSteering::LiveGripSteerEnvelopeDeg(CsIn) * AfterCurve;

            Row.SpeedEnvelopeCutPct = 100.0 * (1.0 - Row.PhysicalLimitDeg / FMath::Max(1.e-6, Row.StaticMaxLockDeg));
            Row.HighSpeedTaperCutPct = 0.0;
            Row.TotalSteadyCutPct = 100.0 * (1.0 - Row.SteadyTargetDeg / FMath::Max(1.e-6, Row.StaticMaxLockDeg));
            OutRows.Add(Row);
        }
    }

    // -------------------------------------------------------------------------
    // Metric 2: Trail-Braking Linearity (5%-35% sweep + Bosch M5 ABS onset)
    // -------------------------------------------------------------------------
    FTrailBrakeCurveReport AuditTrailBraking(double BrakeGamma)
    {
        FTrailBrakeCurveReport Rep;
        Rep.BrakeGamma = BrakeGamma;

        const auto& HurSpec = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(HurSpec);
        const double SpeedMps = Constants::TrailBrakeSpeedKph / Constants::KphPerMps;
        const int32 PreSettleFrames = FMath::Max(1, FMath::RoundToInt32(Constants::BrakePreSettleS / Constants::Dt60S));
        const int32 SettleFrames = FMath::Max(1, FMath::RoundToInt32(Constants::BrakeSettleS / Constants::Dt60S));

        auto EvalPedalPoint = [&](double RawPct) -> FTrailBrakePoint
        {
            FTrailBrakePoint Pt;
            Pt.PedalPct = RawPct;
            Pt.ShapedPedal = TourSteering::ApplyPedalCurve(RawPct * 0.01, BrakeGamma, 0.0);

            TourUltra::FVehicleState VS;
            InitializeGt3AtSpeed(VS, Prof, SpeedMps, 4);
            TourContact::FBody Body = MakeGt3Body(HurSpec, Prof, SpeedMps);
            TourUltra::FBattery Pack;

            // Pre-settle chassis suspension & aero at cruise speed before applying brake pedal.
            for (int32 F = 0; F < PreSettleFrames; ++F)
            {
                TourContact::FControls Cruise;
                Cruise.Pedal = FMath::Clamp(0.20 + 0.10 * (SpeedMps - Body.V.X), 0.0, 0.50);
                TourContact::FResult CruiseRes;
                TourContact::Solve(Body, Cruise, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; },
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    CruiseRes, &VS);
                Body.Advance(CruiseRes.Force, CruiseRes.Torque, Constants::Dt60S);
            }

            TourContact::FControls C;
            C.Brake = Pt.ShapedPedal;
            bool bAnyAbs = false;
            double LastPressureBar = 0.0;
            double DecelG = 0.0;
            for (int32 F = 0; F < SettleFrames; ++F)
            {
                const double PrevSpeed = Body.V.X;
                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; },
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VS);
                Body.Advance(Res.Force, Res.Torque, Constants::Dt60S);
                if (Res.Power.bBrakeAbsActive) bAnyAbs = true;
                LastPressureBar = Res.Power.BrakePressureFront;
                DecelG = -(Body.V.X - PrevSpeed) / (Constants::Dt60S * Constants::GravityMps2);
            }
            Pt.FrontPressureBar = LastPressureBar;
            Pt.DecelG = FMath::Max(0.0, DecelG);
            Pt.bAbsActive = bAnyAbs;
            return Pt;
        };

        TArray<double> Xs, Ys;
        Rep.MinStepDeltaG = 1.e9;
        Rep.MaxStepDeltaG = 0.0;
        Rep.EffectiveDeadzonePct = 100.0;
        double PrevG = -1.0;
        bool bPrevActive = false;
        for (double Pct = Constants::TrailBrakeStartPct; Pct <= Constants::TrailBrakeEndPct + 0.01; Pct += Constants::TrailBrakeStepPct)
        {
            const FTrailBrakePoint Pt = EvalPedalPoint(Pct);
            Rep.LightZonePoints.Add(Pt);
            const bool bActive = Pt.FrontPressureBar > 0.1;
            if (bActive && Rep.EffectiveDeadzonePct >= 100.0) Rep.EffectiveDeadzonePct = Pct;
            if (bActive)
            {
                Xs.Add(Pct);
                Ys.Add(Pt.DecelG);
            }
            if (PrevG >= 0.0)
            {
                const double Delta = Pt.DecelG - PrevG;
                if (Delta < -1.e-4 || (bActive && bPrevActive && Delta <= 0.0))
                {
                    Rep.bStrictlyMonotonic = false;
                }
                if (bActive && bPrevActive)
                {
                    Rep.MinStepDeltaG = FMath::Min(Rep.MinStepDeltaG, Delta);
                    Rep.MaxStepDeltaG = FMath::Max(Rep.MaxStepDeltaG, Delta);
                }
            }
            PrevG = Pt.DecelG;
            bPrevActive = bActive;
            if (FMath::IsNearlyEqual(Pct, 10.0, 0.1)) Rep.DecelAt10PctG = Pt.DecelG;
            if (FMath::IsNearlyEqual(Pct, 25.0, 0.1)) Rep.DecelAt25PctG = Pt.DecelG;
            if (FMath::IsNearlyEqual(Pct, 35.0, 0.1)) Rep.DecelAt35PctG = Pt.DecelG;
            if (Pt.bAbsActive && Rep.AbsOnsetPedalPct >= 100.0) Rep.AbsOnsetPedalPct = Pct;
        }
        if (Rep.MinStepDeltaG > 1.e8) Rep.MinStepDeltaG = 0.0;
        Rep.LinearityR2 = ComputeLinearR2(Xs, Ys);

        // Scan up to 100% in 5% steps to pinpoint exact Bosch M5 ABS onset threshold
        if (Rep.AbsOnsetPedalPct >= 100.0)
        {
            for (double Pct = 40.0; Pct <= 100.0 + 0.01; Pct += 5.0)
            {
                const FTrailBrakePoint Pt = EvalPedalPoint(Pct);
                if (Pt.bAbsActive)
                {
                    Rep.AbsOnsetPedalPct = Pct;
                    break;
                }
            }
        }
        return Rep;
    }

    // -------------------------------------------------------------------------
    // Metric 3: FFB Richness & Clipping Rate across all 5 GT3 cars
    // -------------------------------------------------------------------------
    void AuditFfbRichness(TArray<FFfbCarAuditRow>& OutRows)
    {
        OutRows.Reset();
        const double SpeedMps = Constants::FfbCornerSpeedKph / Constants::KphPerMps;
        const int32 SteadyFrames = FMath::RoundToInt32(Constants::FfbSteadyDurationS / Constants::Dt60S);
        const int32 KerbFrames = FMath::RoundToInt32(Constants::FfbKerbStrikeDurationS / Constants::Dt60S);
        const int32 TotalFrames = SteadyFrames + KerbFrames;

        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const auto& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
            TourUltra::FVehicleState VS;
            InitializeGt3AtSpeed(VS, Prof, SpeedMps, 4);
            TourContact::FBody Body = MakeGt3Body(Entry, Prof, SpeedMps);
            TourUltra::FBattery Pack;

            FFfbCarAuditRow Row;
            Row.VehicleId = Id;
            Row.CarName = Entry.Id;

            int32 Samples = 0;
            int32 Clipped = 0;
            double SumAbsTorque = 0.0;

            for (int32 F = 0; F < TotalFrames; ++F)
            {
                const bool bInKerb = (F >= SteadyFrames);
                TourContact::FControls C;
                C.Steer = float(Constants::FfbCornerSteerDeg);
                C.Pedal = float(FMath::Clamp(0.25 + 0.15 * (SpeedMps - Body.V.Size2D()), 0.0, 0.70));

                auto HeightFn = [bInKerb](FVector P, double& Beyond) -> double
                {
                    Beyond = bInKerb ? 1.0 : -1.0;
                    if (!bInKerb) return 0.0;
                    const double Phase = FMath::Fmod(FMath::Abs(P.X), Constants::KerbToothPitchM) / Constants::KerbToothPitchM;
                    return (Constants::KerbHeightMm * 0.001) * 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * Phase));
                };
                auto ClassifyFn = [bInKerb](const TourContact::FPoint&) -> int32
                {
                    return bInKerb ? int32(TourTire::ESurface::Kerb) : int32(TourTire::ESurface::DryAsphalt);
                };

                TourContact::FResult Res;
                TourContact::SolveClassified(Body, C, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    HeightFn,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VS, ClassifyFn);
                Body.Advance(Res.Force, Res.Torque, Constants::Dt60S);

                if (F >= SteadyFrames / 3)
                {
                    const double AbsT = FMath::Abs(Res.Power.SteeringWheelTorqueNm);
                    const double AbsN = FMath::Abs(Res.Power.FfbNormalized);
                    Row.PeakTorqueNm = FMath::Max(Row.PeakTorqueNm, AbsT);
                    Row.PeakFfbNorm = FMath::Max(Row.PeakFfbNorm, AbsN);
                    SumAbsTorque += AbsT;
                    ++Samples;
                    if (AbsN >= Constants::FfbClipThreshold) ++Clipped;

                    // Measure kerb / wheel-modal detail channel amplitudes
                    const double ModalAmp = FMath::Abs(VS.WheelModalState.LastModalFfbNm);
                    Row.ModalChannelPeakNm = FMath::Max(Row.ModalChannelPeakNm, ModalAmp);
                    if (bInKerb)
                    {
                        const double KerbLoadDelta = FMath::Abs(Res.Tires[0].LoadN - Res.Tires[1].LoadN);
                        const double KerbProxyNm = FMath::Max(ModalAmp, KerbLoadDelta * 0.0005);
                        Row.KerbChannelPeakNm = FMath::Max(Row.KerbChannelPeakNm, KerbProxyNm);
                    }
                }
            }

            Row.MeanAbsTorqueNm = (Samples > 0) ? (SumAbsTorque / Samples) : 0.0;
            Row.ClipRatioPct = (Samples > 0) ? (100.0 * double(Clipped) / Samples) : 0.0;
            const double DetailPeak = FMath::Max(Row.KerbChannelPeakNm, Row.ModalChannelPeakNm);
            Row.DetailToMainSnrDb = 20.0 * FMath::LogX(10.0, FMath::Max(1.e-4, DetailPeak) / FMath::Max(0.1, Row.MeanAbsTorqueNm));
            OutRows.Add(Row);
        }
    }

    // -------------------------------------------------------------------------
    // Metric 4: Kerb Wheel-Hop Baseline (49.5 mm serrated kerb, Wave 1 pre-2-DOF)
    // -------------------------------------------------------------------------
    void AuditKerbWheelHop(TArray<FKerbHopBaselineRow>& OutRows)
    {
        OutRows.Reset();
        const auto& HurSpec = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(HurSpec);

        for (double SpeedKph : Constants::KerbProbeSpeedsKph)
        {
            const double SpeedMps = SpeedKph / Constants::KphPerMps;
            TourUltra::FVehicleState VS;
            InitializeGt3AtSpeed(VS, Prof, SpeedMps, 4);
            TourContact::FBody Body = MakeGt3Body(HurSpec, Prof, SpeedMps);
            TourUltra::FBattery Pack;

            FKerbHopBaselineRow Row;
            Row.SpeedKph = SpeedKph;
            Row.StaticCornerLoadN = Prof.MassKg * Constants::GravityMps2 * Prof.StaticFrontShare * 0.5;
            Row.MinTireLoadN = 1.e9;
            Row.MinUnsprungLoadN = 1.e9;

            const double StripStartM = FMath::Max(Constants::KerbStripStartM, SpeedMps * 0.50 + 4.0);
            const double StripEndM = StripStartM + Constants::KerbStripLengthM;
            const double TotalDistM = StripEndM + 8.0;
            const int32 TotalFrames = FMath::Clamp(
                FMath::CeilToInt32((TotalDistM / FMath::Max(1.0, SpeedMps)) / Constants::Dt60S), 45, 360);

            auto KerbHeight = [StripStartM, StripEndM](FVector P, double& Beyond) -> double
            {
                const bool bOnStrip = (P.X >= StripStartM && P.X <= StripEndM && P.Y >= 0.0);
                Beyond = bOnStrip ? 1.0 : -1.0;
                if (!bOnStrip) return 0.0;
                const double Phase = FMath::Fmod(P.X - StripStartM, Constants::KerbToothPitchM)
                    / Constants::KerbToothPitchM;
                return (Constants::KerbHeightMm * 0.001) * 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * Phase));
            };
            auto KerbClassify = [StripStartM, StripEndM](const TourContact::FPoint& Pt) -> int32
            {
                const bool bOnStrip = (Pt.Ground.X >= StripStartM && Pt.Ground.X <= StripEndM && Pt.Ground.Y >= 0.0);
                return bOnStrip ? int32(TourTire::ESurface::Kerb) : int32(TourTire::ESurface::DryAsphalt);
            };

            int32 UnloadSubsteps = 0;
            for (int32 F = 0; F < TotalFrames; ++F)
            {
                TourContact::FControls C;
                C.Pedal = float(FMath::Clamp(0.15 + 0.15 * (SpeedMps - Body.V.X), 0.0, 0.55));
                TourContact::FResult Res;
                TourContact::SolveClassified(Body, C, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    KerbHeight,
                    [&](int32, double SubH, const TourContact::FBody& BSub, const TourContact::FPoint*, const TourContact::FResult& RSub)
                    {
                        if (BSub.X.X >= StripStartM && BSub.X.X <= StripEndM)
                        {
                            // Right-front corner (index 1, Y > 0) strikes the 49.5 mm kerb.
                            const double TireLoad = RSub.Tires[1].LoadN;
                            const double UnsprungLoad = VS.UnsprungTireLoadN[1];
                            Row.MinTireLoadN = FMath::Min(Row.MinTireLoadN, TireLoad);
                            Row.MaxTireLoadN = FMath::Max(Row.MaxTireLoadN, TireLoad);
                            Row.UnsprungExcursionMm = FMath::Max(Row.UnsprungExcursionMm, FMath::Abs(VS.UnsprungZ[1]) * 1000.0);
                            Row.MinUnsprungLoadN = FMath::Min(Row.MinUnsprungLoadN, UnsprungLoad);
                            Row.PeakUnsprungLoadN = FMath::Max(Row.PeakUnsprungLoadN, UnsprungLoad);
                            if (TireLoad < Row.StaticCornerLoadN * 0.75) ++UnloadSubsteps;
                        }
                        (void)SubH;
                    },
                    Res, &VS, KerbClassify);
                Body.Advance(Res.Force, Res.Torque, Constants::Dt60S);
            }
            if (Row.MinTireLoadN > 1.e8) Row.MinTireLoadN = Row.StaticCornerLoadN;
            if (Row.MinUnsprungLoadN > 1.e8) Row.MinUnsprungLoadN = Row.StaticCornerLoadN;
            Row.LoadRipplePct = 100.0 * (Row.MaxTireLoadN - Row.MinTireLoadN) / FMath::Max(1.0, Row.StaticCornerLoadN);
            Row.UnsprungRipplePct = 100.0 * (Row.PeakUnsprungLoadN - Row.MinUnsprungLoadN) / FMath::Max(1.0, Row.StaticCornerLoadN);
            Row.UnloadDurationMs = double(UnloadSubsteps) * Constants::Dt960S * 1000.0;
            OutRows.Add(Row);
        }
    }

    // -------------------------------------------------------------------------
    // Metric 5: 5-Car GT3 Cornering Character Comparison
    // -------------------------------------------------------------------------
    void AuditGt3Character(TArray<FGt3CharacterRow>& OutRows)
    {
        OutRows.Reset();
        const double EntrySpeedMps = Constants::CharEntrySpeedKph / Constants::KphPerMps;
        const int32 TurnInFrames = FMath::RoundToInt32(Constants::CharTurnInWindowS / Constants::Dt60S);
        const int32 ApexFrames = FMath::RoundToInt32(Constants::CharApexWindowS / Constants::Dt60S);
        const int32 ExitFrames = FMath::RoundToInt32(Constants::CharExitWindowS / Constants::Dt60S);
        const int32 TotalFrames = TurnInFrames + ApexFrames + ExitFrames;

        for (const ETourVehicleId Id : AllGt3Ids)
        {
            const auto& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
            TourUltra::FVehicleState VS;
            InitializeGt3AtSpeed(VS, Prof, EntrySpeedMps, 3);
            TourContact::FBody Body = MakeGt3Body(Entry, Prof, EntrySpeedMps);
            TourUltra::FBattery Pack;

            FGt3CharacterRow Row;
            Row.VehicleId = Id;
            Row.CarName = Entry.Id;

            double PeakTurnInYawDps = 0.0;
            double SumApexAyG = 0.0;
            double SumApexSlipDiffDeg = 0.0;
            int32 ApexSamples = 0;

            for (int32 F = 0; F < TotalFrames; ++F)
            {
                TourContact::FControls C;
                C.Steer = float(Constants::CharSteerStepDeg);
                if (F < TurnInFrames + ApexFrames)
                {
                    // Maintain entry speed through turn-in and steady apex.
                    C.Pedal = float(FMath::Clamp(0.20 + 0.15 * (EntrySpeedMps - Body.V.Size2D()), 0.0, 0.55));
                }
                else
                {
                    // Progressive heavy exit throttle while holding cornering steer.
                    C.Pedal = float(Constants::CharExitThrottle);
                }

                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; },
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VS);
                Body.Advance(Res.Force, Res.Torque, Constants::Dt60S);

                const double YawDps = FMath::Abs(FMath::RadiansToDegrees(Body.W.Z));
                if (F < TurnInFrames)
                {
                    PeakTurnInYawDps = FMath::Max(PeakTurnInYawDps, YawDps);
                }
                else if (F < TurnInFrames + ApexFrames)
                {
                    if (F >= TurnInFrames + ApexFrames / 2)
                    {
                        const double AyG = FMath::Abs(Body.W.Z * Body.V.Size2D()) / Constants::GravityMps2;
                        const double FrontAlphaDeg = 0.5 * (
                            FMath::Abs(FMath::RadiansToDegrees(Res.Power.Wheel[0].RelaxAlphaRad)) +
                            FMath::Abs(FMath::RadiansToDegrees(Res.Power.Wheel[1].RelaxAlphaRad)));
                        const double RearAlphaDeg = 0.5 * (
                            FMath::Abs(FMath::RadiansToDegrees(Res.Power.Wheel[2].RelaxAlphaRad)) +
                            FMath::Abs(FMath::RadiansToDegrees(Res.Power.Wheel[3].RelaxAlphaRad)));
                        SumApexAyG += AyG;
                        SumApexSlipDiffDeg += (FrontAlphaDeg - RearAlphaDeg);
                        ++ApexSamples;
                    }
                }
                else
                {
                    const double RearSlip = FMath::Max(
                        FMath::Abs(VS.WheelSlipMeasured[2]), FMath::Abs(VS.WheelSlipMeasured[3]));
                    Row.ExitPeakRearSlip = FMath::Max(Row.ExitPeakRearSlip, RearSlip);
                    const FVector Fwd = Body.R.RotateVector(FVector::ForwardVector);
                    const FVector Right = Body.R.RotateVector(FVector::RightVector);
                    const double BetaDeg = FMath::Abs(FMath::RadiansToDegrees(
                        FMath::Atan2(Body.V | Right, FMath::Max(1.0, FMath::Abs(Body.V | Fwd)))));
                    Row.ExitPeakSideslipDeg = FMath::Max(Row.ExitPeakSideslipDeg, BetaDeg);
                    Row.ExitPeakTcCutPct = FMath::Max(Row.ExitPeakTcCutPct, Res.Power.AssistTcCut * 100.0);
                }
            }

            Row.TurnInYawGainDpsPerDeg = PeakTurnInYawDps / FMath::Max(0.1, Constants::CharSteerStepDeg);
            Row.ApexLatG = (ApexSamples > 0) ? (SumApexAyG / ApexSamples) : 0.0;
            Row.ApexSlipDiffDeg = (ApexSamples > 0) ? (SumApexSlipDiffDeg / ApexSamples) : 0.0;
            OutRows.Add(Row);
        }
    }

    // -------------------------------------------------------------------------
    // Metric 6: 960 Hz Performance, Force Ledger, Unified Wear SSOT & Footprint
    // -------------------------------------------------------------------------
    void AuditPerfAndIntegrity(FPerfAndIntegrityAudit& Out)
    {
        Out = FPerfAndIntegrityAudit{};
        Out.FfbSnapshotBytes = int32(sizeof(FTourFfbSnapshot));
        Out.VehicleStateBytes = int32(sizeof(TourUltra::FVehicleState));
        Out.LegacyCompatBrakesBytes = int32(TourUltra::FVehicleState::LegacyCompatBrakesBytes());

        const auto& HurSpec = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const TourUltra::FVehicleProfile HurProf = TourVehicleRegistry::MakeProfile(HurSpec);

        // 6A. Single-car 960 Hz substep latency (production 60 Hz x 16 substeps) & FForceLedger closure
        {
            TourUltra::FVehicleState VS;
            InitializeGt3AtSpeed(VS, HurProf, 50.0, 4);
            TourContact::FBody Body = MakeGt3Body(HurSpec, HurProf, 50.0);
            TourUltra::FBattery Pack;
            TourContact::FControls C;
            C.Pedal = 0.75f;
            C.Steer = 2.0f;

            constexpr int32 WarmupFrames = 8;
            constexpr int32 MeasureFrames = Constants::PerfMeasureSubsteps / Constants::SubstepsPer60HzFrame;
            for (int32 K = 0; K < WarmupFrames; ++K)
            {
                TourContact::FResult R;
                TourContact::Solve(Body, C, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; },
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    R, &VS);
                Body.Advance(R.Force, R.Torque, Constants::Dt60S);
            }

            TArray<double> StepTimesUs;
            StepTimesUs.Reserve(MeasureFrames);
            double SumUs = 0.0;
            for (int32 K = 0; K < MeasureFrames; ++K)
            {
                TourContact::FResult R;
                const double T0 = FPlatformTime::Seconds();
                TourContact::Solve(Body, C, Pack, Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                    [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; },
                    [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& RSub)
                    {
                        ++Out.LedgerChecks;
                        if (!RSub.Ledger.Validate()) ++Out.LedgerFailures;
                    },
                    R, &VS);
                const double PerSubstepUs = ((FPlatformTime::Seconds() - T0) * 1.e6) / Constants::SubstepsPer60HzFrame;
                StepTimesUs.Add(PerSubstepUs);
                SumUs += PerSubstepUs;
                Body.Advance(R.Force, R.Torque, Constants::Dt60S);
            }
            Out.SingleStepAvgUs = SumUs / FMath::Max(1, StepTimesUs.Num());
            StepTimesUs.Sort();
            const int32 P99Idx = FMath::Clamp(
                FMath::CeilToInt32(0.99 * StepTimesUs.Num()) - 1, 0, StepTimesUs.Num() - 1);
            Out.SingleStepP99Us = StepTimesUs.IsEmpty() ? 0.0 : StepTimesUs[P99Idx];
        }

        // 6B. 12-car 60 Hz parallel batch frame cost (matching production TourContactSim ParallelFor)
        {
            TArray<TourUltra::FVehicleState> States;
            TArray<TourContact::FBody> Bodies;
            TArray<TourUltra::FBattery> Packs;
            States.SetNum(Constants::BatchCarCount);
            Bodies.SetNum(Constants::BatchCarCount);
            Packs.SetNum(Constants::BatchCarCount);
            for (int32 I = 0; I < Constants::BatchCarCount; ++I)
            {
                const ETourVehicleId Id = AllGt3Ids[I % 5];
                const auto& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
                const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
                InitializeGt3AtSpeed(States[I], Prof, 48.0, 4);
                Bodies[I] = MakeGt3Body(Entry, Prof, 48.0);
            }

            TourContact::FControls C;
            C.Pedal = 0.65f;
            C.Steer = 1.5f;
            TArray<int32> PerCarChecks;
            TArray<int32> PerCarFailures;
            PerCarChecks.Init(0, Constants::BatchCarCount);
            PerCarFailures.Init(0, Constants::BatchCarCount);
            const double T0 = FPlatformTime::Seconds();
            for (int32 Frame = 0; Frame < Constants::BatchMeasureFrames; ++Frame)
            {
                ParallelFor(Constants::BatchCarCount, [&](int32 I)
                {
                    TourContact::FResult R;
                    TourContact::Solve(Bodies[I], C, Packs[I], Constants::Dt60S, Constants::SubstepsPer60HzFrame,
                        [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; },
                        [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& RSub)
                        {
                            ++PerCarChecks[I];
                            if (!RSub.Ledger.Validate()) ++PerCarFailures[I];
                        },
                        R, &States[I]);
                    Bodies[I].Advance(R.Force, R.Torque, Constants::Dt60S);
                });
            }
            Out.Batch12CarFrameMs = ((FPlatformTime::Seconds() - T0) * 1.e3) / Constants::BatchMeasureFrames;
            for (int32 I = 0; I < Constants::BatchCarCount; ++I)
            {
                Out.LedgerChecks += PerCarChecks[I];
                Out.LedgerFailures += PerCarFailures[I];
            }
        }

        // 6C. Unified GT3 Tire Wear SSOT check (TS.Wear == Thermal3Zone.MeanZoneWear() to 0 drift)
        {
            TourUltra::FVehicleState VS;
            InitializeGt3AtSpeed(VS, HurProf, 55.0, 4);
            TourUltra::FContact Contacts[4];
            for (int32 I = 0; I < 4; ++I)
            {
                Contacts[I] = TourUltra::FContact{};
                Contacts[I].LoadN = (I < 2) ? 4500.0 : 5200.0;
                Contacts[I].SpeedMps = 55.0;
                Contacts[I].SlipAngleRad = 0.11;
                Contacts[I].CamberRad = (I % 2 == 0) ? 0.055 : -0.055; // negative inward camber
                Contacts[I].Asphalt = true;
                Contacts[I].GripScale = 1.0;
                Contacts[I].MeanGripN = -1.0;
            }
            TourUltra::FBattery Pack;
            for (int32 StepIdx = 0; StepIdx < 960 * 5; ++StepIdx)
            {
                TourUltra::Step(Contacts, 55.0, 0.70, 0.0, Pack, &VS, Constants::Dt960S);
                for (int32 I = 0; I < 4; ++I)
                {
                    const double Diff = FMath::Abs(VS.Tire[I].Wear - VS.Thermal3Zone[I].MeanZoneWear());
                    Out.WearSsotMaxDivergence = FMath::Max(Out.WearSsotMaxDivergence, Diff);
                }
            }
            Out.WearInnerOuterDelta = FMath::Abs(
                VS.Thermal3Zone[0].ZoneWear[0] - VS.Thermal3Zone[0].ZoneWear[2]);
        }
    }
}

FFeelAuditReport RunFullAudit()
{
    FFeelAuditReport R;
    AuditSteeringHonesty(R.SteeringHonesty);
    R.TrailBrakeLinear = AuditTrailBraking(1.0);
    R.TrailBrakeGamepad = AuditTrailBraking(Constants::GamepadDefaultBrakeGamma);
    AuditFfbRichness(R.FfbCars);
    AuditKerbWheelHop(R.KerbHopBaseline);
    AuditGt3Character(R.Gt3Character);
    AuditPerfAndIntegrity(R.PerfAndIntegrity);

    // Build deterministic digest over all physics-derived metrics (excluding wall-clock timings).
    TArray<double> HashVals;
    for (const auto& S : R.SteeringHonesty)
    {
        HashVals.Add(FMath::RoundToDouble(S.SteadyTargetDeg * 1.e4) * 1.e-4);
        HashVals.Add(FMath::RoundToDouble(S.CountersteerUnlockDeg * 1.e4) * 1.e-4);
    }
    HashVals.Add(FMath::RoundToDouble(R.TrailBrakeLinear.DecelAt25PctG * 1.e4) * 1.e-4);
    HashVals.Add(FMath::RoundToDouble(R.TrailBrakeGamepad.DecelAt25PctG * 1.e4) * 1.e-4);
    HashVals.Add(R.TrailBrakeLinear.AbsOnsetPedalPct);
    for (const auto& F : R.FfbCars)
    {
        HashVals.Add(FMath::RoundToDouble(F.PeakTorqueNm * 1.e3) * 1.e-3);
        HashVals.Add(FMath::RoundToDouble(F.ClipRatioPct * 1.e2) * 1.e-2);
    }
    for (const auto& K : R.KerbHopBaseline)
    {
        HashVals.Add(FMath::RoundToDouble(K.LoadRipplePct * 1.e2) * 1.e-2);
        HashVals.Add(FMath::RoundToDouble(K.UnsprungExcursionMm * 1.e2) * 1.e-2);
    }
    for (const auto& C : R.Gt3Character)
    {
        HashVals.Add(FMath::RoundToDouble(C.ApexLatG * 1.e4) * 1.e-4);
        HashVals.Add(FMath::RoundToDouble(C.ApexSlipDiffDeg * 1.e4) * 1.e-4);
    }
    R.DeterministicDigest = TourPhysics::HashDoubles(HashVals.GetData(), HashVals.Num());

    // Gate check across all 6 core criteria
    const bool bSteerOk = (R.SteeringHonesty.Num() == 3)
        && R.SteeringHonesty[0].SteadyTargetDeg > R.SteeringHonesty[2].SteadyTargetDeg
        && R.SteeringHonesty[2].CountersteerUnlockDeg >= R.SteeringHonesty[2].PhysicalLimitDeg * 0.98;
    const bool bTrailOk = R.TrailBrakeLinear.bStrictlyMonotonic && R.TrailBrakeGamepad.bStrictlyMonotonic
        && R.TrailBrakeLinear.LinearityR2 > 0.90 && R.TrailBrakeGamepad.DecelAt10PctG < R.TrailBrakeLinear.DecelAt10PctG;
    bool bFfbOk = (R.FfbCars.Num() == 5);
    for (const auto& F : R.FfbCars)
    {
        bFfbOk = bFfbOk && F.PeakTorqueNm > 4.0 && F.PeakTorqueNm < 30.0 && F.ClipRatioPct < 25.0;
    }
    const bool bKerbOk = (R.KerbHopBaseline.Num() == 2)
        && R.KerbHopBaseline[0].UnsprungExcursionMm > 10.0 && R.KerbHopBaseline[1].UnsprungExcursionMm > 10.0;
    bool bCharOk = (R.Gt3Character.Num() == 5);
    for (const auto& C : R.Gt3Character)
    {
        bCharOk = bCharOk && C.ApexLatG > 1.2 && C.ApexLatG < 2.6 && C.TurnInYawGainDpsPerDeg > 3.0;
    }
    const bool bIntegrityOk = (R.PerfAndIntegrity.LedgerFailures == 0)
        && (R.PerfAndIntegrity.LedgerChecks > 0)
        && (R.PerfAndIntegrity.FfbSnapshotBytes == 64)
        && (R.PerfAndIntegrity.WearSsotMaxDivergence < 1.e-12);
    R.bAllGatesPass = bSteerOk && bTrailOk && bFfbOk && bKerbOk && bCharOk && bIntegrityOk;
    return R;
}

FString FormatHumanReadableReport(const FFeelAuditReport& R)
{
    FString S;
    S += TEXT("=== TourPhysicsFeelAudit (Physics 2.0 Wave 2) ===\n");
    S += FString::Printf(TEXT("AllGatesPass=%d Digest=0x%016llX\n\n"),
        int32(R.bAllGatesPass), (unsigned long long)R.DeterministicDigest);

    S += TEXT("[1] Steering Honesty (Full Stick Raw=1.0, Huracan GT3 Gamepad Filter)\n");
    for (const auto& Row : R.SteeringHonesty)
    {
        S += FString::Printf(
            TEXT("  %3.0f km/h | Static=%.2f deg -> PhysLim=%.2f deg (-%.1f%%) -> HighSpdScale=%.3f (-%.1f%%) -> Steady=%.2f deg (Total -%.1f%%) | 150ms=%.2f deg | CountersteerUnlock=%.2f deg\n"),
            Row.SpeedKph, Row.StaticMaxLockDeg, Row.PhysicalLimitDeg, Row.SpeedEnvelopeCutPct,
            Row.HighSpeedScale, Row.HighSpeedTaperCutPct, Row.SteadyTargetDeg, Row.TotalSteadyCutPct,
            Row.After150msDeg, Row.CountersteerUnlockDeg);
    }

    auto AppendTrail = [&](const TCHAR* Label, const FTrailBrakeCurveReport& T)
    {
        S += FString::Printf(
            TEXT("[2] Trail-Braking (%s, Gamma=%.2f): Monotonic=%d R2=%.4f FirstPressure=%.0f%% ABS_Onset=%.0f%% | 10%%=%.3fg 25%%=%.3fg 35%%=%.3fg\n"),
            Label, T.BrakeGamma, int32(T.bStrictlyMonotonic), T.LinearityR2, T.EffectiveDeadzonePct,
            T.AbsOnsetPedalPct, T.DecelAt10PctG, T.DecelAt25PctG, T.DecelAt35PctG);
    };
    AppendTrail(TEXT("Linear"), R.TrailBrakeLinear);
    AppendTrail(TEXT("Gamepad"), R.TrailBrakeGamepad);

    S += TEXT("[3] 400 Hz FFB Richness & Clipping (190 km/h High-Speed Corner + Kerb)\n");
    for (const auto& F : R.FfbCars)
    {
        S += FString::Printf(
            TEXT("  %-20s | Peak=%.2f Nm Mean=%.2f Nm PeakNorm=%.3f Clip=%.1f%% KerbPeak=%.2f Nm ModalPeak=%.2f Nm SNR=%+.1f dB\n"),
            *F.CarName, F.PeakTorqueNm, F.MeanAbsTorqueNm, F.PeakFfbNorm, F.ClipRatioPct,
            F.KerbChannelPeakNm, F.ModalChannelPeakNm, F.DetailToMainSnrDb);
    }

    S += TEXT("[4] 49.5 mm Serrated Kerb Wheel-Hop Baseline (Wave 1 Pre-2-DOF Reference)\n");
    for (const auto& K : R.KerbHopBaseline)
    {
        S += FString::Printf(
            TEXT("  %3.0f km/h | Static=%.0f N | MF62_Load=[%.0f..%.0f] N (Ripple=%.1f%%, Unload<75%%=%.1f ms) | UnsprungZ=%.1f mm | UnsprungLoad=[%.0f..%.0f] N (Ripple=%.1f%%)\n"),
            K.SpeedKph, K.StaticCornerLoadN, K.MinTireLoadN, K.MaxTireLoadN, K.LoadRipplePct,
            K.UnloadDurationMs, K.UnsprungExcursionMm, K.MinUnsprungLoadN, K.PeakUnsprungLoadN, K.UnsprungRipplePct);
    }

    S += TEXT("[5] 5-Car GT3 Cornering Character (140 km/h Entry, 3.0 deg Steer, 85% Exit Throttle)\n");
    for (const auto& C : R.Gt3Character)
    {
        S += FString::Printf(
            TEXT("  %-20s | TurnInYawGain=%.2f (deg/s)/deg | ApexLat=%.3f g | ApexAlpha(F-R)=%+.2f deg | ExitRearSlip=%.3f Beta=%.2f deg TC=%.1f%%\n"),
            *C.CarName, C.TurnInYawGainDpsPerDeg, C.ApexLatG, C.ApexSlipDiffDeg,
            C.ExitPeakRearSlip, C.ExitPeakSideslipDeg, C.ExitPeakTcCutPct);
    }

    const auto& P = R.PerfAndIntegrity;
    S += FString::Printf(
        TEXT("[6] 960 Hz Perf, Ledger & SSOT Integrity\n")
        TEXT("  SingleStep: avg=%.2f us p99=%.2f us (budget <= %.1f us)\n")
        TEXT("  Batch12Car: %.3f ms/frame (budget < %.1f ms) | ForceLedger: %d checks, %d failures\n")
        TEXT("  WearSSOT: max|TS.Wear-MeanZoneWear|=%.3e InnerOuterDelta=%.5f\n")
        TEXT("  Footprint: sizeof(FTourFfbSnapshot)=%d B | sizeof(FVehicleState)=%d B (LegacyTourBrakes=%d B)\n"),
        P.SingleStepAvgUs, P.SingleStepP99Us, Constants::SingleStepBudgetUs,
        P.Batch12CarFrameMs, Constants::Batch12CarBudgetMs, P.LedgerChecks, P.LedgerFailures,
        P.WearSsotMaxDivergence, P.WearInnerOuterDelta,
        P.FfbSnapshotBytes, P.VehicleStateBytes, P.LegacyCompatBrakesBytes);
    return S;
}
}
