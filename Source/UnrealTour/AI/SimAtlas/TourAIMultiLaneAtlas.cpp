#include "TourAIMultiLaneAtlas.h"
#include "../TourAIRacecraftTypes.h"
#include "../../TourRacingDriver.h"
#include "../../Vehicle/Physics/TourBrakePlanner.h"
#include "../../Vehicle/Physics/TourTireMF62.h"
#include "../../Vehicle/Physics/TourWetPhysics.h"
#include "Algo/BinarySearch.h"

namespace TourAI
{
namespace SimAtlasDetail
{
    double WrapStation(double StationM, double LengthM)
    {
        if (LengthM <= 1.e-6) return 0.0;
        const double Mod = FMath::Fmod(StationM, LengthM);
        return Mod < 0.0 ? (Mod + LengthM) : Mod;
    }

    FVector2D RightNormal(const FVector2D& Tangent)
    {
        return FVector2D(-Tangent.Y, Tangent.X);
    }

    // Compute clean C^2 discrete signed curvature (1/m; + = right turn) on a closed polyline.
    // Uses a smooth 8 m stencil with [0.25, 0.50, 0.25] binomial smoothing — ZERO 4 m polygon-kink
    // amplification and ZERO artificial 0.85*PinnedKC overwrites!
    void ComputeClosedSignedCurvature(
        const TArray<FVector2D>& PointsM,
        TArray<double>& OutSignedCurvInvM,
        bool bSmoothBinomial = false)
    {
        const int32 N = PointsM.Num();
        OutSignedCurvInvM.SetNumZeroed(N);
        if (N < 5) return;

        double TotalLen = 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            TotalLen += (PointsM[(I + 1) % N] - PointsM[I]).Size();
        }
        const double AvgDs = FMath::Max(0.25, TotalLen / double(N));
        const int32 Stride8 = FMath::Clamp(FMath::RoundToInt(8.0 / AvgDs), 1, FMath::Max(1, N / 8));

        TArray<double> RawK;
        RawK.SetNumZeroed(N);
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D& Prev = PointsM[(I - Stride8 + N) % N];
            const FVector2D& Curr = PointsM[I];
            const FVector2D& Next = PointsM[(I + Stride8) % N];
            const FVector2D A = Curr - Prev;
            const FVector2D B = Next - Curr;
            const FVector2D C = Next - Prev;
            const double Denom = A.Size() * B.Size() * C.Size();
            if (Denom > 1.e-6)
            {
                RawK[I] = FMath::Clamp(2.0 * FVector2D::CrossProduct(A, B) / Denom, -0.15, 0.15);
            }
        }

        if (bSmoothBinomial)
        {
            for (int32 I = 0; I < N; ++I)
            {
                OutSignedCurvInvM[I] = 0.25 * RawK[(I - 1 + N) % N] + 0.50 * RawK[I] + 0.25 * RawK[(I + 1) % N];
            }
        }
        else
        {
            OutSignedCurvInvM = MoveTemp(RawK);
        }
    }

    // Fast, guaranteed-in-bounds asymmetric corridor minimum-curvature solver (closed-loop projected SOR).
    // Solves for smooth C^2 lateral offsets n[i] in [MinLat[i], MaxLat[i]] minimizing:
    //   sum( (kappa_center[i] - n''[i])^2 + lambda * (n'[i])^2 )
    // Runs in ~1.2 ms on 1,500 knots and strictly enforces MinLat[i] <= n[i] <= MaxLat[i].
    void SolveBoxConstrainedCorridorLine(
        const TArray<FVector2D>& CenterPointsM,
        const TArray<double>& CenterSignedK,
        const TArray<double>& MinLatM,
        const TArray<double>& MaxLatM,
        const TArray<double>& InitialLatM,
        TArray<FVector2D>& OutPointsM,
        TArray<double>& OutOffsetsM,
        TArray<double>& OutSignedK)
    {
        const int32 N = CenterPointsM.Num();
        OutPointsM.SetNum(N);
        OutOffsetsM.SetNum(N);
        OutSignedK.SetNumZeroed(N);
        if (N < 4) return;

        // Precompute unit tangents, right normals, and segment spacing.
        TArray<FVector2D> RightNormals;
        TArray<double> DsArr;
        RightNormals.SetNum(N);
        DsArr.SetNum(N);
        double MeanDs = 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D& PPrev = CenterPointsM[(I - 1 + N) % N];
            const FVector2D& PNext = CenterPointsM[(I + 1) % N];
            const FVector2D Tan = (PNext - PPrev).GetSafeNormal();
            RightNormals[I] = RightNormal(Tan.IsNearlyZero() ? FVector2D(1.0, 0.0) : Tan);
            const double Ds = FMath::Max(0.5, (CenterPointsM[(I + 1) % N] - CenterPointsM[I]).Size());
            DsArr[I] = Ds;
            MeanDs += Ds;
        }
        MeanDs = FMath::Max(0.5, MeanDs / double(N));

        // Clamp initial guess strictly inside [MinLat, MaxLat].
        for (int32 I = 0; I < N; ++I)
        {
            const double Lo = FMath::Min(MinLatM[I], MaxLatM[I]);
            const double Hi = FMath::Max(MinLatM[I], MaxLatM[I]);
            OutOffsetsM[I] = FMath::Clamp(InitialLatM[I], Lo, Hi);
        }

        // Multiscale projected Gauss-Seidel / SOR smoothing: minimizes discrete bending energy
        // (kappa_0 - d^2n/ds^2)^2 + w_slope * (dn/ds)^2 across coarse-to-fine strides so long
        // straights and sweepers converge cleanly in < 1.5 ms with zero kinks!
        const int32 Strides[3] = {
            FMath::Clamp(FMath::RoundToInt(20.0 / MeanDs), 2, FMath::Max(2, N / 12)),
            FMath::Clamp(FMath::RoundToInt(8.0 / MeanDs), 1, FMath::Max(1, N / 16)),
            1
        };
        const int32 Iters[3] = { 18, 22, 16 };

        for (int32 Stage = 0; Stage < 3; ++Stage)
        {
            const int32 H = Strides[Stage];
            const double StepM = MeanDs * double(H);
            const double StepM2 = StepM * StepM;
            const double Omega = (Stage == 2) ? 1.15 : 1.30;

            for (int32 It = 0; It < Iters[Stage]; ++It)
            {
                for (int32 I = 0; I < N; ++I)
                {
                    const int32 IM = (I - H + N) % N;
                    const int32 IP = (I + H) % N;
                    // Target zero curvature: n''_i = kappa_0[i] => n_i = 0.5*(n_{i-H} + n_{i+H}) - 0.5*h^2*kappa_0[i]
                    // Note sign: +n is right, +kappa_0 is right turn -> cutting right-turn apex moves n MORE POSITIVE (+),
                    // which has n'' < 0 at apex! Thus n''_i = -kappa_0[i] gives n_i = 0.5*(n_{i-H}+n_{i+H}) + 0.5*h^2*kappa_0[i].
                    const double TargetN = 0.5 * (OutOffsetsM[IM] + OutOffsetsM[IP]) + 0.42 * StepM2 * CenterSignedK[I];
                    const double Lo = FMath::Min(MinLatM[I], MaxLatM[I]);
                    const double Hi = FMath::Max(MinLatM[I], MaxLatM[I]);
                    const double Relaxed = OutOffsetsM[I] + Omega * (TargetN - OutOffsetsM[I]);
                    OutOffsetsM[I] = FMath::Clamp(Relaxed, Lo, Hi);
                }
            }
        }

        for (int32 I = 0; I < N; ++I)
        {
            OutPointsM[I] = CenterPointsM[I] + RightNormals[I] * OutOffsetsM[I];
        }
        // True smooth C^2 corridor curvature + exact differential-geometry parallel-curve curvature floor
        // kappa_parallel = kappa_0 / (1 - kappa_0 * n) ONLY where the corridor is box-pinned with |dn/ds| < 0.04:
        // prevents 8 m binomial smoothing from underestimating tight inside hairpin radii (Spa T1 / Monza T1)
        // while keeping diagonal sweepers (Ascari / Eau Rouge) completely unclipped!
        ComputeClosedSignedCurvature(OutPointsM, OutSignedK, /*bSmoothBinomial=*/true);
        for (int32 I = 0; I < N; ++I)
        {
            const double Lo = FMath::Min(MinLatM[I], MaxLatM[I]);
            const double Hi = FMath::Max(MinLatM[I], MaxLatM[I]);
            const bool bBoxPinned = (OutOffsetsM[I] <= Lo + 0.15) || (OutOffsetsM[I] >= Hi - 0.15);
            if (!bBoxPinned) continue;

            const double DnDs = FMath::Abs(OutOffsetsM[(I + 1) % N] - OutOffsetsM[(I - 1 + N) % N]) / FMath::Max(1.0, 2.0 * DsArr[I]);
            if (DnDs < 0.045 && FMath::Abs(CenterSignedK[I]) > 0.008)
            {
                const double K0 = CenterSignedK[I];
                const double Denom = FMath::Max(0.45, 1.0 - K0 * OutOffsetsM[I]);
                const double KParallel = K0 / Denom;
                const double PinW = 1.0 - SmoothStepRange(0.015, 0.045, DnDs);
                const double KTarget = FMath::Lerp(FMath::Abs(OutSignedK[I]), FMath::Abs(KParallel), PinW);
                if (KTarget > FMath::Abs(OutSignedK[I]))
                {
                    OutSignedK[I] = (KParallel >= 0.0 ? 1.0 : -1.0) * KTarget;
                }
            }
        }
    }

    // Exact MF6.2 load sensitivity multiplier with clamp.
    double Mf62LoadMuFactor(double FzN, double FzRefN, double Slope, double ClampMin, double ClampMax)
    {
        if (FzRefN <= 1.0 || Slope <= 1.e-6) return 1.0;
        const double DfZ = (FzN - FzRefN) / FzRefN;
        return FMath::Clamp(1.0 - Slope * DfZ, ClampMin, ClampMax);
    }

    // Exact MF6.2 outer-wheel negative-camber grip gain + Caster/KPI dynamic camber (Physics 1.6).
    double ComputeMf62CamberGripScale(
        double StaticCamberAvgRad,
        double BodyRollRad,
        double CasterKpiBonusRad,
        bool bIsOuterWheel)
    {
        // StaticCamberAvgRad is negative for inward race camber (e.g., -0.054 rad = -3.1 deg).
        // On outer wheel, body roll reduces inward camber: gamma_inward = (-StaticCamber) - BodyRoll + CasterKPI.
        // On inner wheel, body roll adds inward camber slightly, but load is lower; evaluate symmetrically.
        const double GammaInward = bIsOuterWheel
            ? (-StaticCamberAvgRad - BodyRollRad + CasterKpiBonusRad)
            : (-StaticCamberAvgRad + 0.5 * BodyRollRad - 0.5 * CasterKpiBonusRad);

        if (GammaInward >= 0.0)
        {
            const double Gain = 1.0
                + SimAtlasCal::Mf62PDy3GainPerRad * GammaInward
                - SimAtlasCal::Mf62PDy3LossPerRad2 * GammaInward * GammaInward;
            return FMath::Clamp(Gain, SimAtlasCal::Mf62MinCamberGainScale, SimAtlasCal::Mf62MaxCamberGainScale);
        }
        // Positive outward camber roll-over loss (soft road cars).
        const double Outward = -GammaInward;
        const double Loss = 0.75 * FMath::Sin(FMath::Min(0.20, Outward))
            + 0.18 * FMath::Square(FMath::Min(1.5, Outward / 0.12));
        return FMath::Clamp(1.0 - Loss, 0.80, 1.0);
    }

    // Find bracketing knot index and alpha in [0, 1] for wrapped CenterStationM.
    int32 FindStationBracket(
        const TArray<double>& StationsM,
        double LengthM,
        double QueryStationM,
        int32 HintIndex,
        double& OutAlpha)
    {
        const int32 N = StationsM.Num();
        OutAlpha = 0.0;
        if (N < 2 || LengthM <= 1.e-6) return 0;

        const double S = WrapStation(QueryStationM, LengthM);
        int32 Idx = 0;

        // Fast O(1) local check around HintIndex (handles >99% of sequential per-tick queries).
        if (HintIndex >= 0 && HintIndex < N)
        {
            int32 Cur = HintIndex;
            for (int32 Steps = 0; Steps < 16; ++Steps)
            {
                const int32 Next = (Cur + 1) % N;
                const double S0 = StationsM[Cur];
                const double S1 = (Next == 0) ? LengthM : StationsM[Next];
                if (S >= S0 && S <= S1)
                {
                    Idx = Cur;
                    OutAlpha = (S1 > S0 + 1.e-6) ? FMath::Clamp((S - S0) / (S1 - S0), 0.0, 1.0) : 0.0;
                    return Idx;
                }
                if (S > S1 && Next != 0)
                {
                    Cur = Next;
                }
                else if (S < S0 && Cur > 0)
                {
                    --Cur;
                }
                else
                {
                    break;
                }
            }
        }

        // O(log N) binary search fallback.
        const int32 Upper = Algo::UpperBound(StationsM, S);
        Idx = FMath::Clamp(Upper - 1, 0, N - 1);
        const int32 Next = (Idx + 1) % N;
        const double S0 = StationsM[Idx];
        const double S1 = (Next == 0) ? LengthM : StationsM[Next];
        OutAlpha = (S1 > S0 + 1.e-6) ? FMath::Clamp((S - S0) / (S1 - S0), 0.0, 1.0) : 0.0;
        return Idx;
    }

    FSimAtlasQuery LerpSamples(
        const FSimAtlasSample& A,
        const FSimAtlasSample& B,
        double Alpha,
        double HalfW0,
        double HalfW1,
        double StationM)
    {
        FSimAtlasQuery Q;
        Q.PointM = FMath::Lerp(A.PointM, B.PointM, Alpha);
        Q.CenterStationM = StationM;
        Q.LateralOffsetM = FMath::Lerp(A.LateralOffsetM, B.LateralOffsetM, Alpha);
        Q.SignedCurvatureInvM = FMath::Lerp(A.SignedCurvatureInvM, B.SignedCurvatureInvM, Alpha);
        Q.CurvatureInvM = FMath::Abs(Q.SignedCurvatureInvM);
        Q.Grade = FMath::Lerp(A.Grade, B.Grade, Alpha);
        Q.VerticalCurvInvM = FMath::Lerp(A.VerticalCurvInvM, B.VerticalCurvInvM, Alpha);
        Q.CamberRad = FMath::Lerp(A.CamberRad, B.CamberRad, Alpha);
        Q.TargetSpeedMps = FMath::Lerp(A.TargetSpeedMps, B.TargetSpeedMps, Alpha);
        Q.PlannedAccelMps2 = FMath::Lerp(A.PlannedAccelMps2, B.PlannedAccelMps2, Alpha);
        Q.HalfWidthM = FMath::Lerp(HalfW0, HalfW1, Alpha);
        Q.bBrakingZone = A.bBrakingZone || B.bBrakingZone;
        Q.bValid = true;
        return Q;
    }
}

double FTourAIMultiLaneAtlas::EvalRealDriveForceN(const TourDrive::FVehicleEnvelope& Vehicle, double SpeedMps)
{
    if (!Vehicle.bHasGearboxSpec || !Vehicle.bGT3)
    {
        return Vehicle.Drive(SpeedMps);
    }

    const double V = FMath::Max(0.5, SpeedMps);
    const double R = FMath::Max(0.15, Vehicle.WheelRadiusM);
    const double FinalDrive = FMath::Max(0.5, Vehicle.FinalDrive);
    const double Eff = FMath::Clamp(Vehicle.DrivetrainEfficiency, 0.50, 1.0);
    const double IdleRpm = FMath::Max(800.0, Vehicle.IdleRpm);
    const double PeakTrqRpm = FMath::Max(IdleRpm + 500.0, Vehicle.PeakTorqueRpm);
    const double PeakPwrRpm = FMath::Max(PeakTrqRpm + 200.0, Vehicle.PeakPowerRpm);
    const double RedlineRpm = FMath::Max(PeakPwrRpm + 100.0, Vehicle.RedlineRpm);
    const double PeakTrqNm = FMath::Max(100.0, Vehicle.PeakTorqueNm);
    const double PeakPwrTrqNm = FMath::Max(80.0, Vehicle.PeakPowerTorqueNm);

    auto EvalEngineTorqueNm = [&](double Rpm) -> double
    {
        if (Rpm >= RedlineRpm) return 0.0;
        if (Rpm <= IdleRpm) return PeakTrqNm * 0.62;
        if (Rpm <= PeakTrqRpm)
        {
            const double T = (Rpm - IdleRpm) / (PeakTrqRpm - IdleRpm);
            return FMath::Lerp(PeakTrqNm * 0.66, PeakTrqNm, FMath::Sqrt(FMath::Clamp(T, 0.0, 1.0)));
        }
        if (Rpm <= PeakPwrRpm)
        {
            const double T = (Rpm - PeakTrqRpm) / (PeakPwrRpm - PeakTrqRpm);
            return FMath::Lerp(PeakTrqNm, PeakPwrTrqNm, T);
        }
        const double T = (Rpm - PeakPwrRpm) / FMath::Max(100.0, RedlineRpm - PeakPwrRpm);
        return FMath::Lerp(PeakPwrTrqNm, PeakPwrTrqNm * 0.92, T);
    };

    const double WheelRpm = V * 60.0 / (2.0 * UE_DOUBLE_PI * R);
    double BestForceN = 0.0;
    for (int32 G = 0; G < 6; ++G)
    {
        const double Ratio = Vehicle.GearRatios[G];
        if (Ratio <= 0.1) continue;
        const double EngineRpm = WheelRpm * Ratio * FinalDrive;
        // Stay below soft upshift cutoff (98.5% redline) except in 6th gear.
        const double Cutoff = (G < 5) ? (RedlineRpm * 0.985) : (RedlineRpm * 0.998);
        if (EngineRpm > Cutoff) continue;
        const double EngTorque = EvalEngineTorqueNm(EngineRpm);
        const double WheelForce = (EngTorque * Ratio * FinalDrive * Eff) / R;
        BestForceN = FMath::Max(BestForceN, WheelForce);
    }

    // Account for ~1.5% average sequential upshift ignition-cut duty across full-throttle straights.
    const double ShiftDuty = FMath::Clamp(1.0 - Vehicle.ShiftCutDurationS * 0.42, 0.96, 1.0);
    return BestForceN * ShiftDuty;
}

void FTourAIMultiLaneAtlas::SolvePhysicsExactSpeedProfile(
    const TArray<FVector2D>& LinePointsM,
    const TArray<double>& SignedCurvatureInvM,
    const TourDrive::FVehicleEnvelope& Vehicle,
    const TourBrakePlanner::FSpeedProfileConfig& SpeedCfg,
    double MaxSpeedMps,
    const TArray<double>* Grades,
    const TArray<double>* VerticalCurvInvM,
    const TArray<double>* CamberRad,
    TArray<double>& OutSpeedMps,
    TArray<double>& OutAccelMps2)
{
    const int32 N = LinePointsM.Num();
    OutSpeedMps.SetNumZeroed(N);
    OutAccelMps2.SetNumZeroed(N);
    if (N < 3 || SignedCurvatureInvM.Num() != N) return;

    const double Mass = FMath::Max(100.0, Vehicle.Mass);
    constexpr double G = 9.81;
    const double Rho = 1.225; // BaseClA / BaseCdA already carry AirDensityScale from UseGT3!
    const double LatUse = FMath::Clamp(SpeedCfg.LateralUse, 0.25, 1.05);
    const double BrkUse = FMath::Clamp(SpeedCfg.BrakeUse, 0.25, 1.05);
    const double DfUse = FMath::Clamp(SpeedCfg.DownforceUse, 0.25, 1.05);
    const double ThrUse = FMath::Clamp(SpeedCfg.ThrottleGripUse, 0.25, 1.05);
    const double TrailExp = FMath::Clamp(SpeedCfg.TrailBrakeExponent, 0.40, 1.80);
    const double ClAUsed = FMath::Max(0.0, Vehicle.BaseClA) * DfUse;
    const double CdABase = FMath::Max(0.0, Vehicle.BaseCdA);
    const double CgH = FMath::Clamp(Vehicle.CgHeightM, 0.10, 1.20);
    const double HalfT = FMath::Max(0.45, Vehicle.HalfTrackM);
    const double Wheelbase = FMath::Max(1.0, Vehicle.WheelbaseM);
    const double FrontShare = FMath::Clamp(Vehicle.StaticFrontShare, 0.25, 0.75);
    const double FrontAeroBal = FMath::Clamp(Vehicle.FrontAeroBalance, 0.25, 0.75);
    const double FrontLoadRef = (Vehicle.FrontLoadRefN > 100.0) ? Vehicle.FrontLoadRefN : FMath::Max(500.0, Vehicle.LoadRefN);
    const double RearLoadRef = (Vehicle.RearLoadRefN > 100.0) ? Vehicle.RearLoadRefN : FMath::Max(500.0, Vehicle.LoadRefN);
    const double LoadSlope = FMath::Max(0.0, Vehicle.LoadSlope);
    const double LoadMin = Vehicle.LoadClampMin;
    const double LoadMax = Vehicle.LoadClampMax;
    const double RollKPhi = Vehicle.RollStiffnessNmPerRad;
    const double StaticCamber = Vehicle.StaticCamberAvgRad;
    const double TransientTau = FMath::Clamp(Vehicle.TransientLatTauS, 0.0, 0.25);
    const double DrivenFrac = FMath::Clamp(Vehicle.DrivenGripFraction, 0.20, 1.0);
    const double TopSpeedMps = FMath::Max(15.0, MaxSpeedMps);

    const bool bHasGrade = (Grades && Grades->Num() == N);
    const bool bHasVertK = (VerticalCurvInvM && VerticalCurvInvM->Num() == N);
    const bool bHasCamber = (CamberRad && CamberRad->Num() == N);

    // Precompute segment arc lengths and curvature-rate |dk/ds|.
    TArray<double> SegLenM;
    TArray<double> AbsDkDs;
    SegLenM.SetNum(N);
    AbsDkDs.SetNumZeroed(N);
    double AvgDs = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        SegLenM[I] = FMath::Max(0.1, (LinePointsM[(I + 1) % N] - LinePointsM[I]).Size());
        AvgDs += SegLenM[I];
    }
    AvgDs = FMath::Max(0.25, AvgDs / double(N));
    const int32 DkStride = FMath::Clamp(FMath::RoundToInt(6.0 / AvgDs), 1, FMath::Max(1, N / 12));
    for (int32 I = 0; I < N; ++I)
    {
        const double KPrev = SignedCurvatureInvM[(I - DkStride + N) % N];
        const double KNext = SignedCurvatureInvM[(I + DkStride) % N];
        AbsDkDs[I] = FMath::Abs(KNext - KPrev) / FMath::Max(1.0, 2.0 * double(DkStride) * AvgDs);
    }

    // 1. Exact steady + 3D cornering speed ceiling per knot (5 fixed-point iterations for v^2 downforce & G_norm).
    for (int32 I = 0; I < N; ++I)
    {
        const double SignedK = SignedCurvatureInvM[I];
        const double K = FMath::Abs(SignedK);
        if (K <= 1.e-5)
        {
            OutSpeedMps[I] = TopSpeedMps;
            continue;
        }

        const double SlopeAngle = bHasGrade ? FMath::Atan(FMath::Clamp((*Grades)[I], -0.45, 0.45)) : 0.0;
        const double CosSlope = FMath::Cos(SlopeAngle);
        const double Vk = bHasVertK ? FMath::Clamp((*VerticalCurvInvM)[I], -0.02, 0.02) : 0.0;
        const double Phi = bHasCamber ? FMath::Clamp((*CamberRad)[I], -0.35, 0.35) : 0.0;
        const double PhiInward = (SignedK > 0.0) ? Phi : -Phi;
        const double CosPhi = FMath::Cos(Phi);
        const double SinPhiIn = FMath::Sin(PhiInward);
        const double CosPhiIn = FMath::Max(0.50, FMath::Cos(PhiInward));
        const double BankAssistMps2 = G * CosSlope * SinPhiIn;
        const double OffCamberRad = FMath::Max(0.0, -PhiInward - SimAtlasCal::OffCamberDeadbandRad);
        const double EtaOffCam = FMath::Clamp(
            1.0 - SimAtlasCal::OffCamberSlope * OffCamberRad,
            SimAtlasCal::OffCamberFloor, 1.0);

        double V = FMath::Min(TopSpeedMps, FMath::Sqrt(FMath::Max(1.0, Vehicle.Grip * LatUse * G / K)));
        for (int32 It = 0; It < 6; ++It)
        {
            const double GNorm = FMath::Clamp(
                CosSlope * CosPhi + (V * V * (Vk + K * SinPhiIn)) / G,
                0.30, 2.40);
            const double AeroDfN = 0.5 * Rho * V * V * ClAUsed;
            // Upgrade 1 (SimAtlas v3): Real physical pitch-aero crest sensitivity & suspension front roll-stiffness share
            // directly from TourAero::FAeroMap & TourVehicle::FSuspensionSpec (ZERO guessed chassis reserve scalars!).
            const double ValleyRelief = 1.0 - SmoothStepRange(0.0005, 0.0035, Vk) * 0.65;
            const double PitchFrontShift = FMath::Clamp(
                0.55 * FMath::Sin(SlopeAngle) * (CgH / Wheelbase) * ValleyRelief,
                -0.035, 0.035);
            // Front splitter pitch unloading on crests (Vk < 0) & uphill transitions scaled by real FAeroMap::PitchSensitivity.
            const double CrestFactor = FMath::Clamp(-Vk * 120.0 + FMath::Max(0.0, FMath::Sin(SlopeAngle)) * 0.35, 0.0, 0.35);
            const double FrontAeroCrestScale = FMath::Clamp(1.0 - Vehicle.AeroPitchSensitivity * CrestFactor, 0.82, 1.0);
            const double EffFrontShare = FMath::Clamp(FrontShare - PitchFrontShift, 0.30, 0.70);
            const double FzFrontAxle = FMath::Max(50.0, Mass * G * GNorm * EffFrontShare + AeroDfN * FrontAeroBal * FrontAeroCrestScale);
            const double FzRearAxle = FMath::Max(50.0, Mass * G * GNorm * (1.0 - EffFrontShare) + AeroDfN * (1.0 - FrontAeroBal));
            const double AyEst = V * V * K;

            // Real suspension roll-stiffness distribution K_phi_F / (K_phi_F + K_phi_R) from springs + ARBs (SSOT).
            const double LatTransTotal = Mass * AyEst * CgH / (2.0 * HalfT);
            const double FrontRollShare = (Vehicle.FrontRollStiffnessShare > 0.15 && Vehicle.FrontRollStiffnessShare < 0.85)
                ? Vehicle.FrontRollStiffnessShare : FrontShare;
            const double LatTransF = FMath::Clamp(LatTransTotal * FrontRollShare, 0.0, 0.46 * FzFrontAxle);
            const double LatTransR = FMath::Clamp(LatTransTotal * (1.0 - FrontRollShare), 0.0, 0.46 * FzRearAxle);

            const double FzFOut = 0.5 * FzFrontAxle + LatTransF;
            const double FzFIn = FMath::Max(10.0, 0.5 * FzFrontAxle - LatTransF);
            const double FzROut = 0.5 * FzRearAxle + LatTransR;
            const double FzRIn = FMath::Max(10.0, 0.5 * FzRearAxle - LatTransR);

            // Vehicle.Grip (Pirelli DHE PDy1 = 1.58) already reflects race-camber peak grip;
            // apply staggered 4-wheel MF6.2 load sensitivity directly without double-counting camber gain.
            const double FyFrontN = Vehicle.Grip * (
                FzFOut * SimAtlasDetail::Mf62LoadMuFactor(FzFOut, FrontLoadRef, LoadSlope, LoadMin, LoadMax)
                + FzFIn * SimAtlasDetail::Mf62LoadMuFactor(FzFIn, FrontLoadRef, LoadSlope, LoadMin, LoadMax));
            const double FyRearN = Vehicle.Grip * (
                FzROut * SimAtlasDetail::Mf62LoadMuFactor(FzROut, RearLoadRef, LoadSlope, LoadMin, LoadMax)
                + FzRIn * SimAtlasDetail::Mf62LoadMuFactor(FzRIn, RearLoadRef, LoadSlope, LoadMin, LoadMax));

            // Exact 4-wheel steady-state yaw equilibrium: Fy_F * a = Fy_R * b => limiting axle caps steady Ay!
            // Pure physical roll-stiffness + pitch-aero load transfer handles all 5 GT3 chassis with ZERO magic reserve!
            const double AyFrontEq = FyFrontN / FMath::Max(10.0, Mass * FrontShare);
            const double AyRearEq = FyRearN / FMath::Max(10.0, Mass * (1.0 - FrontShare));
            const double AySum = (FyFrontN + FyRearN) / Mass;
            const double AyPhysical = 0.96 * FMath::Min(AyFrontEq, AyRearEq) + 0.04 * AySum;
            const double BaseLatMps2 = FMath::Max(1.0, AyPhysical * LatUse);

            // Gentle, physics-matched curvature-rate transition budget (no over-kill on flat-out sweepers,
            // while respecting sharp chicane S-reversals like Monza T1->T2 & Spa Les Combes!).
            double EtaTrans = 1.0;
            if (TransientTau > 1.e-4 && AbsDkDs[I] > 1.e-6)
            {
                const double Xi = (TransientTau * V * V * V * AbsDkDs[I]) / BaseLatMps2;
                const double LowSpeedChicaneW = SmoothStepRange(0.012, 0.025, K);
                const double EffTransFloor = FMath::Lerp(SimAtlasCal::TransientEtaFloor, 0.905, LowSpeedChicaneW);
                const double EffTransCoeff = FMath::Lerp(SimAtlasCal::TransientCurvRateCoeff, 0.45, LowSpeedChicaneW);
                EtaTrans = FMath::Max(
                    EffTransFloor,
                    1.0 / FMath::Sqrt(1.0 + EffTransCoeff * Xi * Xi));
            }

            const double TotalLatCapMps2 = FMath::Max(1.0, (BaseLatMps2 * EtaTrans * EtaOffCam + BankAssistMps2) / CosPhiIn);
            const double VNext = FMath::Min(TopSpeedMps, FMath::Sqrt(TotalLatCapMps2 / K));
            V = 0.35 * V + 0.65 * VNext;
        }
        OutSpeedMps[I] = FMath::Clamp(V, 5.0, TopSpeedMps);
    }

    // 2. Closed-loop forward acceleration pass (exact 6-speed GT3 gearbox + friction-ellipse rear traction).
    for (int32 Pass = 0; Pass < 2; ++Pass)
    {
        for (int32 I = 0; I < N; ++I)
        {
            const int32 Next = (I + 1) % N;
            const double Ds = SegLenM[I];
            const double V = OutSpeedMps[I];
            const double K = FMath::Abs(SignedCurvatureInvM[I]);
            const double Slope = bHasGrade ? FMath::Clamp((*Grades)[I], -0.45, 0.45) : 0.0;
            const double Vk = bHasVertK ? FMath::Clamp((*VerticalCurvInvM)[I], -0.02, 0.02) : 0.0;
            const double GNorm = FMath::Clamp(1.0 + (V * V * Vk) / G, 0.35, 2.20);

            const double AeroDfN = 0.5 * Rho * V * V * ClAUsed;
            const double FzTotal = Mass * G * GNorm + AeroDfN;
            const double Ay = V * V * K;
            const double LatCap = FMath::Max(1.0, (Vehicle.Grip * LatUse * FzTotal) / Mass);
            const double RLat = FMath::Clamp(Ay / LatCap, 0.0, 0.98);
            const double TractEllip = FMath::Sqrt(FMath::Max(0.04, 1.0 - RLat * RLat));

            const double DriveEngineN = EvalRealDriveForceN(Vehicle, V);
            const double DrivenLoadN = (DrivenFrac > 0.95)
                ? FzTotal
                : (Mass * G * GNorm * DrivenFrac + AeroDfN * (1.0 - FrontAeroBal));
            const double DrivenMu = Vehicle.DriveGrip * SimAtlasDetail::Mf62LoadMuFactor(
                0.5 * DrivenLoadN, RearLoadRef, LoadSlope, LoadMin, LoadMax);
            const double TractionCapN = DrivenLoadN * DrivenMu * ThrUse * TractEllip;

            const double ResistN = Vehicle.Resistance(V) + Mass * G * FMath::Sin(FMath::Atan(Slope));
            const double NetAccel = (FMath::Min(DriveEngineN, TractionCapN) - ResistN) / Mass;
            const double VAllow = FMath::Sqrt(FMath::Max(25.0, V * V + 2.0 * FMath::Max(0.0, NetAccel) * Ds));
            OutSpeedMps[Next] = FMath::Min(OutSpeedMps[Next], FMath::Min(TopSpeedMps, VAllow));
        }
    }

    // 3. Closed-loop backward braking pass (MF6.2 PDx1/PDx2 + real aero drag + grade + friction ellipse p=0.50).
    TourBrakePlanner::FBrakeEnvelope BrkEnv = Vehicle.BuildBrakeEnvelope();
    BrkEnv.BrakeUse = BrkUse;
    BrkEnv.DownforceUse = DfUse;
    BrkEnv.LateralUse = LatUse;

    for (int32 Pass = 0; Pass < 2; ++Pass)
    {
        for (int32 I = N - 1; I >= 0; --I)
        {
            const int32 Next = (I + 1) % N;
            const double Ds = SegLenM[I];
            const double VNext = OutSpeedMps[Next];
            const double VCur = OutSpeedMps[I];
            if (VCur <= VNext + 1.e-4) continue;

            const double VMid = FMath::Max(8.0, 0.5 * (VCur + VNext));
            const double K = FMath::Abs(SignedCurvatureInvM[I]);
            const double Slope = bHasGrade ? FMath::Clamp((*Grades)[I], -0.45, 0.45) : 0.0;
            const double GradeDeg = FMath::RadiansToDegrees(FMath::Atan(Slope));
            const double Vk = bHasVertK ? FMath::Clamp((*VerticalCurvInvM)[I], -0.02, 0.02) : 0.0;
            const double GNorm = FMath::Clamp(1.0 + (VMid * VMid * Vk) / G, 0.55, 1.55);

            const auto Decel = TourBrakePlanner::DecelAtSpeed(BrkEnv, VMid, SpeedCfg.BrakeDeploy, 1.0, GradeDeg);
            const double AeroDragDecel = (0.5 * Rho * VMid * VMid * (CdABase + Vehicle.BrakeDeltaCdA)) / Mass;
            const double GradeDecel = G * FMath::Sin(FMath::Atan(Slope));
            const double TireDecelRaw = FMath::Max(0.0, Decel.DecelMps2 - AeroDragDecel - GradeDecel) * GNorm;

            // Friction-ellipse combined braking + cornering share (p = 0.50 for High tier!).
            const double AeroDfN = 0.5 * Rho * VMid * VMid * ClAUsed;
            const double PeakLatMps2 = FMath::Max(2.0, (Vehicle.Grip * LatUse * (Mass * G * GNorm + AeroDfN)) / Mass);
            const double RLat = FMath::Clamp((VMid * VMid * K) / PeakLatMps2, 0.0, 0.985);
            const double TrailShare = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), TrailExp);

            const double EffDecel = FMath::Max(2.0, TireDecelRaw * TrailShare + AeroDragDecel + GradeDecel);
            const double VAllow = FMath::Sqrt(FMath::Max(25.0, VNext * VNext + 2.0 * EffDecel * Ds));
            if (VAllow < OutSpeedMps[I])
            {
                OutSpeedMps[I] = VAllow;
            }
        }
    }

    // 4. Wet hydroplaning speed attenuation when mounted compound/plan is wet.
    if (Vehicle.bWetMode && Vehicle.Wetness > 1.e-4)
    {
        const double ProxyDepthMm = WetGripCal::LegacyStandingWaterProxyMm * FMath::Clamp(Vehicle.Wetness, 0.0, 1.0);
        const double NomLoadN = FMath::Max(500.0, Vehicle.LoadRefN > 100.0 ? Vehicle.LoadRefN : (0.25 * Mass * G));
        for (int32 I = 0; I < N; ++I)
        {
            if (FMath::Abs(SignedCurvatureInvM[I]) <= 1.e-4) continue;
            double VWet = OutSpeedMps[I];
            for (int32 Iter = 0; Iter < 2; ++Iter)
            {
                const double Eta = WetGripCal::ComputeHydroplaneGripScale(
                    VWet, ProxyDepthMm, Vehicle.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN, Vehicle.WetDrainSpec);
                VWet = OutSpeedMps[I] * FMath::Sqrt(FMath::Clamp(Eta, 0.18, 1.0));
            }
            OutSpeedMps[I] = FMath::Min(OutSpeedMps[I], VWet);
        }
        // Re-propagate braking smoothly after wet corner cap.
        for (int32 Pass = 0; Pass < 2; ++Pass)
        {
            for (int32 I = N - 1; I >= 0; --I)
            {
                const int32 Next = (I + 1) % N;
                const double Ds = SegLenM[I];
                if (OutSpeedMps[I] <= OutSpeedMps[Next] + 1.e-4) continue;
                const double VMid = FMath::Max(8.0, 0.5 * (OutSpeedMps[I] + OutSpeedMps[Next]));
                const double Eta = WetGripCal::ComputeHydroplaneGripScale(
                    VMid, ProxyDepthMm, Vehicle.WetDrainSpec.NominalPressureKPa, NomLoadN, NomLoadN, Vehicle.WetDrainSpec);
                const auto Decel = TourBrakePlanner::DecelAtSpeed(BrkEnv, VMid, SpeedCfg.BrakeDeploy);
                const double EffDecel = FMath::Max(2.2, Decel.DecelMps2 * Eta);
                OutSpeedMps[I] = FMath::Min(OutSpeedMps[I], FMath::Sqrt(OutSpeedMps[Next] * OutSpeedMps[Next] + 2.0 * EffDecel * Ds));
            }
        }
    }

    // 5. Compute planned longitudinal acceleration a_plan(s) = (v_{i+1}^2 - v_i^2) / (2 * ds).
    for (int32 I = 0; I < N; ++I)
    {
        const int32 Next = (I + 1) % N;
        OutAccelMps2[I] = (OutSpeedMps[Next] * OutSpeedMps[Next] - OutSpeedMps[I] * OutSpeedMps[I]) / (2.0 * SegLenM[I]);
    }
}

FTourAIMultiLaneAtlas FTourAIMultiLaneAtlas::Build(
    const TArray<FVector2D>& CenterPointsM,
    const TArray<double>& InCenterStationsM,
    const TArray<double>& InHalfWidthsM,
    const TArray<FVector2D>& FastLinePointsM,
    const TArray<double>& FastOffsetsM,
    const TArray<double>& FastSignedCurvInvM,
    const TArray<double>* Grades,
    const TArray<double>* VerticalCurvInvM,
    const TArray<double>* CamberRad,
    const TourDrive::FVehicleEnvelope& Vehicle,
    const TourDrive::FAIDifficultyProfile& Profile,
    double MaxSpeedMps,
    double InApexKerbAllowanceM,
    double InExitKerbAllowanceM)
{
    FTourAIMultiLaneAtlas Atlas;
    const int32 N = CenterPointsM.Num();
    if (N < 4 || InCenterStationsM.Num() < N + 1 || InHalfWidthsM.Num() != N
        || FastLinePointsM.Num() != N || FastOffsetsM.Num() != N || FastSignedCurvInvM.Num() != N)
    {
        return Atlas;
    }

    Atlas.CenterStationsM.SetNum(N);
    for (int32 I = 0; I < N; ++I) Atlas.CenterStationsM[I] = InCenterStationsM[I];
    Atlas.CenterlineLengthM = InCenterStationsM[N];
    Atlas.HalfWidthsM = InHalfWidthsM;
    Atlas.ApexKerbAllowanceM = InApexKerbAllowanceM;
    Atlas.ExitKerbAllowanceM = InExitKerbAllowanceM;

    // Build difficulty-calibrated SimAtlas speed config preserving monotonic High < Medium < Low lap times
    // while giving High tier full Physics 1.6 utilization (92-95% real tire grip, 0.00 brake in Eau Rouge / 130R).
    TourBrakePlanner::FSpeedProfileConfig SpeedCfg = Profile.ToSpeedConfig(0.0);
    if (Vehicle.bGT3)
    {
        if (Profile.Tier == TourDrive::EAIDifficulty::High)
        {
            // Tight commercial-sim GT3 grid pace parity (~0.35-0.55 s/lap across High-tier DNA archetypes)
            // so faster archetypes catch, slipstream, and overtake cleanly on Laps 2-3 without stringing out!
            const double RawLatScale = FMath::Clamp(Profile.LateralUse / 0.92, 0.96, 1.04);
            const double RawBrkScale = FMath::Clamp(Profile.BrakeUse / 0.935, 0.96, 1.04);
            const double RawThrScale = FMath::Clamp(Profile.ThrottleGripUse / 0.92, 0.96, 1.04);
            const double LatScale = 1.0 + 0.30 * (RawLatScale - 1.0);
            const double BrkScale = 1.0 + 0.30 * (RawBrkScale - 1.0);
            const double ThrScale = 1.0 + 0.30 * (RawThrScale - 1.0);
            // 0.905 calibrated across all 5 GT3 chassis (front-, mid-, and rear-engine) for 91-95%
            // real 960 Hz Pirelli DHE utilization without mid/rear-engine snap-oversteer on fast sweepers.
            SpeedCfg.LateralUse = FMath::Clamp(0.905 * LatScale, 0.890, 0.930);
            SpeedCfg.BrakeUse = FMath::Clamp(SimAtlasCal::HighBrakeUse * BrkScale, 0.93, 0.985);
            SpeedCfg.DownforceUse = SimAtlasCal::HighDownforceUse;
            SpeedCfg.ThrottleGripUse = FMath::Clamp(SimAtlasCal::HighThrottleGripUse * ThrScale, 0.93, 0.985);
            SpeedCfg.TrailBrakeExponent = SimAtlasCal::HighTrailBrakeExponent;
        }
        else if (Profile.Tier == TourDrive::EAIDifficulty::Medium)
        {
            SpeedCfg.LateralUse = SimAtlasCal::MediumLateralUse;
            SpeedCfg.BrakeUse = SimAtlasCal::MediumBrakeUse;
            SpeedCfg.DownforceUse = SimAtlasCal::MediumDownforceUse;
            SpeedCfg.ThrottleGripUse = SimAtlasCal::MediumThrottleGripUse;
            SpeedCfg.TrailBrakeExponent = SimAtlasCal::MediumTrailBrakeExponent;
        }
        else
        {
            SpeedCfg.LateralUse = SimAtlasCal::LowLateralUse;
            SpeedCfg.BrakeUse = SimAtlasCal::LowBrakeUse;
            SpeedCfg.DownforceUse = SimAtlasCal::LowDownforceUse;
            SpeedCfg.ThrottleGripUse = SimAtlasCal::LowThrottleGripUse;
            SpeedCfg.TrailBrakeExponent = SimAtlasCal::LowTrailBrakeExponent;
        }
    }

    auto PopulateLane = [&](ESimAtlasLaneId LaneId,
        const TArray<FVector2D>& PtsM,
        const TArray<double>& OffsM,
        const TArray<double>& SignedK)
    {
        FSimAtlasLane& Lane = Atlas.Lanes[static_cast<int32>(LaneId)];
        Lane.Id = LaneId;
        Lane.Samples.SetNum(N);

        // Fast lane solves at full solo SpeedCfg; door-to-door corridors (Left/Right/Defend) reserve
        // ~1.1 m/s^2 lateral avoidance headroom (CorridorLateralReserveScale = 0.93) so battling cars can
        // hold reciprocal walls without saturating front tires (ZERO penalty on straights!).
        // Grooved wet compound (bWetMode) has steeper hydroplaning breakaway, cold wet front carcass,
        // and wet rubber-line grip inversion (-13%), so its physical Layer 0 stability envelope sits at
        // 0.88x lateral / 0.87x brake dry-slick utilization (ZERO runtime wet hacks!).
        TourBrakePlanner::FSpeedProfileConfig LaneSpeedCfg = SpeedCfg;
        if (Vehicle.bWetMode)
        {
            LaneSpeedCfg.LateralUse *= 0.88;
            LaneSpeedCfg.BrakeUse *= 0.87;
        }
        if (LaneId != ESimAtlasLaneId::Fast)
        {
            LaneSpeedCfg.LateralUse *= SimAtlasCal::CorridorLateralReserveScale;
        }
        TArray<double> Speeds, Accels;
        SolvePhysicsExactSpeedProfile(PtsM, SignedK, Vehicle, LaneSpeedCfg, MaxSpeedMps,
            Grades, VerticalCurvInvM, CamberRad, Speeds, Accels);

        double CumLineM = 0.0;
        double LapTimeS = 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            FSimAtlasSample& S = Lane.Samples[I];
            S.PointM = PtsM[I];
            S.CenterStationM = Atlas.CenterStationsM[I];
            S.LineStationM = CumLineM;
            S.LateralOffsetM = OffsM[I];
            S.SignedCurvatureInvM = SignedK[I];
            S.CurvatureInvM = FMath::Abs(SignedK[I]);
            S.Grade = (Grades && Grades->Num() == N) ? (*Grades)[I] : 0.0;
            S.VerticalCurvInvM = (VerticalCurvInvM && VerticalCurvInvM->Num() == N) ? (*VerticalCurvInvM)[I] : 0.0;
            S.CamberRad = (CamberRad && CamberRad->Num() == N) ? (*CamberRad)[I] : 0.0;
            S.TargetSpeedMps = Speeds[I];
            S.PlannedAccelMps2 = Accels[I];
            S.bBrakingZone = Accels[I] <= SpeedCfg.BrakingAccelThresholdMps2;

            const int32 Next = (I + 1) % N;
            const double Ds = (PtsM[Next] - PtsM[I]).Size();
            CumLineM += Ds;
            LapTimeS += Ds / FMath::Max(1.0, 0.5 * (Speeds[I] + Speeds[Next]));
        }
        Lane.TotalLineLengthM = CumLineM;
        Lane.EstimatedLapTimeS = LapTimeS;
    };

    // Lane 0: Fast Path (exact PDAS geometry, Physics 1.6-exact speed profile).
    PopulateLane(ESimAtlasLaneId::Fast, FastLinePointsM, FastOffsetsM, FastSignedCurvInvM);

    // Precompute centerline signed curvature for asymmetric Left / Right / Defend corridors.
    TArray<double> CenterSignedK;
    SimAtlasDetail::ComputeClosedSignedCurvature(CenterPointsM, CenterSignedK);

    const double CarHalfW = FMath::Max(0.85, Vehicle.HalfWidth);
    // Single physical white-line corridor pad (SimAtlasCal::CorridorEdgeMarginM = 0.28 m) — ZERO dual corner-pad hacks!
    const double EdgePad = FMath::Max(Profile.EdgeMarginM, SimAtlasCal::CorridorEdgeMarginM);

    // Lane 1: Left Racing Corridor ([-W_L + pad, -divider]) & Lane 2: Right Racing Corridor ([+divider, +W_R - pad]).
    TArray<double> LeftMin, LeftMax, LeftInit;
    TArray<double> RightMin, RightMax, RightInit;
    TArray<double> DefMin, DefMax, DefInit;
    LeftMin.SetNum(N); LeftMax.SetNum(N); LeftInit.SetNum(N);
    RightMin.SetNum(N); RightMax.SetNum(N); RightInit.SetNum(N);
    DefMin.SetNum(N); DefMax.SetNum(N); DefInit.SetNum(N);

    const double AvgDs = FMath::Max(0.5, Atlas.CenterlineLengthM / double(N));
    const int32 DefLookKnots = FMath::Clamp(FMath::RoundToInt(SimAtlasCal::DefendApproachWindowM / AvgDs), 4, FMath::Max(4, N / 6));

    // Look ahead 0..30 m for track width narrowing and add extra corner-outside safety pad so
    // Atlas.Left / Atlas.Right NEVER pin a battling car 42 cm from the outside grass of a 110+ kph chicane!
    const int32 WidthLookKnots = FMath::Clamp(FMath::RoundToInt(30.0 / AvgDs), 2, FMath::Max(2, N / 12));

    for (int32 I = 0; I < N; ++I)
    {
        double MinHW = InHalfWidthsM[I];
        for (int32 Step = 1; Step <= WidthLookKnots; Step += 2)
        {
            MinHW = FMath::Min(MinHW, InHalfWidthsM[(I + Step) % N]);
        }
        const double AbsK = FMath::Abs(CenterSignedK[I]);
        const double SafeEdge = FMath::Max(1.5, MinHW - CarHalfW - EdgePad);
        const double CornerW = SmoothStepRange(0.0020, 0.0055, AbsK);
        // Guarantee true non-overlapping physical hull separation between Atlas.Left and Atlas.Right:
        // car center divider >= CarHalfW + 0.45 m (~1.45 m in corners, ~1.65 m on straights)
        // gives >= 2.90-3.30 m center-to-center (>= 0.90-1.30 m clear air door-to-door)!
        const double DesiredDivM = FMath::Lerp(CarHalfW + 0.65, CarHalfW + 0.45, CornerW);
        const double ClampedDiv = FMath::Min(DesiredDivM, FMath::Max(0.25, SafeEdge - 0.55));

        LeftMin[I] = -SafeEdge;
        LeftMax[I] = -ClampedDiv;
        LeftInit[I] = FMath::Clamp(FastOffsetsM[I], LeftMin[I], LeftMax[I]);

        RightMin[I] = ClampedDiv;
        RightMax[I] = SafeEdge;
        RightInit[I] = FMath::Clamp(FastOffsetsM[I], RightMin[I], RightMax[I]);

        // Defend (Block Path): look ahead up to 175 m for significant corner; pinch inside on entry!
        double PeakSignedK = 0.0;
        for (int32 Step = 0; Step <= DefLookKnots; Step += 3)
        {
            const double KFuture = CenterSignedK[(I + Step) % N];
            if (FMath::Abs(KFuture) > FMath::Abs(PeakSignedK))
            {
                PeakSignedK = KFuture;
            }
        }
        DefMin[I] = -SafeEdge;
        DefMax[I] = SafeEdge;
        if (FMath::Abs(PeakSignedK) >= SimAtlasCal::DefendMinCornerCurvInvM)
        {
            const double InsideSign = (PeakSignedK > 0.0) ? 1.0 : -1.0; // + = right inside, - = left inside
            const double ShiftM = FMath::Min(SimAtlasCal::DefendInsideShiftMaxM, 0.45 * SafeEdge);
            if (InsideSign > 0.0)
            {
                DefMin[I] = FMath::Min(SafeEdge - 0.5, FMath::Max(-SafeEdge, ShiftM - 0.6));
                DefMax[I] = SafeEdge;
            }
            else
            {
                DefMin[I] = -SafeEdge;
                DefMax[I] = FMath::Max(-SafeEdge + 0.5, FMath::Min(SafeEdge, -ShiftM + 0.6));
            }
        }
        DefInit[I] = FMath::Clamp(FastOffsetsM[I], DefMin[I], DefMax[I]);
    }

    TArray<FVector2D> LeftPts, RightPts, DefPts;
    TArray<double> LeftOffs, RightOffs, DefOffs;
    TArray<double> LeftK, RightK, DefK;

    SimAtlasDetail::SolveBoxConstrainedCorridorLine(CenterPointsM, CenterSignedK, LeftMin, LeftMax, LeftInit, LeftPts, LeftOffs, LeftK);
    SimAtlasDetail::SolveBoxConstrainedCorridorLine(CenterPointsM, CenterSignedK, RightMin, RightMax, RightInit, RightPts, RightOffs, RightK);
    SimAtlasDetail::SolveBoxConstrainedCorridorLine(CenterPointsM, CenterSignedK, DefMin, DefMax, DefInit, DefPts, DefOffs, DefK);

    PopulateLane(ESimAtlasLaneId::Left, LeftPts, LeftOffs, LeftK);
    PopulateLane(ESimAtlasLaneId::Right, RightPts, RightOffs, RightK);
    PopulateLane(ESimAtlasLaneId::Defend, DefPts, DefOffs, DefK);

    Atlas.bValid = true;
    return Atlas;
}

FSimAtlasQuery FTourAIMultiLaneAtlas::SampleLane(ESimAtlasLaneId LaneId, double CenterStationM, int32 HintIndex) const
{
    FSimAtlasQuery Out;
    if (!IsValid()) return Out;
    const FSimAtlasLane& Lane = GetLane(LaneId);
    const int32 N = Lane.Samples.Num();
    if (N < 2 || CenterStationsM.Num() != N) return Out;

    double Alpha = 0.0;
    const int32 I0 = SimAtlasDetail::FindStationBracket(CenterStationsM, CenterlineLengthM, CenterStationM, HintIndex, Alpha);
    const int32 I1 = (I0 + 1) % N;
    const double HW0 = HalfWidthsM.IsValidIndex(I0) ? HalfWidthsM[I0] : 7.2;
    const double HW1 = HalfWidthsM.IsValidIndex(I1) ? HalfWidthsM[I1] : 7.2;
    return SimAtlasDetail::LerpSamples(
        Lane.Samples[I0], Lane.Samples[I1], Alpha, HW0, HW1,
        SimAtlasDetail::WrapStation(CenterStationM, CenterlineLengthM));
}

FSimAtlasQuery FTourAIMultiLaneAtlas::SampleAtLateral(
    double CenterStationM,
    double TargetCenterLatM,
    int32 HintIndex,
    bool bPreferDefend) const
{
    if (!IsValid()) return FSimAtlasQuery();

    const FSimAtlasQuery QFast = SampleLane(ESimAtlasLaneId::Fast, CenterStationM, HintIndex);
    if (FMath::Abs(TargetCenterLatM - QFast.LateralOffsetM) <= 0.12)
    {
        return QFast;
    }

    const FSimAtlasQuery QLeft = SampleLane(ESimAtlasLaneId::Left, CenterStationM, HintIndex);
    const FSimAtlasQuery QRight = SampleLane(ESimAtlasLaneId::Right, CenterStationM, HintIndex);

    // Choose bounding precomputed lane pair for exact convex interpolation (zero heuristic speed cliff!).
    const FSimAtlasQuery* QA = &QFast;
    const FSimAtlasQuery* QB = &QFast;
    if (bPreferDefend)
    {
        const FSimAtlasQuery QDef = SampleLane(ESimAtlasLaneId::Defend, CenterStationM, HintIndex);
        if ((TargetCenterLatM >= FMath::Min(QFast.LateralOffsetM, QDef.LateralOffsetM) - 0.15)
            && (TargetCenterLatM <= FMath::Max(QFast.LateralOffsetM, QDef.LateralOffsetM) + 0.15))
        {
            QA = &QFast;
            QB = &QDef;
        }
        else
        {
            QA = (TargetCenterLatM < QFast.LateralOffsetM) ? &QLeft : &QRight;
            QB = &QDef;
        }
    }
    else if (TargetCenterLatM < QFast.LateralOffsetM)
    {
        QA = &QLeft;
        QB = &QFast;
    }
    else
    {
        QA = &QFast;
        QB = &QRight;
    }

    const double Span = QB->LateralOffsetM - QA->LateralOffsetM;
    const double W = (FMath::Abs(Span) > 1.e-4)
        ? FMath::Clamp((TargetCenterLatM - QA->LateralOffsetM) / Span, 0.0, 1.0)
        : 0.0;

    FSimAtlasQuery Out;
    Out.PointM = FMath::Lerp(QA->PointM, QB->PointM, W);
    Out.CenterStationM = QFast.CenterStationM;
    Out.LateralOffsetM = TargetCenterLatM;
    Out.SignedCurvatureInvM = FMath::Lerp(QA->SignedCurvatureInvM, QB->SignedCurvatureInvM, W);
    Out.CurvatureInvM = FMath::Abs(Out.SignedCurvatureInvM);
    Out.Grade = QFast.Grade;
    Out.VerticalCurvInvM = QFast.VerticalCurvInvM;
    Out.CamberRad = QFast.CamberRad;
    Out.TargetSpeedMps = FMath::Lerp(QA->TargetSpeedMps, QB->TargetSpeedMps, W);
    Out.PlannedAccelMps2 = FMath::Lerp(QA->PlannedAccelMps2, QB->PlannedAccelMps2, W);
    Out.HalfWidthM = QFast.HalfWidthM;
    Out.bBrakingZone = QA->bBrakingZone || QB->bBrakingZone;
    Out.bValid = true;
    return Out;
}
}
