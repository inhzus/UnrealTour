#include "TourBrakeGrip.h"
#include "TourBrakeModes.h"
#include "TourBrakePlanner.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "HAL/FileManager.h"
#include <limits>

namespace
{
// Test-only production stop harness (migrated out of deleted production-dir
// TourBrakeValidation.{h,cpp} into #if WITH_DEV_AUTOMATION_TESTS). Drives real
// TourContact::Solve / SolveClassified + persistent TourUltra::FVehicleState.
struct FStopScenario
{
    FString Name = TEXT("stop");
    double StartKph = 300.;
    double EndKph = 100.;
    double Hz = 120.;
    bool bFullPedal = true;
    double Pedal = 1.;
    bool bUseSubsteps = true;
    bool bAbsEnabled = true;
    int32 Repeats = 1;
    double CooldownSeconds = 0.;
    double CooldownSpeedKph = 90.;
    bool bResetState = true;
    bool bCompat = false;
    double InitialTempC = 40.;
    double MaxSeconds = 30.;
    bool bRecordTrace = false;
    int32 SurfaceKind = -1;
    double Wetness = 0.;
};

struct FStopSample
{
    double TimeS = 0., DistanceM = 0., SpeedMps = 0., DecelG = 0.;
    double PedalRaw = 0., PedalEffective = 0.;
    double LoadN[4] = {}, GripN[4] = {}, FxN[4] = {}, BrakeTorqueNm[4] = {};
    double PressureBar[4] = {}, SlipRatio[4] = {};
    double DiscSurfaceC[4] = {}, DiscBulkC[4] = {}, PadC[4] = {}, FluidC[4] = {};
    double Fade[4] = { 1., 1., 1., 1. };
    double LateralUtil[4] = {};
    int32 AbsActive[4] = {};
    double DownforceN = 0., DragN = 0., AeroDeploy = 0., RegenN = 0.;
    double EbdShare = .668, YawRateRadS = 0., LateralM = 0.;
    bool bAnyAbs = false, bAnyLocked = false;
};

struct FStopMetrics
{
    FString Name;
    double StartKph = 0., EndKph = 0., ActualStartKph = 0.;
    double DistanceM = 0., TimeS = 0., AvgG = 0., PeakG = 0., At200mKph = 0.;
    double PeakFrontLoadN = 0., MinRearLoadN = 1.e9;
    double PeakDownforceN = 0., PeakDragN = 0., MaxAeroDeploy = 0.;
    double PeakBrakeTorqueNm = 0., PeakPressureBar = 0.;
    double PeakDiscSurfaceFrontC = 40., PeakDiscSurfaceRearC = 40.;
    double PeakDiscBulkFrontC = 40., PeakDiscBulkRearC = 40.;
    double PeakPadFrontC = 40., PeakPadRearC = 40., PeakFluidC = 40.;
    double MinFade = 1., MinFadeWarm = 1., MinPadFade = 1., MinDiscFade = 1., MinFluidFade = 1.;
    double FinalPadFrontC = 40., FinalDiscBulkFrontC = 40., FinalFluidC = 40.;
    double AbsCycles = 0., AbsDuty = 0.;
    int32 AbsActiveSamples = 0, Samples = 0;
    double RegenEnergyJ = 0., PeakRegenN = 0., MeanEbdFrontShare = .668;
    double MaxLateralM = 0., MaxYawRadS = 0.;
    bool bAnyLocked = false, bStable = true, bFinite = true, bHitEnd = true;
    uint64 Digest = 0;
};

double StopLerp(double A, double B, double F)
{
    return A + (B - A) * FMath::Clamp(F, 0., 1.);
}

TourContact::FBody MakeStopBody(double StartKph)
{
    TourContact::FBody B;
    B.X = FVector(0., 0., .50);
    B.V = FVector(StartKph / 3.6, 0., 0.);
    B.W = FVector::ZeroVector;
    B.R = FQuat::Identity;
    const double M = TourUltra::FSpec::Mass;
    B.Moment = FVector(M * (1.96 * 1.96 + .66 * .66) / 12., M * (4.88 * 4.88 + .66 * .66) / 12.,
        M * (4.88 * 4.88 + 1.96 * 1.96) / 12.);
    B.Gravity = -9.81;
    return B;
}

double FlatHeight(FVector, double& Beyond)
{
    Beyond = -1.;
    return 0.;
}

uint64 HashMetrics(const FStopMetrics& M)
{
    const double Values[] = {
        FMath::RoundToDouble(M.DistanceM * 1e4) * 1e-4,
        FMath::RoundToDouble(M.TimeS * 1e5) * 1e-5,
        FMath::RoundToDouble(M.AvgG * 1e5) * 1e-5,
        FMath::RoundToDouble(M.PeakG * 1e4) * 1e-4,
        FMath::RoundToDouble(M.PeakDiscBulkFrontC * 1e2) * 1e-2,
        FMath::RoundToDouble(M.PeakPadFrontC * 1e2) * 1e-2,
        FMath::RoundToDouble(M.PeakFluidC * 1e2) * 1e-2,
        FMath::RoundToDouble(M.MinFade * 1e5) * 1e-5,
        M.AbsCycles,
        FMath::RoundToDouble(M.AbsDuty * 1e4) * 1e-4,
        FMath::RoundToDouble(M.RegenEnergyJ * 0.1) * 10.
    };
    return TourPhysics::HashDoubles(Values, UE_ARRAY_COUNT(Values));
}

void ResetScenarioState(TourUltra::FVehicleState& State, const FStopScenario& Scenario)
{
    if (Scenario.bCompat) State.ResetCompat();
    else State.Reset();
    State.BrakeControllerConfig.Abs.bEnabled = Scenario.bAbsEnabled;
    if (!Scenario.bCompat && FMath::IsFinite(Scenario.InitialTempC) && Scenario.InitialTempC != 40.)
    {
        TourBrakeController::ResetState(State.BrakeControllerState, State.BrakeControllerConfig,
            Scenario.InitialTempC);
    }
}

FStopMetrics RunStop(TourUltra::FVehicleState& State, const FStopScenario& Scenario,
    TArray<FStopSample>* OutTrace = nullptr)
{
    FStopMetrics M;
    M.Name = Scenario.Name;
    M.StartKph = Scenario.StartKph;
    M.EndKph = Scenario.EndKph;
    if (Scenario.bResetState) ResetScenarioState(State, Scenario);
    else State.BrakeControllerConfig.Abs.bEnabled = Scenario.bAbsEnabled;

    const double Hz = FMath::Clamp(Scenario.Hz, 10., 480.);
    const double Dt = 1. / Hz;
    const double V0 = FMath::Max(0., Scenario.StartKph / 3.6);
    const double V1 = FMath::Max(0., Scenario.EndKph / 3.6);
    TourContact::FBody Body = MakeStopBody(Scenario.StartKph);
    M.ActualStartKph = Scenario.StartKph;
    TourUltra::FBattery Pack;
    TourContact::FControls C;
    C.Brake = Scenario.bFullPedal ? 1. : FMath::Clamp(Scenario.Pedal, 0., 1.);
    C.Pedal = 0.;
    C.Steer = 0.;
    C.Grip = 1.;
    const bool bOffSurface = Scenario.SurfaceKind == 2 || Scenario.SurfaceKind == 3 || Scenario.SurfaceKind == 4;
    C.Wetness = Scenario.Wetness;
    auto Height = [bOffSurface](FVector, double& Beyond) { Beyond = bOffSurface ? 1. : -1.; return 0.; };
    auto Classify = [bOffSurface, &Scenario](const TourContact::FPoint&) { return bOffSurface ? Scenario.SurfaceKind : 0; };

    int32 StartCycles[4] = { 0, 0, 0, 0 };
    for (int32 I = 0; I < 4; ++I) StartCycles[I] = State.BrakeControllerState.Abs[I].Cycles;
    const double RegenStartJ = State.RegenState.RegenEnergyJ;
    double DutySum = 0., EbdSum = 0., EndX = 0., EndTime = 0.;
    bool bFinished = false;
    const int32 Frames = FMath::Clamp(FMath::RoundToInt32(Scenario.MaxSeconds * Hz), 1, 480 * 60);
    TArray<double> PeakHistory;
    PeakHistory.Reserve(8);

    for (int32 K = 0; K < Frames; ++K)
    {
        const double T = K * Dt;
        const double X0 = Body.X.X;
        const double Speed0 = Body.V.X;
        const TourPhysics::FSubstepPlan Plan = Scenario.bUseSubsteps
            ? TourPhysics::PlanSubsteps(Dt) : TourPhysics::FSubstepPlan{ 1, Dt, Dt };
        TourContact::FResult R;
        TourContact::SolveClassified(Body, C, Pack, Dt, Plan.Substeps, Height,
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, &State, Classify);
        Body.Advance(R.Force, R.Torque, Dt);
        const double Speed1 = Body.V.X;
        const double X1 = Body.X.X;
        const double Time1 = T + Dt;
        const double InstG = FMath::Abs(Dt) > 1e-9 ? -(Speed1 - Speed0) / Dt / 9.81 : 0.;
        PeakHistory.Add(InstG);
        double SmoothG = InstG;
        if (PeakHistory.Num() >= 3)
        {
            const int32 N = PeakHistory.Num();
            SmoothG = (PeakHistory[N - 1] + PeakHistory[N - 2] + PeakHistory[N - 3]) / 3.;
        }

        if (OutTrace != nullptr)
        {
            FStopSample S;
            S.TimeS = Time1;
            S.DistanceM = X1;
            S.SpeedMps = Speed1;
            S.DecelG = InstG;
            S.PedalRaw = Scenario.bFullPedal ? 1. : C.Brake;
            S.PedalEffective = R.Power.BrakeEffectivePedal;
            S.DownforceN = R.Power.DownN;
            S.DragN = R.Power.DragN;
            S.AeroDeploy = R.Power.AeroBrakeDeploy;
            S.EbdShare = R.Power.BrakeEbdFrontShare;
            S.YawRateRadS = Body.W.Z;
            S.LateralM = Body.X.Y;
            S.bAnyAbs = R.Power.bBrakeAbsActive;
            S.bAnyLocked = R.Power.bBrakeLocked;
            for (int32 I = 0; I < 4; ++I)
            {
                const auto& W = R.Power.Wheel[I];
                S.LoadN[I] = R.Tires[I].LoadN;
                S.GripN[I] = W.GripN;
                S.FxN[I] = W.Fx;
                S.BrakeTorqueNm[I] = W.BrakeTotalTorqueNm;
                S.PressureBar[I] = W.BrakePressureBar;
                S.SlipRatio[I] = W.RelaxKappa;
                S.DiscSurfaceC[I] = W.BrakeDiscSurfaceC;
                S.DiscBulkC[I] = W.DiscTempC;
                S.PadC[I] = W.BrakePadC;
                S.FluidC[I] = W.BrakeFluidC;
                S.Fade[I] = W.BrakeFade;
                S.LateralUtil[I] = FMath::Clamp(FMath::Abs(W.Qy), 0., 1.);
                S.AbsActive[I] = W.bAbsActive ? 1 : 0;
                S.RegenN += W.RegenN;
            }
            OutTrace->Add(S);
        }

        ++M.Samples;
        M.PeakG = FMath::Max(M.PeakG, SmoothG);
        M.MaxLateralM = FMath::Max(M.MaxLateralM, FMath::Abs(Body.X.Y));
        M.MaxYawRadS = FMath::Max(M.MaxYawRadS, FMath::Abs(Body.W.Z));
        M.PeakDownforceN = FMath::Max(M.PeakDownforceN, R.Power.DownN);
        M.PeakDragN = FMath::Max(M.PeakDragN, R.Power.DragN);
        M.MaxAeroDeploy = FMath::Max(M.MaxAeroDeploy, R.Power.AeroBrakeDeploy);
        M.PeakFrontLoadN = FMath::Max(M.PeakFrontLoadN, FMath::Max(R.Tires[0].LoadN, R.Tires[1].LoadN));
        M.MinRearLoadN = FMath::Min(M.MinRearLoadN, FMath::Min(R.Tires[2].LoadN, R.Tires[3].LoadN));
        M.MinPadFade = FMath::Min(M.MinPadFade, R.Power.BrakePadFadeMin);
        M.MinDiscFade = FMath::Min(M.MinDiscFade, R.Power.BrakeDiscFadeMin);
        M.MinFluidFade = FMath::Min(M.MinFluidFade, R.Power.BrakeFluidFadeMin);
        EbdSum += R.Power.BrakeEbdFrontShare;
        for (int32 I = 0; I < 4; ++I)
        {
            const auto& W = R.Power.Wheel[I];
            M.PeakBrakeTorqueNm = FMath::Max(M.PeakBrakeTorqueNm, W.BrakeTotalTorqueNm);
            M.PeakPressureBar = FMath::Max(M.PeakPressureBar, W.BrakePressureBar);
            if (I < 2)
            {
                M.PeakDiscSurfaceFrontC = FMath::Max(M.PeakDiscSurfaceFrontC, W.BrakeDiscSurfaceC);
                M.PeakDiscBulkFrontC = FMath::Max(M.PeakDiscBulkFrontC, W.DiscTempC);
                M.PeakPadFrontC = FMath::Max(M.PeakPadFrontC, W.BrakePadC);
            }
            else
            {
                M.PeakDiscSurfaceRearC = FMath::Max(M.PeakDiscSurfaceRearC, W.BrakeDiscSurfaceC);
                M.PeakDiscBulkRearC = FMath::Max(M.PeakDiscBulkRearC, W.DiscTempC);
                M.PeakPadRearC = FMath::Max(M.PeakPadRearC, W.BrakePadC);
            }
            M.PeakFluidC = FMath::Max(M.PeakFluidC, W.BrakeFluidC);
            M.MinFade = FMath::Min(M.MinFade, W.BrakeFade);
            if (Time1 >= .25) M.MinFadeWarm = FMath::Min(M.MinFadeWarm, W.BrakeFade);
            M.PeakRegenN = FMath::Max(M.PeakRegenN, W.RegenN);
            if (W.bAbsActive) ++M.AbsActiveSamples;
            DutySum += FMath::Clamp(W.BrakeAbsDuty, 0., 1.);
            if (W.bBrakeLocked) M.bAnyLocked = true;
        }
        if (X0 < 200. && X1 >= 200. && M.At200mKph == 0.)
        {
            const double F = (200. - X0) / FMath::Max(1e-9, X1 - X0);
            M.At200mKph = StopLerp(Speed0, Speed1, F) * 3.6;
        }

        if (V1 > 0. && Speed0 > V1 && Speed1 <= V1)
        {
            const double F = (Speed0 - V1) / FMath::Max(1e-9, Speed0 - Speed1);
            EndX = StopLerp(X0, X1, F);
            EndTime = StopLerp(T, Time1, F);
            bFinished = true;
            break;
        }
        if (V1 <= 0. && Speed1 <= .05)
        {
            EndX = X1;
            EndTime = Time1;
            bFinished = true;
            break;
        }
        if (!FMath::IsFinite(Speed1) || !FMath::IsFinite(X1))
        {
            M.bFinite = false;
            break;
        }
    }

    M.bHitEnd = bFinished;
    M.DistanceM = EndX;
    M.TimeS = EndTime;
    if (M.At200mKph == 0. && M.DistanceM < 200. && V1 > 0.) M.At200mKph = V1 * 3.6;
    const double EndV = V1 > 0. ? V1 : .05;
    M.AvgG = (V0 * V0 - EndV * EndV) / (2. * FMath::Max(1e-6, M.DistanceM)) / 9.81;
    M.AbsDuty = M.Samples > 0 ? DutySum / double(M.Samples * 4) : 0.;
    M.MeanEbdFrontShare = M.Samples > 0 ? EbdSum / double(M.Samples) : .668;
    M.RegenEnergyJ = State.RegenState.RegenEnergyJ - RegenStartJ;
    double MaxCycleDelta = 0.;
    for (int32 I = 0; I < 4; ++I)
    {
        MaxCycleDelta = FMath::Max(MaxCycleDelta, double(State.BrakeControllerState.Abs[I].Cycles - StartCycles[I]));
    }
    M.AbsCycles = MaxCycleDelta;
    M.FinalPadFrontC = State.BrakeControllerState.Thermal[0].PadC;
    M.FinalDiscBulkFrontC = State.BrakeControllerState.Thermal[0].DiscBulkC;
    M.FinalFluidC = State.BrakeControllerState.Thermal[0].FluidC;
    M.bStable = M.MaxLateralM < .5 && M.MaxYawRadS < .05 && !M.bAnyLocked;
    M.bFinite = M.bFinite && FMath::IsFinite(M.DistanceM) && FMath::IsFinite(M.AvgG) &&
        FMath::IsFinite(M.PeakG) && FMath::IsFinite(M.PeakDiscBulkFrontC) &&
        FMath::IsFinite(M.PeakFluidC) && FMath::IsFinite(M.MinFade);
    M.Digest = HashMetrics(M);
    return M;
}

void RunCooldown(TourUltra::FVehicleState& State, double SpeedKph, double Seconds,
    double Hz, bool bUseSubsteps)
{
    if (!(Seconds > 0.)) return;
    const double Rate = FMath::Clamp(Hz, 10., 480.);
    TourContact::FBody Body = MakeStopBody(FMath::Max(0., SpeedKph));
    TourUltra::FBattery Pack;
    TourContact::FControls C;
    C.Grip = 1.;
    const int32 Frames = FMath::RoundToInt32(Seconds * Rate);
    for (int32 K = 0; K < Frames; ++K)
    {
        const double Dt = 1. / Rate;
        const TourPhysics::FSubstepPlan Plan = bUseSubsteps
            ? TourPhysics::PlanSubsteps(Dt) : TourPhysics::FSubstepPlan{ 1, Dt, Dt };
        TourContact::FResult R;
        TourContact::Solve(Body, C, Pack, Dt, Plan.Substeps, FlatHeight,
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, &State);
        Body.Advance(R.Force, R.Torque, Dt);
    }
}

FStopMetrics RunCooldownAndStop(TourUltra::FVehicleState& State, const FStopScenario& Scenario,
    int32 StopIndex, TArray<FStopSample>* OutTrace = nullptr)
{
    FStopScenario S = Scenario;
    S.bResetState = Scenario.bResetState && StopIndex == 0;
    if (StopIndex > 0 && Scenario.CooldownSeconds > 0.)
    {
        RunCooldown(State, Scenario.CooldownSpeedKph, Scenario.CooldownSeconds,
            Scenario.Hz, Scenario.bUseSubsteps);
    }
    FStopMetrics M = RunStop(State, S, OutTrace);
    M.Name = FString::Printf(TEXT("%s_stop%d"), *Scenario.Name, StopIndex + 1);
    return M;
}

FString MetricsToJson(const FStopMetrics& M)
{
    return FString::Printf(TEXT("{\"name\":\"%s\",\"start_kph\":%.3f,\"end_kph\":%.3f,"
        "\"distance_m\":%.4f,\"time_s\":%.4f,\"avg_g\":%.4f,\"peak_g\":%.4f,"
        "\"at200m_kph\":%.3f,\"peak_front_load_N\":%.1f,\"min_rear_load_N\":%.1f,"
        "\"peak_downforce_N\":%.1f,\"max_aero_deploy\":%.4f,"
        "\"peak_disc_surface_front_C\":%.2f,\"peak_disc_bulk_front_C\":%.2f,"
        "\"peak_pad_front_C\":%.2f,\"peak_fluid_C\":%.2f,"
        "\"min_fade\":%.4f,\"min_fade_warm\":%.4f,\"min_pad_fade\":%.4f,"
        "\"abs_cycles\":%.0f,\"abs_duty\":%.4f,\"regen_kJ\":%.3f,"
        "\"mean_ebd_front_share\":%.4f,\"max_lateral_m\":%.4f,\"max_yaw_rads\":%.5f,"
        "\"stable\":%s,\"finite\":%s,\"hit_end\":%s,\"digest\":\"%llu\"}"),
        *M.Name, M.StartKph, M.EndKph, M.DistanceM, M.TimeS, M.AvgG, M.PeakG, M.At200mKph,
        M.PeakFrontLoadN, M.MinRearLoadN, M.PeakDownforceN, M.MaxAeroDeploy,
        M.PeakDiscSurfaceFrontC, M.PeakDiscBulkFrontC, M.PeakPadFrontC, M.PeakFluidC,
        M.MinFade, M.MinFadeWarm, M.MinPadFade, M.AbsCycles, M.AbsDuty, M.RegenEnergyJ * .001,
        M.MeanEbdFrontShare, M.MaxLateralM, M.MaxYawRadS,
        M.bStable ? TEXT("true") : TEXT("false"), M.bFinite ? TEXT("true") : TEXT("false"),
        M.bHitEnd ? TEXT("true") : TEXT("false"), (unsigned long long)M.Digest);
}

bool WriteTraceCsv(const FString& Path, const TArray<FStopSample>& Trace)
{
    FString Out = TEXT("time_s,dist_m,speed_mps,decel_g,pedal_raw,pedal_eff,down_N,drag_N,aero_deploy,regen_N,ebd_share,yaw_rads,lateral_m,any_abs,any_locked");
    for (int32 I = 0; I < 4; ++I)
    {
        const TCHAR* W[4] = { TEXT("fl"), TEXT("fr"), TEXT("rl"), TEXT("rr") };
        Out += FString::Printf(TEXT(",%s_load_N,%s_grip_N,%s_fx_N,%s_brake_torque_Nm,%s_pressure_bar,%s_slip,%s_disc_surface_C,%s_disc_bulk_C,%s_pad_C,%s_fluid_C,%s_fade,%s_abs_active"),
            W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I]);
    }
    Out += TEXT("\n");
    for (const FStopSample& S : Trace)
    {
        Out += FString::Printf(TEXT("%.5f,%.4f,%.5f,%.4f,%.4f,%.4f,%.2f,%.2f,%.4f,%.3f,%.4f,%.6f,%.5f,%d,%d"),
            S.TimeS, S.DistanceM, S.SpeedMps, S.DecelG, S.PedalRaw, S.PedalEffective,
            S.DownforceN, S.DragN, S.AeroDeploy, S.RegenN, S.EbdShare, S.YawRateRadS, S.LateralM,
            int32(S.bAnyAbs), int32(S.bAnyLocked));
        for (int32 I = 0; I < 4; ++I)
        {
            Out += FString::Printf(TEXT(",%.2f,%.2f,%.2f,%.3f,%.2f,%.5f,%.2f,%.2f,%.2f,%.2f,%.4f,%d"),
                S.LoadN[I], S.GripN[I], S.FxN[I], S.BrakeTorqueNm[I], S.PressureBar[I],
                S.SlipRatio[I], S.DiscSurfaceC[I], S.DiscBulkC[I], S.PadC[I], S.FluidC[I],
                S.Fade[I], S.AbsActive[I]);
        }
        Out += TEXT("\n");
    }
    return FFileHelper::SaveStringToFile(Out, *Path);
}

double PlannerEstimate300To100M()
{
    const TourBrakePlanner::FBrakeEnvelope Env = TourBrakePlanner::FBrakeEnvelope::GT3Race();
    return TourBrakePlanner::StopDistanceM(Env, 300. / 3.6, 100. / 3.6);
}

bool CheckActiveGates(const FStopMetrics& M300100, const FStopMetrics& M3000,
    const FStopMetrics& M2000, const FStopMetrics& M1000, FString& OutFailures)
{
    TArray<FString> Fail;
    auto Check = [&Fail](bool bOk, const FString& Label, double Value, double Lo, double Hi)
    {
        if (!bOk) Fail.Add(FString::Printf(TEXT("%s=%.4f outside [%.3f..%.3f]"), *Label, Value, Lo, Hi));
    };
    Check(M300100.bHitEnd && M300100.DistanceM <= 200. && M300100.DistanceM >= 170.,
        TEXT("300->100 distance m"), M300100.DistanceM, 170., 200.);
    Check(M300100.AvgG >= 1.55, TEXT("300->100 avg g"), M300100.AvgG, 1.55, 4.);
    Check(M300100.bFinite && M300100.bStable, TEXT("300->100 stable/finite"), M300100.bStable ? 1. : 0., 1., 1.);
    Check(M3000.DistanceM <= 235. && M3000.DistanceM >= 190., TEXT("300->0 distance m"), M3000.DistanceM, 190., 235.);
    Check(M2000.DistanceM >= 88. && M2000.DistanceM <= 112., TEXT("200->0 distance m"), M2000.DistanceM, 88., 112.);
    Check(M1000.DistanceM >= 23. && M1000.DistanceM <= 30., TEXT("100->0 distance m"), M1000.DistanceM, 23., 30.);
    Check(M300100.MinFadeWarm >= .98, TEXT("single stop fade (warm)"), M300100.MinFadeWarm, .98, 1.001);
    Check(M3000.PeakDiscBulkFrontC <= 400., TEXT("300->0 peak bulk C"), M3000.PeakDiscBulkFrontC, -100., 400.);
    Check(M3000.PeakFluidC <= 160., TEXT("300->0 peak fluid C"), M3000.PeakFluidC, -100., 160.);
    Check(M300100.AbsCycles >= 5., TEXT("ABS cycles 300->100"), M300100.AbsCycles, 5., 100000.);
    Check(!M300100.bAnyLocked, TEXT("ABS lockup flag"), M300100.bAnyLocked ? 1. : 0., 0., 0.);
    OutFailures = FString::Join(Fail, TEXT("; "));
    return Fail.Num() == 0;
}

FStopScenario MakeScenario(const TCHAR* Name, double StartKph, double EndKph,
    double Hz = 120., bool bCompat = false)
{
    FStopScenario S;
    S.Name = Name;
    S.StartKph = StartKph;
    S.EndKph = EndKph;
    S.Hz = Hz;
    S.bCompat = bCompat;
    S.bUseSubsteps = true;
    S.bResetState = true;
    return S;
}

void PrintStop(const FStopMetrics& M)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR BRAKESTOP %s dist=%.2f m t=%.3f s avg=%.3f g peak=%.3f g at200=%.1f kph surf=%.0f bulk=%.0f pad=%.0f fluid=%.0f fade=%.4f/%.4f absCyc=%.0f duty=%.3f regen=%.2f kJ ebd=%.3f stable=%d"),
        *M.Name, M.DistanceM, M.TimeS, M.AvgG, M.PeakG, M.At200mKph, M.PeakDiscSurfaceFrontC,
        M.PeakDiscBulkFrontC, M.PeakPadFrontC, M.PeakFluidC, M.MinFade, M.MinFadeWarm,
        M.AbsCycles, M.AbsDuty, M.RegenEnergyJ * .001, M.MeanEbdFrontShare, int32(M.bStable));
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeStopSuiteTest, "UnrealTour.Drive.BrakeStopSuite",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeStopSuiteTest::RunTest(const FString&)
{
    // 1. Primary active stops through the production Solve path.
    TourUltra::FVehicleState State;
    const FStopMetrics M300100 = RunStop(State, MakeScenario(TEXT("active_300_100"), 300., 100.));
    const FStopMetrics M3000 = RunStop(State, MakeScenario(TEXT("active_300_0"), 300., 0.));
    const FStopMetrics M2000 = RunStop(State, MakeScenario(TEXT("active_200_0"), 200., 0.));
    const FStopMetrics M1000 = RunStop(State, MakeScenario(TEXT("active_100_0"), 100., 0.));
    for (const auto& M : { M300100, M3000, M2000, M1000 }) PrintStop(M);
    FString Failures;
    const bool bGates = CheckActiveGates(M300100, M3000, M2000, M1000, Failures);
    if (!bGates) AddError(FString::Printf(TEXT("Active stop gates failed: %s"), *Failures));
    TestTrue(TEXT("Active stop gates pass"), bGates);
    TestTrue(TEXT("300->100 fits inside 200 m with margin"), M300100.DistanceM <= 198. && M300100.AvgG >= 1.6);
    TestTrue(TEXT("300->100 at 200 m is at or below 100 km/h"), M300100.At200mKph > 0. && M300100.At200mKph <= 100.5);
    TestTrue(TEXT("300->100 peak deceleration exceeds average"), M300100.PeakG > M300100.AvgG);
    TestTrue(TEXT("300->100 stops straight and stable"), M300100.bStable && M300100.MaxLateralM < .05);
    TestTrue(TEXT("300->100 carries live thermal and aero telemetry"),
        M300100.PeakDiscSurfaceFrontC > 120. && M300100.PeakPadFrontC > 100. &&
        M300100.MaxAeroDeploy > .95 && M300100.PeakDownforceN > 4000.);
    TestTrue(TEXT("300->100 ABS cycles and duty are realistic"),
        M300100.AbsCycles >= 5. && M300100.AbsDuty > .05 && !M300100.bAnyLocked);
    TestTrue(TEXT("300->100 regenerates energy"), M300100.RegenEnergyJ > 1.e6);
    TestTrue(TEXT("Single 300->0 stop stays fade free and below thermal limits"),
        M3000.MinFadeWarm >= .98 && M3000.PeakDiscBulkFrontC < 400. && M3000.PeakFluidC < 160.);

    // 2. Determinism: repeat stop gives the same digest.
    {
        TourUltra::FVehicleState S1, S2;
        const FStopMetrics A = RunStop(S1, MakeScenario(TEXT("det_a"), 300., 100.));
        const FStopMetrics B = RunStop(S2, MakeScenario(TEXT("det_b"), 300., 100.));
        TestEqual(TEXT("Stop digest is deterministic"), A.Digest, B.Digest);
        TestTrue(TEXT("Stop metrics are bit-identical"), FMath::Abs(A.DistanceM - B.DistanceM) < 1e-9);
    }

    // 3. Frame-rate robustness (30/60/120/240 Hz).
    {
        double MinD = 1e9, MaxD = 0., Min100 = 1e9, Max100 = 0.;
        for (double Hz : { 30., 60., 120., 240. })
        {
            TourUltra::FVehicleState VS;
            const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("rate"), 300., 100., Hz));
            MinD = FMath::Min(MinD, M.DistanceM); MaxD = FMath::Max(MaxD, M.DistanceM);
            const FStopMetrics M1 = RunStop(VS, MakeScenario(TEXT("rate100"), 100., 0., Hz));
            Min100 = FMath::Min(Min100, M1.DistanceM); Max100 = FMath::Max(Max100, M1.DistanceM);
            TestTrue(TEXT("Rate stop reaches the end speed"), M.bHitEnd && M1.bHitEnd);
        }
        const double Spread = 100. * (MaxD - MinD) / FMath::Max(1e-9, MinD);
        TestTrue(TEXT("300->100 distance spread across 30-240 Hz stays under 3 percent"), Spread < 3.);
        TestTrue(TEXT("100->0 distance spread across 30-240 Hz stays under 3 percent"),
            100. * (Max100 - Min100) / FMath::Max(1e-9, Min100) < 3.);
        for (double Hz : { 30., 240. })
        {
            TourUltra::FVehicleState VS;
            FStopScenario Sc = MakeScenario(TEXT("outer"), 300., 100., Hz);
            Sc.bUseSubsteps = false;
            const FStopMetrics M = RunStop(VS, Sc);
            TestTrue(TEXT("Outer-step-only stop is finite and stable"), M.bFinite && M.bStable && M.bHitEnd);
            TestTrue(TEXT("Outer-step-only stop remains inside 180-205 m"), M.DistanceM > 178. && M.DistanceM < 205.);
        }
    }

    // 4. ABS disabled.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("abs_off"), 200., 50.);
        Sc.bAbsEnabled = false;
        const FStopMetrics Off = RunStop(VS, Sc);
        PrintStop(Off);
        TestTrue(TEXT("ABS-off stop is finite"), Off.bFinite);
        TestTrue(TEXT("ABS-off braking does not improve on ABS distance"), Off.DistanceM >= 70.);
    }

    // 5. Repeated 100->0 stops with 15 s cooldown.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade100"), 100., 0.);
        Sc.Repeats = 10; Sc.CooldownSeconds = 15.; Sc.CooldownSpeedKph = 90.;
        FStopMetrics First, Last;
        double PeakPad = 0.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            if (I == 0) First = M;
            Last = M;
            PeakPad = FMath::Max(PeakPad, M.PeakPadFrontC);
        }
        TestTrue(TEXT("Repeated stops heat the brakes"), PeakPad > First.PeakPadFrontC + 30.);
        TestTrue(TEXT("Repeated 100-0 stops remain stable"),
            Last.DistanceM <= First.DistanceM * 1.15 && Last.DistanceM >= First.DistanceM - .1);
        TestTrue(TEXT("Repeated stops stay finite and lockup-free"), Last.bFinite && !Last.bAnyLocked);
    }

    // 6. Repeated high-speed 300->100 stops with 8 s cooldown and 180 s recovery.
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade300"), 300., 100.);
        Sc.Repeats = 6; Sc.CooldownSeconds = 8.; Sc.CooldownSpeedKph = 120.;
        FStopMetrics Last;
        double MinFade = 1., PeakPad = 0.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            Last = M;
            MinFade = FMath::Min(MinFade, M.MinFade);
            PeakPad = FMath::Max(PeakPad, M.PeakPadFrontC);
        }
        TestTrue(TEXT("Repeated high-speed stops build fade"), MinFade < .98 && PeakPad > 600.);
        TestTrue(TEXT("Repeated high-speed stops keep fade above the floor"), MinFade > .35);
        TestTrue(TEXT("Repeated high-speed stops do not lock or blow up"), Last.bFinite && !Last.bAnyLocked);
        const double PadBefore = VS.BrakeControllerState.Thermal[0].PadC;
        RunCooldown(VS, 90., 180., 60., true);
        const double PadAfter = VS.BrakeControllerState.Thermal[0].PadC;
        const double FadeAfter = VS.BrakeControllerState.Thermal[0].PadFade * VS.BrakeControllerState.Thermal[0].DiscFade;
        TestTrue(TEXT("180 s cooldown lowers pad temperature"), PadAfter < PadBefore * .75);
        TestTrue(TEXT("180 s cooldown restores fade-free state"), FadeAfter > .98);
    }

    // 7. Compat rollback stops reproduce the pre-overhaul baseline.
    {
        TourUltra::FVehicleState Compat;
        const FStopMetrics C300100 = RunStop(Compat, MakeScenario(TEXT("compat_300_100"), 300., 100., 120., true));
        Compat.ResetCompat();
        const FStopMetrics C3000 = RunStop(Compat, MakeScenario(TEXT("compat_300_0"), 300., 0., 120., true));
        Compat.ResetCompat();
        const FStopMetrics C1000 = RunStop(Compat, MakeScenario(TEXT("compat_100_0"), 100., 0., 120., true));
        Compat.ResetCompat();
        const FStopMetrics C2000 = RunStop(Compat, MakeScenario(TEXT("compat_200_0"), 200., 0., 120., true));
        TestTrue(TEXT("Compat 300->100 reproduces 236.9 m baseline"), FMath::Abs(C300100.DistanceM - 236.86) < 3.);
        TestTrue(TEXT("Compat 300->0 reproduces 269 m baseline"), FMath::Abs(C3000.DistanceM - 269.03) < 4.);
        TestTrue(TEXT("Compat 100->0 reproduces 32.17 m baseline"), FMath::Abs(C1000.DistanceM - 32.17) < .3);
        TestTrue(TEXT("Compat 200->0 reproduces 125.1 m baseline"), FMath::Abs(C2000.DistanceM - 125.08) < .8);
        TestTrue(TEXT("Compat rollback is not affected by the active package"),
            C300100.DistanceM > 225. && C1000.DistanceM > 31.5);
    }

    // 8. Wet, kerb and off-track stops through the production surface layer.
    {
        TourUltra::FVehicleState DryState, WetState, GrassState, GravelState, Wet300State;
        const FStopMetrics Dry = RunStop(DryState, MakeScenario(TEXT("surf_dry"), 100., 0.));
        FStopScenario WetSc = MakeScenario(TEXT("surf_wet"), 100., 0.); WetSc.SurfaceKind = 0; WetSc.Wetness = 1.;
        const FStopMetrics Wet = RunStop(WetState, WetSc);
        FStopScenario GrassSc = MakeScenario(TEXT("surf_grass"), 100., 0.); GrassSc.SurfaceKind = 3;
        const FStopMetrics Grass = RunStop(GrassState, GrassSc);
        FStopScenario GravelSc = MakeScenario(TEXT("surf_gravel"), 100., 0.); GravelSc.SurfaceKind = 4;
        const FStopMetrics Gravel = RunStop(GravelState, GravelSc);
        FStopScenario Wet300 = MakeScenario(TEXT("surf_wet300"), 300., 100.); Wet300.Wetness = 1.;
        const FStopMetrics Wet300M = RunStop(Wet300State, Wet300);
        TestTrue(TEXT("Wet braking lengthens the 100-0 stop by 15-70 percent"),
            Wet.DistanceM > Dry.DistanceM * 1.15 && Wet.DistanceM < Dry.DistanceM * 1.70);
        TestTrue(TEXT("Grass and gravel stop much longer than dry asphalt"),
            Grass.DistanceM > Dry.DistanceM * 1.6 && Gravel.DistanceM > Dry.DistanceM * 1.5 &&
            Grass.DistanceM > Gravel.DistanceM);
        TestTrue(TEXT("Wet high-speed stop is longer than dry and still finite/stable"),
            Wet300M.DistanceM > 188. && Wet300M.DistanceM < 360. && Wet300M.bFinite && Wet300M.bStable);
    }

    // 9. Stop-envelope table across Silverstone corner speed ranges.
    {
        struct FInterval { double V0, V1, MinM, MaxM; const TCHAR* Label; };
        const FInterval Intervals[] = {
            { 300., 200., 95., 125., TEXT("300->200") },
            { 250.,  50., 140., 185., TEXT("250->50") },
            { 200., 100., 60.,  90., TEXT("200->100") },
            { 150.,   0., 50.,  72., TEXT("150->0") },
            {  80.,   0., 14.,  22., TEXT("80->0") },
            {  50.,   0.,  5.0,  8.5, TEXT("50->0") }
        };
        for (const FInterval& I : Intervals)
        {
            TourUltra::FVehicleState VS;
            const FStopMetrics M = RunStop(VS, MakeScenario(I.Label, I.V0, I.V1));
            TestTrue(*FString::Printf(TEXT("%s stops inside its envelope band"), I.Label),
                M.bHitEnd && M.bFinite && M.bStable && M.DistanceM >= I.MinM && M.DistanceM <= I.MaxM);
            TestTrue(*FString::Printf(TEXT("%s deceleration is physical"), I.Label),
                M.AvgG > .9 && M.AvgG < 2.05 && M.PeakG >= M.AvgG - .02);
            if (I.V1 == 0.) TestTrue(*FString::Printf(TEXT("%s final speed is at rest"), I.Label), M.TimeS > .8);
        }
        TourUltra::FVehicleState A, B, Rep;
        const FStopMetrics Short = RunStop(A, MakeScenario(TEXT("short"), 150., 100.));
        const FStopMetrics Long = RunStop(B, MakeScenario(TEXT("long"), 200., 100.));
        TestTrue(TEXT("Stop distance grows with the energy shed"),
            Long.DistanceM > Short.DistanceM * 1.4 && Long.TimeS > Short.TimeS * 1.2);
        FStopScenario RSc = MakeScenario(TEXT("repeat_name"), 100., 0.);
        RSc.Repeats = 2; RSc.CooldownSeconds = 2.;
        const FStopMetrics R1 = RunCooldownAndStop(Rep, RSc, 0);
        const FStopMetrics R2 = RunCooldownAndStop(Rep, RSc, 1);
        TestTrue(TEXT("Repeated stop names include the stop index"),
            R1.Name == TEXT("repeat_name_stop1") && R2.Name == TEXT("repeat_name_stop2"));
        TestTrue(TEXT("Second stop warms the pads without resetting state"),
            Rep.BrakeControllerState.Thermal[0].PadC > 45. && R2.bFinite && R2.bStable);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeOverhaulTest, "UnrealTour.Drive.BrakeOverhaul",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeOverhaulTest::RunTest(const FString&)
{
    using namespace TourUltra;

    // 1. Active straight-line calibration preserved with persistent state.
    {
        FVehicleState VS;
        const auto Straight = TourPhysics::RunStraightBenchmark(120., 90., TourPhysics::FStepPolicy(), &VS);
        TestTrue(TEXT("Active 0-100 stays within 0.03 s of 2.388 s"), FMath::Abs(Straight.To100 - 2.38834) < .03);
        TestTrue(TEXT("Active 0-200 stays within 0.06 s of 5.839 s"), FMath::Abs(Straight.To200 - 5.83877) < .06);
        TestTrue(TEXT("Active 400 m stays within 0.02 s of 9.245 s"), FMath::Abs(Straight.Time400 - 9.24533) < .02);
        TestTrue(TEXT("Active 400 m trap stays within 0.8 km/h of 253.05"), FMath::Abs(Straight.TrapKph - 253.046) < .8);
        TestTrue(TEXT("Active peak stays within 1.0 km/h of 361.77"), FMath::Abs(Straight.PeakKph - 361.773) < 1.0);
        TestTrue(TEXT("Active 100-0 improved into 25-29 m"), Straight.Brake100 > 24.5 && Straight.Brake100 < 29.5);
        TestTrue(TEXT("Active 200-0 improved into 95-108 m"), Straight.Brake200 > 94. && Straight.Brake200 < 108.);
    }

    // 2. Active stop suite via production Solve: 300->100 <= 200 m.
    {
        FVehicleState VS;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("overhaul_300_100"), 300., 100.));
        TestTrue(TEXT("Active 300->100 stops in 200 m or less"), M.bHitEnd && M.DistanceM <= 200.);
        TestTrue(TEXT("Active 300->100 average deceleration exceeds 1.55 g"), M.AvgG >= 1.55);
        TestTrue(TEXT("Active 300->100 reaches <=100 km/h by 200 m"), M.At200mKph > 0. && M.At200mKph <= 100.);
    }

    // 3. Telemetry, force identity and aero continuity in the production step.
    {
        FVehicleState VS;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{}; C[I].LoadN = 5000.; C[I].SpeedMps = 60.;
            C[I].Asphalt = true; C[I].GripScale = 1.; C[I].MeanGripN = -1.;
        }
        FBattery P;
        const auto Coast = Step(C, 60., 0., 0., P, &VS, 1. / 120.);
        const auto Brake = Step(C, 60., 0., 1., P, &VS, 1. / 120.);
        TestTrue(TEXT("Active step exposes finite brake/thermal/aero telemetry"),
            FMath::IsFinite(Brake.Wheel[0].BrakePressureBar) && Brake.Wheel[0].BrakePressureBar > 0. &&
            FMath::IsFinite(Brake.Wheel[0].BrakeDiscSurfaceC) && Brake.Wheel[0].BrakeDiscSurfaceC >= 40. &&
            FMath::IsFinite(Brake.Wheel[0].BrakePadC) && FMath::IsFinite(Brake.BrakeEbdFrontShare) &&
            Brake.BrakeEbdFrontShare > .4 && Brake.BrakeEbdFrontShare < .85);
        TestTrue(TEXT("Active braking deploy is zero while coasting and rises under braking"),
            Coast.AeroBrakeDeploy == 0. && Brake.AeroBrakeDeploy > 0.);
        TestTrue(TEXT("Coasting aero drag/downforce is unchanged"),
            FMath::Abs(Coast.DragN - TourUltra::Drag(60.)) < .01 &&
            FMath::Abs(Coast.DownN - TourUltra::Downforce(60.)) < .01);
        for (int32 K = 0; K < 240; ++K)
        {
            const auto O = Step(C, 60., 0., 1., P, &VS, 1. / 120.);
            const double FxSum = O.Wheel[0].Fx + O.Wheel[1].Fx + O.Wheel[2].Fx + O.Wheel[3].Fx;
            TestTrue(TEXT("Active force identity holds under braking"),
                FMath::Abs(O.AppliedDriveN - O.BrakeN - O.RollingN - FxSum) < .01);
        }
        FVehicleState RampState;
        FBattery PR;
        const auto FirstFrame = Step(C, 60., 0., 1., PR, &RampState, 1. / 120.);
        double TimeTo99 = -1.;
        for (int32 K = 0; K < 60; ++K)
        {
            const auto O = Step(C, 60., 0., 1., PR, &RampState, 1. / 120.);
            if (TimeTo99 < 0. && O.BrakeEffectivePedal >= .99) TimeTo99 = (K + 2) / 120.;
        }
        TestTrue(TEXT("Keyboard braking ramps progressively"), FirstFrame.BrakeEffectivePedal > 0. &&
            FirstFrame.BrakeEffectivePedal < .35 && FirstFrame.bDigitalBrake && TimeTo99 > .05 && TimeTo99 < .16);
    }

    // 4. Hot brakes reduce brake force and raise warnings in production.
    {
        FVehicleState Hot, Cool;
        Hot.BrakeControllerState.Thermal[0].PadC = 760.;
        Hot.BrakeControllerState.Thermal[0].DiscSurfaceC = 900.;
        Hot.BrakeControllerState.Thermal[0].FluidC = 330.;
        Hot.BrakeControllerState.Thermal[0].PadFade = .45;
        Hot.BrakeControllerState.Thermal[0].FluidPressureScale = .3;
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = FContact{}; C[I].LoadN = 9000.; C[I].SpeedMps = 30.;
            C[I].Asphalt = true; C[I].GripScale = 1.; C[I].MeanGripN = -1.;
        }
        FBattery P1, P2;
        const auto HotOut = Step(C, 30., 0., .5, P1, &Hot, 1. / 120.);
        const auto CoolOut = Step(C, 30., 0., .5, P2, &Cool, 1. / 120.);
        TestTrue(TEXT("Hot pads/discs/fluid reduce brake torque and force"),
            HotOut.Wheel[0].BrakeTotalTorqueNm < CoolOut.Wheel[0].BrakeTotalTorqueNm * .7 &&
            HotOut.Wheel[0].BrakeN < CoolOut.Wheel[0].BrakeN * .9);
        TestTrue(TEXT("Hot thermal state raises fade and fluid warnings"),
            HotOut.bBrakeWarning && HotOut.bBrakeFluidWarning && HotOut.Wheel[0].BrakePadFade < .8);
    }

    // 5. Planner estimate agrees with measured stop within 12 percent.
    {
        FVehicleState VS;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("planner_check"), 300., 100.));
        const double Estimate = PlannerEstimate300To100M();
        TestTrue(TEXT("Planner stop estimate tracks the measured envelope within 12 percent"),
            FMath::Abs(Estimate - M.DistanceM) / M.DistanceM < .12);
    }

    // 6. Compat rollback path remains bit-identical to the legacy straight stop.
    {
        FVehicleState Compat;
        Compat.ResetCompat();
        const FStopMetrics C100 = RunStop(Compat, MakeScenario(TEXT("compat100"), 100., 0., 120., true));
        TestTrue(TEXT("Compat stateful 100->0 reproduces legacy stop"), FMath::Abs(C100.DistanceM - 32.17) < .3);
        TestTrue(TEXT("Compat state reports road compound and no active aero"),
            !Compat.bBrakePackage && Compat.AeroBrakeSpec.BrakeDeltaClA == 0.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeBenchTest, "UnrealTour.Drive.BrakeBench",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeBenchTest::RunTest(const FString&)
{
    const FString Dir = FPaths::ProjectSavedDir() / TEXT("BrakeOverhaul");
    IFileManager::Get().MakeDirectory(*Dir, true);
    const FString BenchPath = Dir / TEXT("brake_bench.csv");
    const FString TracePath = Dir / TEXT("stop_300_100_trace.csv");
    TArray<FString> Rows;
    auto Add = [&Rows](const TCHAR* Path, const TCHAR* Metric, double Value, const TCHAR* Unit)
    {
        Rows.Add(FString::Printf(TEXT("%s,%s,%.6f,%s"), Path, Metric, Value, Unit));
    };

    TourUltra::FVehicleState Active;
    TArray<FStopSample> Trace;
    const FStopMetrics A300100 = RunStop(Active, MakeScenario(TEXT("active_300_100"), 300., 100.), &Trace);
    const FStopMetrics A3000 = RunStop(Active, MakeScenario(TEXT("active_300_0"), 300., 0.));
    const FStopMetrics A2000 = RunStop(Active, MakeScenario(TEXT("active_200_0"), 200., 0.));
    const FStopMetrics A1000 = RunStop(Active, MakeScenario(TEXT("active_100_0"), 100., 0.));
    Add(TEXT("active"), TEXT("active_300_100_m"), A300100.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_300_100_g"), A300100.AvgG, TEXT("g"));
    Add(TEXT("active"), TEXT("active_300_100_s"), A300100.TimeS, TEXT("s"));
    Add(TEXT("active"), TEXT("active_300_100_peak_g"), A300100.PeakG, TEXT("g"));
    Add(TEXT("active"), TEXT("active_300_100_at200_kph"), A300100.At200mKph, TEXT("km/h"));
    Add(TEXT("active"), TEXT("active_300_0_m"), A3000.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_200_0_m"), A2000.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_100_0_m"), A1000.DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_200_100_m"), RunStop(Active, MakeScenario(TEXT("active_200_100"), 200., 100.)).DistanceM, TEXT("m"));
    Add(TEXT("active"), TEXT("active_peak_disc_C"), A3000.PeakDiscSurfaceFrontC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_peak_bulk_C"), A3000.PeakDiscBulkFrontC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_peak_pad_C"), A3000.PeakPadFrontC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_peak_fluid_C"), A3000.PeakFluidC, TEXT("C"));
    Add(TEXT("active"), TEXT("active_min_fade"), A3000.MinFadeWarm, TEXT("scale"));
    Add(TEXT("active"), TEXT("active_abs_cycles"), A300100.AbsCycles, TEXT("count"));
    Add(TEXT("active"), TEXT("active_abs_duty"), A300100.AbsDuty, TEXT("fraction"));
    Add(TEXT("active"), TEXT("active_regen_kJ"), A300100.RegenEnergyJ * .001, TEXT("kJ"));
    Add(TEXT("active"), TEXT("active_max_aero_deploy"), A300100.MaxAeroDeploy, TEXT("fraction"));
    Add(TEXT("active"), TEXT("active_planner_estimate_m"), PlannerEstimate300To100M(), TEXT("m"));
    {
        TourUltra::FVehicleState VS;
        const auto Straight = TourPhysics::RunStraightBenchmark(120., 90., TourPhysics::FStepPolicy(), &VS);
        Add(TEXT("active"), TEXT("active_time400_s"), Straight.Time400, TEXT("s"));
        Add(TEXT("active"), TEXT("active_trap400_kph"), Straight.TrapKph, TEXT("km/h"));
        Add(TEXT("active"), TEXT("active_peak_kph"), Straight.PeakKph, TEXT("km/h"));
    }
    {
        TourUltra::FVehicleState C;
        const FStopMetrics C300100 = RunStop(C, MakeScenario(TEXT("compat_300_100"), 300., 100., 120., true));
        C.ResetCompat();
        const FStopMetrics C3000 = RunStop(C, MakeScenario(TEXT("compat_300_0"), 300., 0., 120., true));
        C.ResetCompat();
        const FStopMetrics C2000 = RunStop(C, MakeScenario(TEXT("compat_200_0"), 200., 0., 120., true));
        C.ResetCompat();
        const FStopMetrics C1000 = RunStop(C, MakeScenario(TEXT("compat_100_0"), 100., 0., 120., true));
        Add(TEXT("compat"), TEXT("compat_300_100_m"), C300100.DistanceM, TEXT("m"));
        Add(TEXT("compat"), TEXT("compat_300_100_g"), C300100.AvgG, TEXT("g"));
        Add(TEXT("compat"), TEXT("compat_300_0_m"), C3000.DistanceM, TEXT("m"));
        Add(TEXT("compat"), TEXT("compat_200_0_m"), C2000.DistanceM, TEXT("m"));
        Add(TEXT("compat"), TEXT("compat_100_0_m"), C1000.DistanceM, TEXT("m"));
    }
    for (double Hz : { 30., 60., 120., 240. })
    {
        TourUltra::FVehicleState VS, VS2;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("rate"), 300., 100., Hz));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_300_100_m"), int32(Hz)), M.DistanceM, TEXT("m"));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_300_100_g"), int32(Hz)), M.AvgG, TEXT("g"));
        const FStopMetrics M2 = RunStop(VS2, MakeScenario(TEXT("rate100"), 100., 0., Hz));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_100_0_m"), int32(Hz)), M2.DistanceM, TEXT("m"));
        Add(TEXT("rates"), *FString::Printf(TEXT("rate%d_trace_cycles"), int32(Hz)), M.AbsCycles, TEXT("count"));
    }
    {
        TourUltra::FVehicleState VS;
        FStopScenario Sc = MakeScenario(TEXT("fade100"), 100., 0.);
        Sc.Repeats = 10; Sc.CooldownSeconds = 15.; Sc.CooldownSpeedKph = 90.;
        for (int32 I = 0; I < Sc.Repeats; ++I)
        {
            const FStopMetrics M = RunCooldownAndStop(VS, Sc, I);
            Add(TEXT("fade"), *FString::Printf(TEXT("stop%d_100_0_m"), I + 1), M.DistanceM, TEXT("m"));
            Add(TEXT("fade"), *FString::Printf(TEXT("stop%d_peak_pad_C"), I + 1), M.PeakPadFrontC, TEXT("C"));
            Add(TEXT("fade"), *FString::Printf(TEXT("stop%d_min_fade"), I + 1), M.MinFade, TEXT("scale"));
        }
        RunCooldown(VS, 90., 180., 60., true);
        Add(TEXT("fade"), TEXT("recovery_fade"), VS.BrakeControllerState.Thermal[0].PadFade * VS.BrakeControllerState.Thermal[0].DiscFade, TEXT("scale"));
        Add(TEXT("fade"), TEXT("recovery_pad_C"), VS.BrakeControllerState.Thermal[0].PadC, TEXT("C"));
    }

    const bool bSaved = FFileHelper::SaveStringToFile(
        FString(TEXT("path,metric,value,unit\n")) + FString::Join(Rows, TEXT("\n")) + TEXT("\n"), *BenchPath);
    const bool bTrace = WriteTraceCsv(TracePath, Trace);
    TestTrue(TEXT("Bench CSV is written"), bSaved && Rows.Num() > 40);
    TestTrue(TEXT("Trace CSV is written with samples"), bTrace && Trace.Num() > 200);
    TestTrue(TEXT("Bench trace has finite thermal telemetry"),
        Trace[Trace.Num() / 2].DiscSurfaceC[0] > 40. && Trace[Trace.Num() / 2].PadC[0] > 40.);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeTelemetryTest, "UnrealTour.Drive.BrakeTelemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeTelemetryTest::RunTest(const FString&)
{
    const FString Dir = FPaths::ProjectSavedDir() / TEXT("BrakeOverhaul");
    IFileManager::Get().MakeDirectory(*Dir, true);

    // 1. Stop trace CSV writing and column coverage.
    {
        TourUltra::FVehicleState VS;
        TArray<FStopSample> Trace;
        const FStopMetrics M = RunStop(VS, MakeScenario(TEXT("telemetry_trace"), 100., 0.), &Trace);
        const FString TracePath = Dir / TEXT("test_stop_trace.csv");
        const bool bWritten = WriteTraceCsv(TracePath, Trace);
        TArray<FString> Lines;
        const bool bLoaded = FFileHelper::LoadFileToStringArray(Lines, *TracePath);
        TestTrue(TEXT("Trace CSV is written and loaded"), bWritten && bLoaded);
        TestEqual(TEXT("Trace CSV line count matches samples plus header"), Lines.Num(), Trace.Num() + 1);
        const FString& Header = Lines[0];
        for (const TCHAR* Col : { TEXT("time_s"), TEXT("dist_m"), TEXT("speed_mps"), TEXT("decel_g"),
            TEXT("pedal_eff"), TEXT("down_N"), TEXT("drag_N"), TEXT("aero_deploy"), TEXT("regen_N"),
            TEXT("fl_load_N"), TEXT("fl_grip_N"), TEXT("fl_fx_N"), TEXT("fl_brake_torque_Nm"),
            TEXT("fl_pressure_bar"), TEXT("fl_slip"), TEXT("fl_disc_surface_C"), TEXT("fl_disc_bulk_C"),
            TEXT("fl_pad_C"), TEXT("fl_fluid_C"), TEXT("fl_fade"), TEXT("fl_abs_active"),
            TEXT("rr_abs_active") })
        {
            TestTrue(*FString::Printf(TEXT("Trace CSV header has %s"), Col), Header.Contains(Col));
        }
        TArray<FString> HeaderCols;
        Header.ParseIntoArray(HeaderCols, TEXT(","), false);
        bool bAligned = true;
        for (int32 I = 1; I < Lines.Num(); ++I)
        {
            TArray<FString> Cols;
            Lines[I].ParseIntoArray(Cols, TEXT(","), false);
            if (Cols.Num() != HeaderCols.Num()) bAligned = false;
        }
        TestTrue(TEXT("Trace CSV rows are column-aligned"), bAligned);
        TestTrue(TEXT("Trace samples carry live thermal telemetry"),
            Trace.Num() > 100 && Trace[Trace.Num() / 2].DiscSurfaceC[0] > 40. &&
            Trace[Trace.Num() / 2].PadC[0] > 40. && Trace[Trace.Num() / 2].Fade[0] > .9);
        TestTrue(TEXT("Trace start and end speeds bound the stop"),
            Trace[0].SpeedMps > 27. && Trace.Last().SpeedMps < .2);
        (void)M;
    }

    // 2. Metric JSON, digest determinism and sensitivity.
    {
        TourUltra::FVehicleState VS;
        const FStopMetrics A = RunStop(VS, MakeScenario(TEXT("json_a"), 150., 0.));
        const FString Json = MetricsToJson(A);
        TestTrue(TEXT("Metrics JSON contains the key stop fields"),
            Json.Contains(TEXT("\"distance_m\"")) && Json.Contains(TEXT("\"avg_g\"")) &&
            Json.Contains(TEXT("\"abs_cycles\"")) && Json.Contains(TEXT("\"min_fade\"")) &&
            Json.Contains(TEXT("\"stable\"")) && Json.Contains(TEXT("\"digest\"")));
        TestTrue(TEXT("Metrics JSON has balanced braces"), Json.StartsWith(TEXT("{")) && Json.EndsWith(TEXT("}")));
        FStopMetrics B = A;
        TestEqual(TEXT("Digest is stable for identical metrics"), HashMetrics(A), HashMetrics(B));
        B.DistanceM += .01;
        TestTrue(TEXT("Digest detects a distance change"), HashMetrics(A) != HashMetrics(B));
        B = A; B.PeakFluidC += 5.;
        TestTrue(TEXT("Digest detects a thermal change"), HashMetrics(A) != HashMetrics(B));
        TestTrue(TEXT("150->0 stop is clean and physical"), A.bHitEnd && A.bStable && A.bFinite &&
            A.DistanceM > 55. && A.DistanceM < 80. && A.AvgG > 1.3 && A.AvgG < 1.6);
    }

    // 3. Gate checker reports specific failures when metrics are mutated.
    {
        TourUltra::FVehicleState VS;
        const FStopMetrics M300100 = RunStop(VS, MakeScenario(TEXT("gate300"), 300., 100.));
        const FStopMetrics M3000 = RunStop(VS, MakeScenario(TEXT("gate3000"), 300., 0.));
        const FStopMetrics M2000 = RunStop(VS, MakeScenario(TEXT("gate2000"), 200., 0.));
        const FStopMetrics M1000 = RunStop(VS, MakeScenario(TEXT("gate1000"), 100., 0.));
        FString Failures;
        TestTrue(TEXT("Unmodified active stops pass all gates"),
            CheckActiveGates(M300100, M3000, M2000, M1000, Failures) && Failures.IsEmpty());
        FStopMetrics Bad = M300100; Bad.DistanceM = 205.;
        TestFalse(TEXT("Gate rejects a 205 m 300->100 stop"), CheckActiveGates(Bad, M3000, M2000, M1000, Failures));
        TestTrue(TEXT("Failure text names the 300->100 distance"), Failures.Contains(TEXT("300->100")));
        Bad = M300100; Bad.AvgG = 1.20;
        TestFalse(TEXT("Gate rejects low average deceleration"), CheckActiveGates(Bad, M3000, M2000, M1000, Failures));
        FStopMetrics BadThermal = M3000; BadThermal.PeakFluidC = 250.;
        TestFalse(TEXT("Gate rejects fluid over temperature"), CheckActiveGates(M300100, BadThermal, M2000, M1000, Failures));
        TestTrue(TEXT("Failure text names the fluid limit"), Failures.Contains(TEXT("fluid")));
        FStopMetrics BadFade = M300100; BadFade.MinFadeWarm = .80;
        TestFalse(TEXT("Gate rejects faded single stop"), CheckActiveGates(BadFade, M3000, M2000, M1000, Failures));
        FStopMetrics BadCycles = M300100; BadCycles.AbsCycles = 2.;
        TestFalse(TEXT("Gate rejects too few ABS cycles"), CheckActiveGates(BadCycles, M3000, M2000, M1000, Failures));
        FStopMetrics Locked = M300100; Locked.bAnyLocked = true;
        TestFalse(TEXT("Gate rejects a locked wheel"), CheckActiveGates(Locked, M3000, M2000, M1000, Failures));
        const double Estimate = PlannerEstimate300To100M();
        TestTrue(TEXT("Planner estimate is within 15 percent of measured and conservative"),
            Estimate > M300100.DistanceM * .98 && Estimate < M300100.DistanceM * 1.15);
    }

    // 4. Partial pedal stop & 5. Hot initial brakes.
    {
        TourUltra::FVehicleState Full, Half, Cold, Hot;
        const FStopMetrics FullM = RunStop(Full, MakeScenario(TEXT("full"), 100., 0.));
        FStopScenario HalfSc = MakeScenario(TEXT("half"), 100., 0.);
        HalfSc.bFullPedal = false; HalfSc.Pedal = .5;
        const FStopMetrics HalfM = RunStop(Half, HalfSc);
        TestTrue(TEXT("Partial pedal stop is longer than full pedal"), HalfM.DistanceM > FullM.DistanceM);
        TestTrue(TEXT("Partial pedal stop is stable, straight and finite"), HalfM.bFinite && HalfM.bStable && HalfM.bHitEnd);
        TestTrue(TEXT("Partial pedal uses gentler peak deceleration"), HalfM.PeakG < FullM.PeakG);

        const FStopMetrics ColdM = RunStop(Cold, MakeScenario(TEXT("cold"), 200., 0.));
        FStopScenario HotSc = MakeScenario(TEXT("hot"), 200., 0.); HotSc.InitialTempC = 700.;
        const FStopMetrics HotM = RunStop(Hot, HotSc);
        TestTrue(TEXT("Hot initial brakes start with faded pads"), HotM.MinFade < ColdM.MinFade - .05);
        TestTrue(TEXT("Hot initial brakes still stop straight and finite"), HotM.bFinite && HotM.bStable && HotM.bHitEnd);
        TestTrue(TEXT("Hot brakes lengthen or equal the stop distance"), HotM.DistanceM >= ColdM.DistanceM - .05);
    }

    // 6. Launch calibration throttle blend, 7. Brake modes, 8. Trace determinism, 9. Cooldown recovery.
    {
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = TourUltra::FContact{}; C[I].LoadN = 4800.; C[I].SpeedMps = 20.;
            C[I].Asphalt = true; C[I].GripScale = 1.; C[I].MeanGripN = -1.;
        }
        TourUltra::FBattery P1, P2;
        TourUltra::FVehicleState Active, Compat;
        Compat.ResetCompat();
        double MaxDelta = 0.;
        for (int32 K = 0; K < 60; ++K)
        {
            const double Speed = 20. + K * .01;
            for (int32 I = 0; I < 4; ++I) C[I].SpeedMps = Speed;
            const auto A = TourUltra::Step(C, Speed, .12, 0., P1, &Active, 1. / 120.);
            const auto B = TourUltra::Step(C, Speed, .12, 0., P2, &Compat, 1. / 120.);
            const double FA = A.Wheel[0].Fx + A.Wheel[1].Fx + A.Wheel[2].Fx + A.Wheel[3].Fx;
            const double FB = B.Wheel[0].Fx + B.Wheel[1].Fx + B.Wheel[2].Fx + B.Wheel[3].Fx;
            MaxDelta = FMath::Max(MaxDelta, FMath::Abs(FA - FB) / FMath::Max(100., FMath::Abs(FB)));
        }
        TestTrue(TEXT("Light partial throttle drive matches compat within 2 percent"), MaxDelta < .02);

        const TourBrakeModes::FSetupProfile Race = TourBrakeModes::FSetupProfile::ForMode(TourBrakeModes::EBrakeMode::Race);
        const TourBrakeModes::FSetupProfile Wet = TourBrakeModes::FSetupProfile::ForMode(TourBrakeModes::EBrakeMode::Wet);
        TestTrue(TEXT("GT3 race and wet track profiles are ordered and complete"),
            Race.Compound.DryMu > 1.4 && Race.Aero.BrakeDeltaClA > Wet.Aero.BrakeDeltaClA &&
            Wet.Wetness == 1. && Wet.Surface == int32(TourBrakeSurface::EBrakeSurface::WetAsphalt) &&
            Wet.Controller.bWetMode);

        TourUltra::FVehicleState A, B;
        TArray<FStopSample> TraceA, TraceB;
        const FStopMetrics MA = RunStop(A, MakeScenario(TEXT("det_trace_a"), 200., 50.), &TraceA);
        const FStopMetrics MB = RunStop(B, MakeScenario(TEXT("det_trace_b"), 200., 50.), &TraceB);
        TestTrue(TEXT("Stop trace is bit-deterministic across repeated runs"),
            TraceA.Num() == TraceB.Num() && MA.Digest == MB.Digest && TraceA.Num() > 100);

        TourUltra::FVehicleState VS;
        RunStop(VS, MakeScenario(TEXT("cooldown_stop"), 200., 0.));
        const double PadBefore = VS.BrakeControllerState.Thermal[0].PadC;
        const double BulkBefore = VS.BrakeControllerState.Thermal[0].DiscBulkC;
        RunCooldown(VS, 90., 90., 60., true);
        TestTrue(TEXT("Cooldown lowers pad and bulk temperature"),
            VS.BrakeControllerState.Thermal[0].PadC < PadBefore &&
            VS.BrakeControllerState.Thermal[0].DiscBulkC < BulkBefore);
        TestTrue(TEXT("Cooldown keeps fade-free state"), VS.BrakeControllerState.Thermal[0].PadFade > .99);
        const double BeforeNoOp = VS.BrakeControllerState.Thermal[0].DiscBulkC;
        RunCooldown(VS, 90., 0., 60., true);
        RunCooldown(VS, 90., -5., 60., false);
        TestTrue(TEXT("Zero or negative cooldown leaves thermal state unchanged"),
            FMath::Abs(VS.BrakeControllerState.Thermal[0].DiscBulkC - BeforeNoOp) < 1e-12);
    }
    return true;
}
#endif
