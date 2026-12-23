#include "TourBrakeValidation.h"
#include "TourPhysicsCore.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"

namespace TourBrakeValidation
{
namespace
{
double Lerp(double A, double B, double F)
{
    return A + (B - A) * FMath::Clamp(F, 0., 1.);
}

TourContact::FBody MakeBody(double StartKph)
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
}

double FlatHeight(FVector, double& Beyond)
{
    Beyond = -1.;
    return 0.;
}

void ResetScenarioState(TourUltra::FVehicleState& State, const FStopScenario& Scenario)
{
    if (Scenario.bCompat)
    {
        State.ResetCompat();
    }
    else
    {
        State.Reset();
    }
    State.BrakeControllerConfig.Abs.bEnabled = Scenario.bAbsEnabled;
    if (!Scenario.bCompat && FMath::IsFinite(Scenario.InitialTempC) && Scenario.InitialTempC != 40.)
    {
        TourBrakeController::ResetState(State.BrakeControllerState, State.BrakeControllerConfig,
            Scenario.InitialTempC);
    }
}

FStopMetrics RunStop(TourUltra::FVehicleState& State, const FStopScenario& Scenario,
    TArray<FStopSample>* OutTrace)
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
    TourContact::FBody Body = MakeBody(Scenario.StartKph);
    M.ActualStartKph = Scenario.StartKph;
    TourUltra::FBattery Pack;
        TourContact::FControls C;
    C.Brake = Scenario.bFullPedal ? 1. : FMath::Clamp(Scenario.Pedal, 0., 1.);
    C.Pedal = 0.;
    C.Steer = 0.;
    C.Grip = 1.;
    const bool bOffSurface = Scenario.SurfaceKind == 2 || Scenario.SurfaceKind == 3 || Scenario.SurfaceKind == 4;
    C.Wetness = Scenario.Wetness;
    auto Height = [bOffSurface](FVector, double& Beyond)
    {
        Beyond = bOffSurface ? 1. : -1.;
        return 0.;
    };
    auto Classify = [bOffSurface, &Scenario](const TourContact::FPoint&)
    {
        return bOffSurface ? Scenario.SurfaceKind : 0;
    };
    int32 StartCycles[4] = {0, 0, 0, 0};
    for (int32 I = 0; I < 4; ++I) StartCycles[I] = State.BrakeControllerState.Abs[I].Cycles;
    const double RegenStartJ = State.RegenState.RegenEnergyJ;
    double PrevSpeed = V0, PrevX = 0., PrevTime = 0., PrevDecelG = 0.;
    double DutySum = 0., EbdSum = 0.;
    double EndX = 0., EndTime = 0.;
    bool bFinished = false;
    const int32 Frames = FMath::Clamp(FMath::RoundToInt32(Scenario.MaxSeconds * Hz), 1, 480 * 60);
    TArray<double> PeakHistory;
    PeakHistory.Reserve(8);
    for (int32 K = 0; K < Frames; ++K)
    {
        const double T = K * Dt;
        const double X0 = Body.X.X;
        const double Speed0 = Body.V.X;
        const TourPhysics::FSubstepPlan Plan = Scenario.bUseSubsteps ?
            TourPhysics::PlanSubsteps(Dt) : TourPhysics::FSubstepPlan{1, Dt, Dt};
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

        FStopSample S;
        bool bSample = OutTrace != nullptr;
        if (bSample)
        {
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
        }

        // Metrics accumulation.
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
            M.At200mKph = Lerp(Speed0, Speed1, F) * 3.6;
        }

        if (bSample && OutTrace)
        {
            OutTrace->Add(S);
        }

        // End condition: exact crossing interpolation for EndKph > 0.
        if (V1 > 0. && Speed0 > V1 && Speed1 <= V1)
        {
            const double F = (Speed0 - V1) / FMath::Max(1e-9, Speed0 - Speed1);
            EndX = Lerp(X0, X1, F);
            EndTime = Lerp(T, Time1, F);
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
        PrevSpeed = Speed1;
        PrevX = X1;
        PrevTime = Time1;
        PrevDecelG = InstG;
    }
    (void)PrevSpeed; (void)PrevX; (void)PrevTime; (void)PrevDecelG;

    M.bHitEnd = bFinished;
    M.DistanceM = EndX;
    M.TimeS = EndTime;
    if (M.At200mKph == 0. && M.DistanceM < 200. && V1 > 0.)
    {
        // The stop already reached the target speed before 200 m, so the
        // speed at 200 m is at or below the target; use the target as the
        // conservative upper bound for the 200 m board check.
        M.At200mKph = V1 * 3.6;
    }
    const double EndV = V1 > 0. ? V1 : .05;
    M.AvgG = (V0 * V0 - EndV * EndV) / (2. * FMath::Max(1e-6, M.DistanceM)) / 9.81;
    M.AbsDuty = M.Samples > 0 ? DutySum / double(M.Samples * 4) : 0.;
    M.MeanEbdFrontShare = M.Samples > 0 ? EbdSum / double(M.Samples) : .668;
    M.RegenEnergyJ = State.RegenState.RegenEnergyJ - RegenStartJ;
    double MaxCycleDelta = 0.;
    for (int32 I = 0; I < 4; ++I)
    {
        const int32 Delta = State.BrakeControllerState.Abs[I].Cycles - StartCycles[I];
        MaxCycleDelta = FMath::Max(MaxCycleDelta, double(Delta));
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
    TourContact::FBody Body = MakeBody(FMath::Max(0., SpeedKph));
    TourUltra::FBattery Pack;
    TourContact::FControls C;
    C.Grip = 1.;
    const int32 Frames = FMath::RoundToInt32(Seconds * Rate);
    for (int32 K = 0; K < Frames; ++K)
    {
        const double Dt = 1. / Rate;
        const TourPhysics::FSubstepPlan Plan = bUseSubsteps ?
            TourPhysics::PlanSubsteps(Dt) : TourPhysics::FSubstepPlan{1, Dt, Dt};
        TourContact::FResult R;
        TourContact::Solve(Body, C, Pack, Dt, Plan.Substeps, FlatHeight,
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, &State);
        Body.Advance(R.Force, R.Torque, Dt);
    }
}

FStopMetrics RunCooldownAndStop(TourUltra::FVehicleState& State, const FStopScenario& Scenario,
    int32 StopIndex, TArray<FStopSample>* OutTrace)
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
        const TCHAR* W[4] = {TEXT("fl"), TEXT("fr"), TEXT("rl"), TEXT("rr")};
        Out += FString::Printf(TEXT(",%s_load_N,%s_grip_N,%s_fx_N,%s_brake_torque_Nm,%s_pressure_bar,%s_slip,%s_disc_surface_C,%s_disc_bulk_C,%s_pad_C,%s_fluid_C,%s_fade,%s_abs_active"), W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I], W[I]);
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
}
