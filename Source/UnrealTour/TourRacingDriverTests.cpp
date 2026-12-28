#if WITH_DEV_AUTOMATION_TESTS
#include "TourRacingDriver.h"
#include "TourManual.h"
#include "Track/CircuitLayout.h"
#include "Track/TourTrackRegistry.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourBrakeHardware.h"
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRacingChecks,"UnrealTour.Drive.RacingPlan",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourRacingChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute Road;
    Road.Init(Samples,ATourTrack::HalfWidth);
    FRacingDriver Racer;
    FVehicleEnvelope Vehicle;
    Racer.Plan(Road,Vehicle,0.);
    double Top=0., LargestOffset=0.;
    for (int32 I=0; I<Samples.Num(); ++I)
    {
        const double Offset=(Racer.Line.Points[I]-Road.Points[I]).Size()*.01;
        const double Clearance=TourCircuit::FLayout::Width(I)*.01-Offset-Vehicle.HalfWidth;
        const double V=Racer.Speed[I];
        if (Clearance<TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM-.01 || !FMath::IsFinite(V) || V<5. || V*V*Racer.Curvature[I]>Vehicle.Grip*9.81)
        {
            AddError(FString::Printf(TEXT("Invalid line or speed at sample %d"),I));
            return false;
        }
        LargestOffset=FMath::Max(Offset,LargestOffset);
        Top=FMath::Max(Top,V);
    }
    TestTrue(TEXT("Planner uses available width"),LargestOffset>3.);
    TestTrue(TEXT("Uncapped straight"),Top*3.6>200.);
    TestTrue(TEXT("Line wraps at finish"),Racer.Line.At(0.).Equals(Racer.Line.At(Racer.Line.Length),.01));

    float Steering=0,Throttle=0,Brake=0;
    double Target=0.;
    auto Step=[&](double Slip)
    {
        Racer.Drive(1./60.,0,Racer.Line.At(0.),FVector2D(1,0),FVector2D(20.,0),0.,Slip,
                    145.,300.,10.,Steering,Throttle,Brake,Target);
    };
    Step(0.);
    TestTrue(TEXT("Target at the stripe"),FMath::IsNearlyEqual(Target,Racer.Speed[0]*3.6,.001));
    const double Dry=Target;
    const float DryPedal=Throttle;
    Step(.14);
    TestTrue(TEXT("Slip reduces goal and pedal"),Target<Dry && Throttle<DryPedal);
    const double Sliding=Target;
    Step(0.);
    TestTrue(TEXT("Progressive return to pace"),Target>Sliding && Target<Dry);

    Racer.Plan(Road,Vehicle,120.);
    for (double V : Racer.Speed)
        if (V*3.6>120.001) { AddError(TEXT("Exceeded explicit cap")); return false; }

    // A lower grip estimate changes both the apex and the approach.
    Vehicle.Grip*=.8;
    Racer.Plan(Road,Vehicle,0.);
    double ReducedTop=0.;
    for (double V : Racer.Speed) ReducedTop=FMath::Max(ReducedTop,V);
    TestTrue(TEXT("Reduced grip lowers reachable speed"),ReducedTop<Top);

    // Synthetic high power envelope. No change to the gameplay car.
    Vehicle=FVehicleEnvelope();
    Vehicle.DriveForce*=3.;
    Vehicle.Power*=3.;
    Vehicle.DrivenGripFraction=.95;
    Vehicle.RedlineMps=95.;
    Racer.Plan(Road,Vehicle,0.);
    double FastTop=0.;
    for (double V : Racer.Speed) FastTop=FMath::Max(FastTop,V);
    TestTrue(TEXT("Power and redline govern straight speed"),FastTop*3.6>300. && FastTop<=95.);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRacingAITiersTest,"UnrealTour.Drive.RacingAI",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourRacingAITiersTest::RunTest(const FString&)
{
    using namespace TourDrive;

    // 1. Named difficulty calibration profiles: strict physical ordering with zero fake speed caps.
    const FAIDifficultyProfile PLow = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::Low);
    const FAIDifficultyProfile PMed = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::Medium);
    const FAIDifficultyProfile PHigh = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High);

    EAIDifficulty Parsed = EAIDifficulty::Medium;
    TestTrue(TEXT("Parse Low"), ParseDifficulty(TEXT("Low"), Parsed) && Parsed == EAIDifficulty::Low);
    TestTrue(TEXT("Parse Medium"), ParseDifficulty(TEXT("medium"), Parsed) && Parsed == EAIDifficulty::Medium);
    TestTrue(TEXT("Parse High"), ParseDifficulty(TEXT("HIGH"), Parsed) && Parsed == EAIDifficulty::High);
    TestFalse(TEXT("Reject unknown difficulty"), ParseDifficulty(TEXT("alien"), Parsed));

    TestTrue(TEXT("Friction-circle grip utilization orders Low < Medium < High"),
        PLow.LateralUse < PMed.LateralUse && PMed.LateralUse < PHigh.LateralUse &&
        PLow.BrakeUse < PMed.BrakeUse && PMed.BrakeUse < PHigh.BrakeUse &&
        PLow.DownforceUse < PMed.DownforceUse && PMed.DownforceUse < PHigh.DownforceUse &&
        PLow.ThrottleGripUse < PMed.ThrottleGripUse && PMed.ThrottleGripUse < PHigh.ThrottleGripUse);
    TestTrue(TEXT("Out-in-out corridor expands Low -> Medium -> High, scales track-adaptively, and defaults to 0 kerb riding"),
        PLow.EdgeMarginM > PMed.EdgeMarginM && PMed.EdgeMarginM > PHigh.EdgeMarginM &&
        FMath::IsNearlyEqual(PHigh.EdgeMarginM, TourBrakePlanner::RacingLineCalibration::HighEdgeMarginM, 1.e-6) &&
        FMath::IsNearlyEqual(PMed.EdgeMarginM, TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM, 1.e-6) &&
        FMath::IsNearlyEqual(PLow.EdgeMarginM, TourBrakePlanner::RacingLineCalibration::LowEdgeMarginM, 1.e-6) &&
        FMath::IsNearlyEqual(PHigh.MaxOffsetM, TourBrakePlanner::RacingLineCalibration::TrackAdaptiveMaxOffsetGuardM, 1.e-6) &&
        FMath::IsNearlyEqual(PMed.MaxOffsetM, TourBrakePlanner::RacingLineCalibration::TrackAdaptiveMaxOffsetGuardM, 1.e-6) &&
        FMath::IsNearlyEqual(PLow.MaxOffsetM, TourBrakePlanner::RacingLineCalibration::TrackAdaptiveMaxOffsetGuardM, 1.e-6) &&
        PLow.ApexKerbAllowanceM == 0. && PMed.ApexKerbAllowanceM == 0. && PHigh.ApexKerbAllowanceM == 0. &&
        PLow.ExitKerbAllowanceM == 0. && PMed.ExitKerbAllowanceM == 0. && PHigh.ExitKerbAllowanceM == 0. &&
        PLow.ExitCurvatureWeight < PMed.ExitCurvatureWeight && PMed.ExitCurvatureWeight < PHigh.ExitCurvatureWeight &&
        PLow.CorridorBlend < PMed.CorridorBlend &&
        FMath::IsNearlyEqual(PHigh.CurvatureRateWeight, TourBrakePlanner::RacingLineCalibration::HighCurvatureRateWeight, 1.e-6) &&
        FMath::IsNearlyEqual(PLow.CurvatureRateWeight, TourBrakePlanner::RacingLineCalibration::LowCurvatureRateWeight, 1.e-6));
    TestTrue(TEXT("Trail-braking, pedal dynamics and limit-handling scale monotonically across tiers"),
        PLow.TrailBrakeExponent > PMed.TrailBrakeExponent && PMed.TrailBrakeExponent > PHigh.TrailBrakeExponent &&
        FMath::IsNearlyEqual(PHigh.TrailBrakeExponent, 0.50, 1.e-6) &&
        PLow.TrailBrakeBlend < PMed.TrailBrakeBlend && PMed.TrailBrakeBlend < PHigh.TrailBrakeBlend &&
        PLow.MaxBrakePedal < PMed.MaxBrakePedal && PMed.MaxBrakePedal < PHigh.MaxBrakePedal &&
        PLow.ThrottleRampPerS < PMed.ThrottleRampPerS && PMed.ThrottleRampPerS < PHigh.ThrottleRampPerS &&
        PLow.BrakeReleaseRatePerS < PMed.BrakeReleaseRatePerS && PMed.BrakeReleaseRatePerS < PHigh.BrakeReleaseRatePerS &&
        PLow.SteerBandwidthHz < PMed.SteerBandwidthHz && PMed.SteerBandwidthHz < PHigh.SteerBandwidthHz &&
        PLow.StanleyGainPerS < PMed.StanleyGainPerS && PMed.StanleyGainPerS < PHigh.StanleyGainPerS &&
        PLow.CountersteerGain < PMed.CountersteerGain && PMed.CountersteerGain < PHigh.CountersteerGain &&
        PLow.FrontWashoutLimitGain < PMed.FrontWashoutLimitGain && PMed.FrontWashoutLimitGain < PHigh.FrontWashoutLimitGain &&
        PLow.SlipReserveStartRad < PMed.SlipReserveStartRad && PMed.SlipReserveStartRad < PHigh.SlipReserveStartRad &&
        PLow.RecoveryStartM < PMed.RecoveryStartM && PMed.RecoveryStartM < PHigh.RecoveryStartM &&
        PLow.PaceJitterAmplitude > PMed.PaceJitterAmplitude && PHigh.PaceJitterAmplitude == 0. &&
        PLow.LineJitterAmplitudeM > PMed.LineJitterAmplitudeM && PHigh.LineJitterAmplitudeM == 0.);

    // 2. Out-in-out racing line & physics-coupled speed profile on Silverstone for BOTH GT3 and SU7.
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute Road;
    Road.Init(Samples, ATourTrack::HalfWidth);
    const int32 N = Samples.Num();

    // Compute centerline RMS curvature for measurable curvature-reduction check.
    double CenterRmsCurv = 0.;
    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D A = Road.Points[I] - Road.Points[(I + N - 4) % N];
        const FVector2D B = Road.Points[(I + 4) % N] - Road.Points[I];
        const double K = 200. * FMath::Abs(FVector2D::CrossProduct(A, B)) / (A.Size() * B.Size() * (A + B).Size());
        CenterRmsCurv += K * K;
    }
    CenterRmsCurv = FMath::Sqrt(CenterRmsCurv / N);

    auto EstimateLapSeconds = [](const FRacingDriver& Driver) -> double
    {
        double T = 0.;
        const int32 Count = Driver.Speed.Num();
        for (int32 I = 0; I < Count; ++I)
        {
            const double DsM = .01 * (Driver.Line.Stations[I + 1] - Driver.Line.Stations[I]);
            const double VAvg = .5 * (Driver.Speed[I] + Driver.Speed[(I + 1) % Count]);
            T += DsM / FMath::Max(1., VAvg);
        }
        return T;
    };

    auto RmsCurvature = [](const FRacingDriver& Driver) -> double
    {
        double SumSq = 0.;
        for (double K : Driver.Curvature) SumSq += K * K;
        return FMath::Sqrt(SumSq / FMath::Max(1, Driver.Curvature.Num()));
    };

    auto MaxOffsetM = [&](const FRacingDriver& Driver) -> double
    {
        double Peak = 0.;
        for (int32 I = 0; I < N; ++I)
            Peak = FMath::Max(Peak, (Driver.Line.Points[I] - Road.Points[I]).Size() * .01);
        return Peak;
    };

    // Test both GT3 and SU7 envelopes.
    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);
    TestTrue(TEXT("GT3 planner envelope carries Step 9 staggered RearLoadRefN and Brembo hardware torques"),
        FMath::IsNearlyEqual(Gt3Env.RearLoadRefN, Gt3State.RearLoadRefN, 1.e-3) &&
        Gt3Env.RearLoadRefN > Gt3Env.LoadRefN + 400. &&
        FMath::IsNearlyEqual(Gt3Env.BuildBrakeEnvelope().RearLoadRefN, Gt3State.RearLoadRefN, 1.e-3) &&
        FMath::IsNearlyEqual(Gt3Env.BrakeTorqueFrontNm,
            TourBrakeHardware::FullPedalTorqueNm(Gt3State.BrakeControllerConfig.Hardware, true), 1.e-3) &&
        FMath::IsNearlyEqual(Gt3Env.BrakeTorqueRearNm,
            TourBrakeHardware::FullPedalTorqueNm(Gt3State.BrakeControllerConfig.Hardware, false), 1.e-3));

    FVehicleEnvelope Su7Env;
    Su7Env.UseUltra(1.0, false, TEXT("race"));

    for (const TPair<const TCHAR*, FVehicleEnvelope>& Pair :
        TArray<TPair<const TCHAR*, FVehicleEnvelope>>{{TEXT("GT3"), Gt3Env}, {TEXT("SU7"), Su7Env}})
    {
        FRacingDriver DLow, DMed, DHigh;
        DLow.Plan(Road, Pair.Value, 0., EAIDifficulty::Low);
        DMed.Plan(Road, Pair.Value, 0., EAIDifficulty::Medium);
        DHigh.Plan(Road, Pair.Value, 0., EAIDifficulty::High);

        const double TLow = EstimateLapSeconds(DLow);
        const double TMed = EstimateLapSeconds(DMed);
        const double THigh = EstimateLapSeconds(DHigh);
        const double OffLow = MaxOffsetM(DLow);
        const double OffMed = MaxOffsetM(DMed);
        const double OffHigh = MaxOffsetM(DHigh);
        const double KLow = RmsCurvature(DLow);
        const double KMed = RmsCurvature(DMed);
        const double KHigh = RmsCurvature(DHigh);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR AI PLAN %s lap_est(L/M/H)=%.2f/%.2f/%.2fs maxOff=%.2f/%.2f/%.2fm rmsK=%.5f/%.5f/%.5f (ctr=%.5f)"),
            Pair.Key, TLow, TMed, THigh, OffLow, OffMed, OffHigh, KLow, KMed, KHigh, CenterRmsCurv);

        // Bounds check across all knots on all tiers: strictly inside painted white line (0 kerb riding).
        for (const FRacingDriver* D : {&DLow, &DMed, &DHigh})
        {
            for (int32 I = 0; I < N; ++I)
            {
                const double Off = (D->Line.Points[I] - Road.Points[I]).Size() * .01;
                const double HalfW = TourCircuit::FLayout::Width(I) * .01;
                const double Margin = HalfW - Off - Pair.Value.HalfWidth;
                if (Margin < 0.20 || !FMath::IsFinite(D->Speed[I]) || D->Speed[I] < 5.)
                {
                    AddError(FString::Printf(TEXT("%s tier %s out-of-bounds at %d (off=%.2f margin=%.2f)"),
                        Pair.Key, DifficultyName(D->Difficulty), I, Off, Margin));
                    return false;
                }
            }
        }

        TestTrue(FString::Printf(TEXT("%s out-in-out reduces RMS curvature vs centerline"), Pair.Key),
            KHigh < KMed && KMed < KLow && KLow < CenterRmsCurv * .98);
        TestTrue(FString::Printf(TEXT("%s lateral excursion grows Low < Medium < High"), Pair.Key),
            OffLow < OffMed && OffMed < OffHigh && OffHigh > 4.80);
        TestTrue(FString::Printf(TEXT("%s planned lap time strictly monotonic High < Medium < Low"), Pair.Key),
            THigh < TMed - 2.0 && TMed < TLow - 4.0);
    }

    // 3. Trail-braking telemetry: High smoothly bleeds brake alongside steering turn-in along friction ellipse.
    {
        FRacingDriver DHigh, DLow;
        DHigh.Plan(Road, Gt3Env, 0., EAIDifficulty::High);
        DLow.Plan(Road, Gt3Env, 0., EAIDifficulty::Low);

        // Locate a braking-zone turn-in sample entering Abbey (230..275 m).
        int32 EntryIdx = 0;
        for (int32 I = 0; I < N; ++I)
        {
            const double Cs = DHigh.SharedPlan.Samples[I].CenterStationM;
            if (Cs >= 230. && Cs <= 275. && DHigh.SharedPlan.Samples[I].bBrakingZone && DHigh.Curvature[I] > .006)
            {
                EntryIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found GT3 Abbey braking-zone entry knot"), EntryIdx > 0);
        const FVector2D PosH = DHigh.Line.Points[EntryIdx];
        const FVector2D FwdH = (DHigh.Line.Points[(EntryIdx + 1) % N] - PosH).GetSafeNormal();
        const FVector2D PosL = DLow.Line.Points[EntryIdx];
        const FVector2D FwdL = (DLow.Line.Points[(EntryIdx + 1) % N] - PosL).GetSafeNormal();
        const double EntryVH = DHigh.Speed[EntryIdx] + 1.5;
        const double EntryVL = DLow.Speed[EntryIdx] + 1.5;

        // Sweep increasing cornering yaw rate (turn-in progression) and verify smooth brake-bleed.
        double PrevHighBrake = 1.5;
        int32 HighTrailSteps = 0;
        double HighMidBrake = 0., LowMidBrake = 0.;
        double HighMidShare = 0., LowMidShare = 0.;
        for (int32 StepIdx = 0; StepIdx < 5; ++StepIdx)
        {
            const double Yaw = 0.08 + StepIdx * 0.06; // rising lateral load into turn-in (RLat ~ 0.2..0.85)
            float SteerH = 0.f, ThrH = 0.f, BrkH = 0.f;
            float SteerL = 0.f, ThrL = 0.f, BrkL = 0.f;
            double TgtH = 0., TgtL = 0.;
            // Run several frames at this corner-entry point so steering filter settles.
            for (int32 K = 0; K < 12; ++K)
            {
                DHigh.Drive(1. / 60., EntryIdx, PosH, FwdH, FwdH * EntryVH, Yaw, 0.04, 145., 265., 14.,
                    SteerH, ThrH, BrkH, TgtH);
                DLow.Drive(1. / 60., EntryIdx, PosL, FwdL, FwdL * EntryVL, Yaw, 0.04, 145., 265., 14.,
                    SteerL, ThrL, BrkL, TgtL);
            }
            if (BrkH > 0.05f && FMath::Abs(SteerH) > 0.08f) ++HighTrailSteps;
            TestTrue(TEXT("High trail-brake bleeds smoothly as lateral load builds"), BrkH <= PrevHighBrake + 0.02);
            PrevHighBrake = BrkH;
            if (StepIdx == 2)
            {
                HighMidBrake = BrkH; LowMidBrake = BrkL;
                HighMidShare = DHigh.LastTelemetry.TrailBrakeShare;
                LowMidShare = DLow.LastTelemetry.TrailBrakeShare;
            }
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR TRAILBRAKE mid: highBrk=%.3f(share=%.3f) lowBrk=%.3f(share=%.3f) steps=%d"),
            HighMidBrake, HighMidShare, LowMidBrake, LowMidShare, HighTrailSteps);
        TestTrue(TEXT("High exhibits sustained simultaneous brake + steer trail-braking"), HighTrailSteps >= 3);
        TestTrue(TEXT("High maintains stronger trail-brake share into turn-in than Low"),
            HighMidBrake > LowMidBrake + 0.05 && HighMidShare > LowMidShare + 0.15);
    }

    // 4. Limit-handling oversteer countersteer & racecraft lateral-offset hook.
    {
        FRacingDriver DHigh, DLow;
        DHigh.Plan(Road, Gt3Env, 0., EAIDifficulty::High);
        DLow.Plan(Road, Gt3Env, 0., EAIDifficulty::Low);

        const FVector2D Pos = DHigh.Line.At(0.);
        const FVector2D Fwd(1., 0.);
        float SteerNeutral = 0.f, SteerOver = 0.f, SteerOverLow = 0.f;
        float ThrNeutral = 0.f, ThrOver = 0.f, ThrLow = 0.f;
        float Brk = 0.f;
        double Tgt = 0.;
        // Neutral straight velocity.
        DHigh.Drive(1. / 60., 0, Pos, Fwd, FVector2D(35., 0.), 0., 0.02, 145., 265., 14.,
            SteerNeutral, ThrNeutral, Brk, Tgt);
        // Right-turn oversteer: tail swinging left (Side = -4.5 m/s, YawRate = +0.55 rad/s -> RearSlip < -0.14 rad).
        for (int32 K = 0; K < 10; ++K)
        {
            DHigh.Drive(1. / 60., 0, Pos, Fwd, FVector2D(35., -4.5), 0.55, 0.14, 145., 265., 14.,
                SteerOver, ThrOver, Brk, Tgt);
            DLow.Drive(1. / 60., 0, Pos, Fwd, FVector2D(35., -4.5), 0.55, 0.14, 145., 265., 14.,
                SteerOverLow, ThrLow, Brk, Tgt);
        }
        TestTrue(TEXT("Oversteer triggers negative (left) countersteer and reduces throttle"),
            SteerOver < SteerNeutral - 0.10f && DHigh.LastTelemetry.CountersteerRad < -0.05 && ThrOver < ThrNeutral);
        TestTrue(TEXT("High countersteers more decisively than Low"), SteerOver < SteerOverLow);

        // Racecraft lateral-offset hook: smooth blend + track-edge safety clamping.
        FRacingDriver Racecraft;
        Racecraft.Plan(Road, Gt3Env, 0., EAIDifficulty::High);
        Racecraft.SetLateralOffset(2.0, 4.0);
        for (int32 K = 0; K < 60; ++K)
            Racecraft.Drive(1. / 60., 0, Pos, Fwd, FVector2D(40., 0.), 0., 0., 145., 265., 14.,
                SteerNeutral, ThrNeutral, Brk, Tgt);
        TestTrue(TEXT("Lateral offset blends smoothly to requested +2.0 m"),
            FMath::IsNearlyEqual(Racecraft.GetCurrentLateralOffsetM(), 2.0, 0.05) &&
            SteerNeutral > 0.02f);

        // Extreme offset (+10 m) must clamp safely inside edge-relative asphalt bounds.
        Racecraft.SetLateralOffset(10.0, 10.0);
        for (int32 K = 0; K < 60; ++K)
            Racecraft.Drive(1. / 60., 0, Pos, Fwd, FVector2D(40., 0.), 0., 0., 145., 265., 14.,
                SteerNeutral, ThrNeutral, Brk, Tgt);
        const double PlanOff0 = Racecraft.SharedPlan.Samples[0].LateralOffsetM;
        const double HalfW0 = Racecraft.SampleHalfWidthM(0);
        const double TotalApplied = FMath::Abs(PlanOff0 + Racecraft.LastTelemetry.LateralOffsetM);
        TestTrue(TEXT("Extreme racecraft offset clamps safely inside edge-relative track bounds"),
            TotalApplied <= HalfW0 - Gt3Env.HalfWidth - LateralControlCalibration::RacecraftSteerGuardInwardMarginM + 0.05);
    }

    // 5. Track-agnostic TUMFTM Minimum-Curvature QP on a synthetic 3,502-point Spa-scale circuit
    //    plus straight-line pre-downshift advisory safety checks.
    {
        constexpr int32 SpaSamples = 3502;
        TArray<FVector2D> SynthCenter;
        TArray<double> SynthHalfW, EmptyKerb;
        SynthCenter.Reserve(SpaSamples);
        SynthHalfW.Init(7.0, SpaSamples);
        for (int32 I = 0; I < SpaSamples; ++I)
        {
            const double T = 2. * UE_DOUBLE_PI * double(I) / SpaSamples;
            // Smooth cusp-free closed polar circuit (~6.1 km, 3,502 samples, min radius ~46 m).
            const double Rad = 820. + 240. * FMath::Cos(2. * T) + 140. * FMath::Sin(3. * T) + 55. * FMath::Cos(7. * T);
            SynthCenter.Emplace(Rad * FMath::Cos(T), Rad * FMath::Sin(T));
        }
        TArray<FVector2D> QpLine;
        TArray<double> QpOff, QpCurv;
        const TourBrakePlanner::FRacingLineConfig HighLineCfg = PHigh.ToLineConfig(1.0);
        TourBrakePlanner::SolveOutInOutLine(SynthCenter, SynthHalfW, EmptyKerb, EmptyKerb, HighLineCfg,
            QpLine, QpOff, QpCurv);
        TestEqual(TEXT("Track-agnostic TUMFTM QP solves arbitrary 3,502-sample loop"), QpLine.Num(), SpaSamples);
        double CtrSq = 0., QpSq = 0., MaxSynthOff = 0.;
        bool bAllFiniteAndBounded = true;
        for (int32 I = 0; I < SpaSamples; ++I)
        {
            const FVector2D A = SynthCenter[I] - SynthCenter[(I + SpaSamples - 4) % SpaSamples];
            const FVector2D B = SynthCenter[(I + 4) % SpaSamples] - SynthCenter[I];
            const double Denom = A.Size() * B.Size() * (A + B).Size();
            const double Kc = Denom > 1.e-9 ? (2. * FMath::Abs(FVector2D::CrossProduct(A, B)) / Denom) : 0.;
            CtrSq += Kc * Kc;
            QpSq += QpCurv[I] * QpCurv[I];
            MaxSynthOff = FMath::Max(MaxSynthOff, FMath::Abs(QpOff[I]));
            if (!FMath::IsFinite(QpOff[I]) || !FMath::IsFinite(QpCurv[I]) || FMath::Abs(QpOff[I]) > HighLineCfg.MaxOffsetM + 1.e-4)
                bAllFiniteAndBounded = false;
        }
        TestTrue(TEXT("Track-agnostic QP outputs finite, strictly bounded offsets on 7 km loop"), bAllFiniteAndBounded && MaxSynthOff > 3.5);
        TestTrue(TEXT("Track-agnostic QP strictly reduces RMS curvature on arbitrary circuit"), FMath::Sqrt(QpSq / SpaSamples) < FMath::Sqrt(CtrSq / SpaSamples) * 0.96);

        // Straight-line pre-downshift advisory check on GT3 mid-way through Stowe straight braking zone.
        FRacingDriver Gt3High;
        Gt3High.Plan(Road, Gt3Env, 0., EAIDifficulty::High);
        int32 StoweBrkIdx = 0;
        for (int32 I = 0; I < N; ++I)
        {
            const double Cs = Gt3High.SharedPlan.Samples[I].CenterStationM;
            if (Cs >= 4800. && Cs <= 4845. && Gt3High.SharedPlan.Samples[I].bBrakingZone)
            {
                StoweBrkIdx = I;
                break;
            }
        }
        TestTrue(TEXT("Found GT3 Stowe straight braking knot for advisory shift test"), StoweBrkIdx > 0);
        const auto& Prof = Gt3State.Profile;
        // At 54 m/s (194 km/h) in 6th gear entering Stowe braking zone, 5th gear RPM is ~6,438 rpm (safe <= 86% redline)
        // while planned speed 54 m ahead drops well below 50 m/s -> advisory -1 triggers cleanly.
        const int32 AdvStraight = Gt3High.ComputeAdvisoryShift(StoweBrkIdx, 54.0, 0.75, 1.2, 6,
            Prof.WheelRadiusM, Prof.FinalDrive, Prof.GearRatios, 6, Prof.RedlineRpm, false);
        const int32 AdvHighLat = Gt3High.ComputeAdvisoryShift(StoweBrkIdx, 54.0, 0.75, 10.5, 6,
            Prof.WheelRadiusM, Prof.FinalDrive, Prof.GearRatios, 6, Prof.RedlineRpm, false);
        const int32 AdvOverRev = Gt3High.ComputeAdvisoryShift(StoweBrkIdx, 65.0, 0.80, 1.0, 4,
            Prof.WheelRadiusM, Prof.FinalDrive, Prof.GearRatios, 6, Prof.RedlineRpm, false);
        TestEqual(TEXT("Advisory shift requests -1 during straight heavy braking at safe RPM"), AdvStraight, -1);
        TestEqual(TEXT("Advisory shift suppresses mid-corner high-lat-G downshift"), AdvHighLat, 0);
        TestEqual(TEXT("Advisory shift blocks downshift that would exceed safe RPM margin"), AdvOverRev, 0);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeCueSynergyTest,"UnrealTour.Drive.BrakeCueSynergy",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourBrakeCueSynergyTest::RunTest(const FString&)
{
    using namespace TourDrive;
    using namespace TourBrakePlanner;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverstoneSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);

    FRoute SilvRoad, SpaRoad;
    SilvRoad.InitFromSurvey(SilverstoneSurvey);
    SpaRoad.InitFromSurvey(SpaSurvey);

    // Build all 3 vehicle envelopes (SU7 Ultra, Huracan GT3 EVO2, Porsche 911 GT3 R 992).
    FVehicleEnvelope Su7Env;
    Su7Env.UseUltra(1.0, false, TEXT("race"));

    TourUltra::FVehicleState Gt3State;
    Gt3State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
    FVehicleEnvelope Gt3Env;
    Gt3Env.UseGT3(1.0, Gt3State);

    TourUltra::FVehicleState P992State;
    P992State.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Porsche992Gt3R));
    FVehicleEnvelope P992Env;
    P992Env.UseGT3(1.0, P992State);

    // 1. Verify staggered FrontLoadRefN & RearLoadRefN propagate into BuildBrakeEnvelope() and DecelAtSpeed().
    TestTrue(TEXT("Huracan GT3 carries staggered FrontLoadRefN/RearLoadRefN and Brembo torques"),
        FMath::IsNearlyEqual(Gt3Env.FrontLoadRefN, Gt3State.FrontLoadRefN, 1.e-3) &&
        FMath::IsNearlyEqual(Gt3Env.RearLoadRefN, Gt3State.RearLoadRefN, 1.e-3) &&
        Gt3Env.RearLoadRefN > Gt3Env.FrontLoadRefN + 700. &&
        FMath::IsNearlyEqual(Gt3Env.BuildBrakeEnvelope().FrontLoadRefN, Gt3State.FrontLoadRefN, 1.e-3) &&
        FMath::IsNearlyEqual(Gt3Env.BuildBrakeEnvelope().RearLoadRefN, Gt3State.RearLoadRefN, 1.e-3) &&
        FMath::IsNearlyEqual(Gt3Env.BrakeTorqueFrontNm,
            TourBrakeHardware::FullPedalTorqueNm(Gt3State.BrakeControllerConfig.Hardware, true), 1.e-3) &&
        FMath::IsNearlyEqual(Gt3Env.BrakeTorqueRearNm,
            TourBrakeHardware::FullPedalTorqueNm(Gt3State.BrakeControllerConfig.Hardware, false), 1.e-3));
    TestTrue(TEXT("Porsche 992 GT3 R carries staggered FrontLoadRefN/RearLoadRefN"),
        FMath::IsNearlyEqual(P992Env.FrontLoadRefN, P992State.FrontLoadRefN, 1.e-3) &&
        FMath::IsNearlyEqual(P992Env.RearLoadRefN, P992State.RearLoadRefN, 1.e-3) &&
        P992Env.RearLoadRefN > P992Env.FrontLoadRefN + 1200.);
    {
        FBrakeEnvelope NeutralRef = P992Env.BuildBrakeEnvelope();
        NeutralRef.FrontLoadRefN = 0.;
        NeutralRef.RearLoadRefN = 0.;
        const double DecelStaggered = DecelAtSpeed(P992Env.BuildBrakeEnvelope(), 65., 1., 1., 0.).DecelMps2;
        const double DecelNeutral = DecelAtSpeed(NeutralRef, 65., 1., 1., 0.).DecelMps2;
        TestTrue(TEXT("DecelAtSpeed honors staggered FrontLoadRefN/RearLoadRefN"),
            FMath::IsFinite(DecelStaggered) && DecelStaggered > 14. &&
            FMath::Abs(DecelStaggered - DecelNeutral) > 0.02);
    }

    // Helper: build the real physical ABS reference plan (BrakeUse=0.95, full active aero,
    // staggered LoadRefN, 3D elevation & crest loading) on the same out-in-out racing line.
    auto BuildRealOptPlan = [](const FRoute& Road, const FVehicleEnvelope& Env) -> FRouteBrakePlan
    {
        const FRouteBrakePlan Base = FRacingDriver::BuildSharedHighPlan(Road, Env, 0.);
        const int32 N = Base.Samples.Num();
        TArray<FVector2D> LinePts;
        TArray<double> AbsCurv, SignedCurv, Grades, VertK, Cambers;
        LinePts.SetNum(N);
        AbsCurv.SetNum(N);
        SignedCurv.SetNum(N);
        Grades.SetNum(N);
        VertK.SetNum(N);
        Cambers.SetNum(N);
        for (int32 I = 0; I < N; ++I)
        {
            LinePts[I] = Base.Samples[I].PointM;
            AbsCurv[I] = Base.Samples[I].CurvatureInvM;
            SignedCurv[I] = Base.Samples[I].SignedCurvatureInvM;
            Grades[I] = Base.Samples[I].Grade;
            VertK[I] = Base.Samples[I].VerticalCurvInvM;
            Cambers[I] = Base.Samples[I].CamberRad;
        }
        FBrakeEnvelope RealEnv = Env.BuildBrakeEnvelope();
        if (!Env.bGT3 && Env.bUltra && Env.FullBrakeDeltaClA > 0.)
        {
            RealEnv.BrakeDeltaClA = Env.FullBrakeDeltaClA;
            RealEnv.BrakeDeltaCdA = Env.FullBrakeDeltaCdA;
        }
        FSpeedProfileConfig RealCfg = Base.SpeedConfig;
        // Real closed-loop Bosch M5 ABS + MF6.2 + 100% aero physical braking ceiling (Item 210 Section 2A).
        RealCfg.BrakeUse = 0.95;
        RealCfg.LateralUse = 0.95;
        RealCfg.DownforceUse = 1.00;
        RealCfg.TrailBrakeExponent = 0.50;
        const double MaxV = 120.0;
        TArray<double> Speeds, Accels;
        SolveSpeedProfile(LinePts, AbsCurv, RealEnv, RealCfg,
            [&Env](double V) { return Env.Drive(V); },
            [&Env](double V) { return Env.Resistance(V); },
            MaxV, Speeds, Accels,
            &Grades, &VertK, &Cambers, &SignedCurv);
        FRouteBrakePlan Out = Base;
        Out.Envelope = RealEnv;
        Out.SpeedConfig = RealCfg;
        for (int32 I = 0; I < N; ++I)
        {
            Out.Samples[I].TargetSpeedMps = Speeds[I];
            Out.Samples[I].PlannedAccelMps2 = Accels[I];
            Out.Samples[I].bBrakingZone = Accels[I] <= RealCfg.BrakingAccelThresholdMps2;
        }
        return Out;
    };

    struct FVehicleCase
    {
        const TCHAR* Name;
        const FVehicleEnvelope* Env;
    };
    const FVehicleCase Vehicles[] = {
        { TEXT("Su7Ultra"), &Su7Env },
        { TEXT("HuracanGt3"), &Gt3Env },
        { TEXT("Porsche992Gt3R"), &P992Env },
    };

    struct FCornerGate
    {
        const TCHAR* Name;
        int32 Turn;          // 1-based bend index in circuit survey
        double ScanStartM;   // start station (m; may be < 0 for wrap before S/F)
        double ScanEndM;     // end station (m)
    };
    const FCornerGate SpaCorners[] = {
        { TEXT("Spa_T1_LaSource"),   1, -180.0,  260.0 },
        { TEXT("Spa_T5_LesCombes"),  5, 1950.0, 2220.0 },
        { TEXT("Spa_T8_Bruxelles"),  8, 2580.0, 2860.0 },
        { TEXT("Spa_T18_BusStop"),  18, 6220.0, 6650.0 },
    };
    const FCornerGate SilvCorners[] = {
        { TEXT("Silv_T1_Abbey"),       1, -140.0,  260.0 },
        { TEXT("Silv_T3_Village"),     3,  520.0,  760.0 },
        { TEXT("Silv_T6_Brooklands"),  6, 1480.0, 1800.0 },
        { TEXT("Silv_T15_Stowe"),     15, 4520.0, 4840.0 },
        { TEXT("Silv_T16_Vale"),      16, 5120.0, 5380.0 },
    };

    auto SignedDeltaM = [](double FromS, double ToS, double LenM) -> double
    {
        double D = FMath::Fmod(ToS - FromS, LenM);
        if (D > 0.5 * LenM) D -= LenM;
        else if (D < -0.5 * LenM) D += LenM;
        return D;
    };

    auto FindBrakeStartM = [](const FRouteBrakePlan& Plan, int32 Turn1Based) -> double
    {
        const FBendWindow& B = Plan.Bends[Turn1Based - 1];
        const int32 N = Plan.Samples.Num();
        int32 ApexIdx = INDEX_NONE;
        double MinV = TNumericLimits<double>::Max();
        for (int32 I = 0; I < N; ++I)
        {
            const double Cs = Plan.Samples[I].CenterStationM;
            if (Cs >= B.EntryM && Cs <= B.ExitM && Plan.Samples[I].TargetSpeedMps < MinV)
            {
                MinV = Plan.Samples[I].TargetSpeedMps;
                ApexIdx = I;
            }
        }
        if (ApexIdx == INDEX_NONE) return -1.;
        int32 StartIdx = ApexIdx;
        bool bEntered = false;
        int32 NonBrk = 0;
        for (int32 Back = 0; Back < N / 4; ++Back)
        {
            const int32 Idx = (ApexIdx - Back + N) % N;
            const bool bHard = Plan.Samples[Idx].bBrakingZone;
            const bool bAny = bHard || Plan.Samples[Idx].PlannedAccelMps2 < -0.5;
            if (bHard) bEntered = true;
            if (bEntered && bAny) { StartIdx = Idx; NonBrk = 0; }
            else if (bEntered && ++NonBrk >= 4) break;
        }
        return Plan.Samples[StartIdx].CenterStationM;
    };

    int32 VerifiedCases = 0;
    double MinErrorM = 1.e9, MaxErrorM = -1.e9;

    auto RunCircuitCases = [&](const TCHAR* CircuitName, const FRoute& Road, int32 ExpectedBends,
        const FCornerGate* Corners, int32 NumCorners, bool bTestStandingStart)
    {
        const double LenM = Road.Length * 0.01;
        for (const FVehicleCase& VC : Vehicles)
        {
            const FRouteBrakePlan CuePlan = FRacingDriver::BuildSharedHighPlan(Road, *VC.Env, 0.);
            TestTrue(FString::Printf(TEXT("%s %s shared plan valid with %d circuit-agnostic bends"),
                CircuitName, VC.Name, ExpectedBends),
                CuePlan.IsValid() && CuePlan.Bends.Num() == ExpectedBends);
            const FRouteBrakePlan RealPlan = BuildRealOptPlan(Road, *VC.Env);
            const FBrakeEnvelope BrakeEnv = VC.Env->BuildBrakeEnvelope();

            for (int32 Ci = 0; Ci < NumCorners; ++Ci)
            {
                const FCornerGate& CG = Corners[Ci];
                const double RealOptM = FindBrakeStartM(RealPlan, CG.Turn);
                double CueBrakeM = -1.;
                double CuePrepM = -1.;
                double VAtCue = 0.;
                FBrakeCue StatefulCue;
                for (double S = CG.ScanStartM; S <= CG.ScanEndM; S += 1.0)
                {
                    const double WrappedS = FMath::Fmod(S + LenM, LenM);
                    const double V = RealPlan.SpeedAtCenterStationM(WrappedS);
                    const double A = FMath::Max(0., RealPlan.AccelAtCenterStationM(WrappedS));
                    StatefulCue.Update(WrappedS * 100., Road.Length, 0., V,
                        VC.Env->Grip * 9.81, A, &BrakeEnv, FBrakeCueConfig{}, &CuePlan);
                    if (CuePrepM < 0. && StatefulCue.Turn == CG.Turn && !StatefulCue.bBrake && StatefulCue.MarginM > 0.)
                        CuePrepM = WrappedS;
                    if (CueBrakeM < 0. && StatefulCue.Turn == CG.Turn && StatefulCue.bBrake)
                    {
                        CueBrakeM = WrappedS;
                        VAtCue = V;
                        break;
                    }
                }
                const double ErrorM = (CueBrakeM >= 0. && RealOptM >= 0.)
                    ? SignedDeltaM(CueBrakeM, RealOptM, LenM)
                    : 999.0;
                const double PrepLeadM = (CuePrepM >= 0. && CueBrakeM >= 0.)
                    ? SignedDeltaM(CuePrepM, CueBrakeM, LenM)
                    : -1.0;
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR CUE GATE %-14s %-17s V=%.0fkph realOpt=%.1fm cueBrk=%.1fm err=%+.1fm prepLead=%.1fm"),
                    VC.Name, CG.Name, VAtCue * 3.6, RealOptM, CueBrakeM, ErrorM, PrepLeadM);
                const double MaxErrGateM = (VAtCue * 3.6 > 320.0) ? 12.5 : 11.0;
                TestTrue(FString::Printf(TEXT("%s %s BRAKE within [+4.0..+%.1f m] of real optimal (got %+.1f m)"),
                    VC.Name, CG.Name, MaxErrGateM, ErrorM),
                    CueBrakeM >= 0. && RealOptM >= 0. && ErrorM >= 4.0 && ErrorM <= MaxErrGateM);
                if (CG.Turn == 1 && bTestStandingStart)
                {
                    // Calm Prepare gate at Spa T1: must NOT light up before Start/Finish line!
                    TestTrue(FString::Printf(TEXT("%s Spa T1 Prepare stays past Start/Finish (got %.1f m, lead %.1f m)"),
                        VC.Name, CuePrepM, PrepLeadM),
                        CuePrepM >= 0.0 && CuePrepM < 120.0 && PrepLeadM >= 40.0 && PrepLeadM <= 120.0);
                }
                MinErrorM = FMath::Min(MinErrorM, ErrorM);
                MaxErrorM = FMath::Max(MaxErrorM, ErrorM);
                ++VerifiedCases;
            }

            // Standing-start launch from Spa P1 grid (S = -12 m) into T1 La Source.
            if (bTestStandingStart)
            {
                double V = 1.0;
                double RealStandOptM = -1.;
                double CueStandBrakeM = -1.;
                FBrakeCue StandCue;
                for (double S = -12.0; S <= 240.0; S += 1.0)
                {
                    const double WrappedS = FMath::Fmod(S + LenM, LenM);
                    const double Grade = Road.GradeAt(WrappedS * 100.);
                    const double DriveN = VC.Env->Drive(V);
                    const double ResN = VC.Env->Resistance(V);
                    const double NetA = (DriveN - ResN) / FMath::Max(100., VC.Env->Mass)
                        - 9.81 * FMath::Sin(FMath::Atan(Grade));
                    const double VReal = RealPlan.SpeedAtCenterStationM(WrappedS);
                    if (RealStandOptM < 0. && S > 20. && V >= VReal)
                        RealStandOptM = WrappedS;
                    if (S > 20.)
                    {
                        StandCue.Update(WrappedS * 100., Road.Length, 0., V,
                            VC.Env->Grip * 9.81, FMath::Max(0., NetA), &BrakeEnv, FBrakeCueConfig{}, &CuePlan);
                        if (CueStandBrakeM < 0. && StandCue.Turn == 1 && StandCue.bBrake)
                            CueStandBrakeM = WrappedS;
                    }
                    V = FMath::Sqrt(FMath::Max(1.0, V * V + 2.0 * 1.0 * FMath::Max(0., NetA)));
                }
                const double StandErrM = (CueStandBrakeM >= 0. && RealStandOptM >= 0.)
                    ? SignedDeltaM(CueStandBrakeM, RealStandOptM, LenM)
                    : 999.0;
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR CUE GATE %-14s Spa_T1_Standing   realOpt=%.1fm cueBrk=%.1fm err=%+.1fm"),
                    VC.Name, RealStandOptM, CueStandBrakeM, StandErrM);
                TestTrue(FString::Printf(TEXT("%s Spa T1 standing start within [+4.0..+11.0 m] (got %+.1f m)"),
                    VC.Name, StandErrM),
                    CueStandBrakeM >= 0. && RealStandOptM >= 0. && StandErrM >= 4.0 && StandErrM <= 11.0);
                MinErrorM = FMath::Min(MinErrorM, StandErrM);
                MaxErrorM = FMath::Max(MaxErrorM, StandErrM);
                ++VerifiedCases;
            }
        }
    };

    RunCircuitCases(TEXT("Spa"), SpaRoad, 19, SpaCorners, UE_ARRAY_COUNT(SpaCorners), true);
    RunCircuitCases(TEXT("Silverstone"), SilvRoad, 18, SilvCorners, UE_ARRAY_COUNT(SilvCorners), false);

    TestEqual(TEXT("Verified all 30 Spa + Silverstone + Standing Start car x corner cases"), VerifiedCases, 30);
    UE_LOG(LogTemp, Display, TEXT("TOUR CUE GATE SUMMARY: %d/30 cases verified | error range [%+.1f m .. %+.1f m]"),
        VerifiedCases, MinErrorM, MaxErrorM);

    // 2. Verify all named SI BrakeCueCalibration constants, bounded 6 m hysteresis (no permanent latch),
    //    wet grip degradation, pinched-inside window (< 90 m), 3D grade overspeed, and Prepare horizon clamps.
    {
        const FRouteBrakePlan Gt3SpaPlan = FRacingDriver::BuildSharedHighPlan(SpaRoad, Gt3Env, 0.);
        const FRouteBrakePlan Su7SpaPlan = FRacingDriver::BuildSharedHighPlan(SpaRoad, Su7Env, 0.);
        const FBrakeEnvelope Gt3BrakeEnv = Gt3Env.BuildBrakeEnvelope();

        // Named SI plan constants exercised & verified.
        TestTrue(TEXT("SharedHighBrakePlan applies calibrated SI utilization & SU7 active-aero fraction"),
            FMath::IsNearlyEqual(Gt3SpaPlan.SpeedConfig.LateralUse, BrakeCueCalibration::PlanLateralUse, 1.e-6) &&
            FMath::IsNearlyEqual(Gt3SpaPlan.SpeedConfig.BrakeUse, BrakeCueCalibration::PlanBrakeUse, 1.e-6) &&
            FMath::IsNearlyEqual(Gt3SpaPlan.SpeedConfig.DownforceUse, BrakeCueCalibration::PlanDownforceUse, 1.e-6) &&
            FMath::IsNearlyEqual(Gt3SpaPlan.SpeedConfig.TrailBrakeExponent, BrakeCueCalibration::PlanTrailBrakeExponent, 1.e-6) &&
            FMath::IsNearlyEqual(Su7SpaPlan.Envelope.BrakeDeltaClA,
                Su7Env.FullBrakeDeltaClA * BrakeCueCalibration::ActiveAeroCueFraction, 1.e-6));

        // Locate exact Spa T1 trigger station at constant approach speed for deterministic hysteresis check.
        const double VApp = 65.5; // ~236 km/h flying approach into Spa T1
        double TriggerS = -1.;
        FBrakeCue LatchCue;
        for (double S = 130.0; S <= 175.0; S += 0.5)
        {
            FBrakeCue Probe;
            Probe.Update(S * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81, 0.,
                &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
            if (Probe.Turn == 1 && Probe.bBrake)
            {
                TriggerS = S;
                LatchCue = Probe;
                break;
            }
        }
        TestTrue(TEXT("Spa T1 active braking sets bBrake cleanly"), TriggerS > 135. && LatchCue.Turn == 1 && LatchCue.bBrake);

        // Move back 3.5 m so MarginM lands cleanly in (0, +6 m]: hysteresis holds bBrake (anti-flicker).
        FBrakeCue HoldCue = LatchCue;
        HoldCue.Update((TriggerS - 3.5) * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TestTrue(TEXT("Within 6 m hysteresis band bBrake holds cleanly without flicker"),
            HoldCue.Turn == 1 && HoldCue.MarginM > 0. &&
            HoldCue.MarginM <= BrakeCueCalibration::BrakeReleaseHysteresisM && HoldCue.bBrake);

        // Move back 15 m / slow down so MarginM > +6 m: bBrake MUST release back to Prepare (no permanent latch!).
        FBrakeCue ReleaseCue = LatchCue;
        ReleaseCue.Update((TriggerS - 15.0) * 100., SpaRoad.Length, 0., VApp * 0.90, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TestTrue(TEXT("Recovering past +6 m margin cleanly releases bBrake (eliminates permanent latch)"),
            ReleaseCue.Turn == 1 && ReleaseCue.MarginM > BrakeCueCalibration::BrakeReleaseHysteresisM && !ReleaseCue.bBrake);

        // Slow speed <= Goal + 0.6 m/s never triggers bBrake (S=280 m -> ~28 m before apex <= 45 m min horizon).
        FBrakeCue SlowCue;
        SlowCue.Update(280.0 * 100., SpaRoad.Length, 0., 18.0, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TestTrue(TEXT("Approaching below apex target + BrakeSpeedExcessMps never sets bBrake"),
            SlowCue.Turn == 1 && !SlowCue.bBrake &&
            FMath::IsNearlyEqual(SlowCue.PrepareHorizonM, BrakeCueCalibration::PrepareHorizonMinM, 1.e-3));

        // High-speed Prepare horizon clamps cleanly to PrepareHorizonMaxM (115 m).
        FBrakeCue HighSpeedCue;
        HighSpeedCue.Update(6390.0 * 100., SpaRoad.Length, 0., 85.0, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TestTrue(TEXT("High-speed Prepare horizon clamps cleanly to PrepareHorizonMaxM"),
            HighSpeedCue.Turn == 18 &&
            FMath::IsNearlyEqual(HighSpeedCue.PrepareHorizonM, BrakeCueCalibration::PrepareHorizonMaxM, 1.e-3));

        // Lead time sensitivity (0.05 s DefaultLeadTimeS vs 0.25 s old surprise latency).
        FBrakeCue LeadDefaultCue, LeadLegacyCue;
        FBrakeCueConfig LegacyLeadCfg;
        LegacyLeadCfg.ReactionTimeS = 0.25;
        LeadDefaultCue.Update(135.0 * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        LeadLegacyCue.Update(135.0 * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, LegacyLeadCfg, &Gt3SpaPlan);
        TestTrue(TEXT("DefaultLeadTimeS (0.05 s) removes ~0.20*V early bias relative to 0.25 s"),
            LeadDefaultCue.Turn == 1 && LeadLegacyCue.Turn == 1 &&
            FMath::IsNearlyEqual(LeadDefaultCue.MarginM - LeadLegacyCue.MarginM, 0.20 * VApp, 0.5));

        // GripDegradeThreshold (0.98): 0.99 dry noise stays identical to 1.00; 0.78 wet reduces speed & margin.
        FBrakeCue DryCue, TinyNoiseCue, WetCue;
        DryCue.Update(135.0 * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TinyNoiseCue.Update(135.0 * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81 * 0.99, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        WetCue.Update(135.0 * 100., SpaRoad.Length, 0., VApp, Gt3Env.Grip * 9.81 * 0.78, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TestTrue(TEXT("GripDegradeThreshold (0.98) ignores <2% thermal noise while wet 0.78 shifts target & margin"),
            DryCue.Turn == 1 && TinyNoiseCue.Turn == 1 && WetCue.Turn == 1 &&
            FMath::IsNearlyEqual(DryCue.TargetKph, TinyNoiseCue.TargetKph, 1.e-3) &&
            WetCue.TargetKph < DryCue.TargetKph - 5. && WetCue.MarginM < DryCue.MarginM - 15.);

        // Overspeed (Case B) 3D grade extrapolation: uphill Spa Kemmel (+grade) shortens extra stop distance vs downhill.
        FBrakeCue UphillOver, FlatOver;
        FRouteBrakePlan FlatSpaPlan = Gt3SpaPlan;
        for (FRouteSample& Sample : FlatSpaPlan.Samples) Sample.Grade = 0.;
        UphillOver.Update(1990.0 * 100., SpaRoad.Length, 0., 90.0, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        FlatOver.Update(1990.0 * 100., SpaRoad.Length, 0., 90.0, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &FlatSpaPlan);
        TestTrue(FString::Printf(
            TEXT("Overspeed Case B uses 3D uphill grade on Spa Kemmel to give greater margin than flat (upT=%d upM=%.2f brk=%.1f flatT=%d flatM=%.2f)"),
            UphillOver.Turn, UphillOver.MarginM, UphillOver.BrakePointStationM, FlatOver.Turn, FlatOver.MarginM),
            UphillOver.Turn == 5 && FlatOver.Turn == 5 && UphillOver.MarginM > FlatOver.MarginM + 0.3);

        // Legacy zero-aero vs shared plan on Silverstone Abbey.
        const FRouteBrakePlan Gt3SilvPlan = FRacingDriver::BuildSharedHighPlan(SilvRoad, Gt3Env, 0.);
        const double AbbeyV = Gt3SilvPlan.SpeedAtCenterStationM(140.);
        FBrakeCue SilvShared, SilvLegacy;
        SilvShared.Update(14000., SilvRoad.Length, 0., AbbeyV, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SilvPlan);
        SilvLegacy.Update(14000., SilvRoad.Length, 0., AbbeyV, Gt3Env.Grip * 9.81, 0., nullptr);
        TestTrue(TEXT("Silverstone Abbey shared cue stays far more accurate than legacy zero-aero"),
            SilvShared.bSharedPlanActive && SilvShared.Turn == 1 && SilvShared.bRight &&
            SilvShared.TargetKph > SilvLegacy.TargetKph + 15.);

        // Pinched-inside lateral offset trims corner speed inside PinchedEntryWindowM (< 90 m)
        // without corrupting straight-line braking margin far (> 90 m) ahead of apex.
        FBrakeCue FarCenter, FarPinched, NearCenter, NearPinched;
        FarCenter.Update(13000., SilvRoad.Length, 0., AbbeyV, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SilvPlan);
        FarPinched.Update(13000., SilvRoad.Length, 7.2, AbbeyV, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SilvPlan);
        NearCenter.Update(23500., SilvRoad.Length, 0., AbbeyV * 0.85, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SilvPlan);
        NearPinched.Update(23500., SilvRoad.Length, 7.2, AbbeyV * 0.85, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SilvPlan);
        TestTrue(TEXT("Pinched-inside penalty activates only inside 90 m turn-in window"),
            FMath::IsNearlyEqual(FarCenter.TargetKph, FarPinched.TargetKph, 1.e-3) &&
            NearPinched.TargetKph < NearCenter.TargetKph - 0.5);

        // No phantom Silverstone cues on Spa's Kemmel Straight (S = 1400 m, > 450 m ahead of Les Combes 2175 m).
        FBrakeCue KemmelCue;
        KemmelCue.Update(1400.0 * 100., SpaRoad.Length, 0., 76., Gt3Env.Grip * 9.81, 1.5,
            &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3SpaPlan);
        TestEqual(TEXT("No phantom brake cue mid-Kemmel Straight on Spa"), KemmelCue.Turn, 0);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWhiteLineRacingLineTest, "UnrealTour.Drive.WhiteLineRacingLine",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWhiteLineRacingLineTest::RunTest(const FString&)
{
    using namespace TourDrive;
    using namespace TourBrakePlanner;

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilverSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SpaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> SuzukaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);

    FRoute SilvRoad, SpaRoad, SuzukaRoad, MonzaRoad;
    SilvRoad.InitFromSurvey(SilverSurvey);
    SpaRoad.InitFromSurvey(SpaSurvey);
    SuzukaRoad.InitFromSurvey(SuzukaSurvey);
    MonzaRoad.InitFromSurvey(MonzaSurvey);

    TourUltra::FVehicleState HuracanState;
    HuracanState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGt3));
    FVehicleEnvelope HuracanEnv;
    HuracanEnv.UseGT3(1.0, HuracanState);
    const double HuracanOuterTireM = HuracanState.Profile.HalfTrackM + HuracanState.Profile.TireWidthMForCorner(2) * 0.5;

    TourUltra::FVehicleState PorscheState;
    PorscheState.ApplyProfile(TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Porsche992Gt3R));
    FVehicleEnvelope PorscheEnv;
    PorscheEnv.UseGT3(1.0, PorscheState);
    const double PorscheOuterTireM = PorscheState.Profile.HalfTrackM + PorscheState.Profile.TireWidthMForCorner(2) * 0.5;

    auto ExtractSurveyInputs = [](const TourCircuit::FTourCircuitSurvey& Survey,
        TArray<FVector2D>& OutPtsM, TArray<double>& OutStationsM, TArray<double>& OutHalfWM)
    {
        const int32 N = Survey.NumSamples();
        OutPtsM.SetNum(N);
        OutStationsM.SetNum(N + 1);
        OutHalfWM.SetNum(N);
        for (int32 I = 0; I < N; ++I)
        {
            OutPtsM[I] = FVector2D(Survey.Line[I].X, Survey.Line[I].Y) * 0.01;
            OutStationsM[I] = Survey.StationsCm[I] * 0.01;
            OutHalfWM[I] = Survey.Width(I) * 0.01;
        }
        OutStationsM[N] = Survey.LengthCm * 0.01;
    };

    // 1. Pillar B: PDAS warm-start convergence on BOTH Silverstone (Maggotts/Chapel) and Spa.
    auto VerifyPdasConvergence = [&](const TourCircuit::FTourCircuitSurvey& Survey, const TCHAR* Name, bool bCheckMaggottsChapel)
    {
        TArray<FVector2D> PtsM;
        TArray<double> StationsM, HalfWM, LA, RA, LE, RE;
        ExtractSurveyInputs(Survey, PtsM, StationsM, HalfWM);
        BuildSurveyKerbMasks(Survey, StationsM, LA, RA, LE, RE);

        const FRacingLineConfig HighCfg = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High).ToLineConfig(HuracanEnv.HalfWidth);
        TestEqual(TEXT("HighCfg uses 5 SQP outer passes"), HighCfg.QpOuterIterations, RacingLineCalibration::PdasDefaultOuterIterations);
        TestEqual(TEXT("HighCfg uses 64 PDAS max iterations"), HighCfg.ActiveSetMaxIterations, RacingLineCalibration::PdasDefaultMaxIterations);

        TArray<FVector2D> SolvedPts;
        TArray<double> SolvedOffs, SolvedCurv;
        FPdasConvergenceStats Stats;
        SolveOutInOutLine(PtsM, HalfWM, LA, RA, HighCfg, SolvedPts, SolvedOffs, SolvedCurv, &LE, &RE, &Stats);

        UE_LOG(LogTemp, Display, TEXT("TOUR PDAS %s: passes=%d unconverged=%d maxIters=%d totalIters=%d"),
            Name, Stats.OuterSqpPasses, Stats.UnconvergedSqpPasses, Stats.MaxPdasIterationsUsed, Stats.TotalPdasIterations);
        TestTrue(FString::Printf(TEXT("%s warm-started PDAS converges with 0 premature terminations"), Name),
            Stats.AllPassesConverged() && Stats.OuterSqpPasses == RacingLineCalibration::PdasDefaultOuterIterations);

        if (bCheckMaggottsChapel)
        {
            // Verify Maggotts entry (~3347 m) and Chapel exit (~4203 m) hug the white line instead of
            // sitting +4.78 m / +5.43 m away due to cold-start PDAS=24 premature termination!
            double MaggottsMinTireToWL = 99.0;
            double ChapelMinTireToWL = 99.0;
            const int32 N = PtsM.Num();
            for (int32 I = 0; I < N; ++I)
            {
                const double S = StationsM[I];
                const double TireToWL = HalfWM[I] - FMath::Abs(SolvedOffs[I]) - HuracanOuterTireM;
                if (S >= 3325.0 && S <= 3375.0) MaggottsMinTireToWL = FMath::Min(MaggottsMinTireToWL, TireToWL);
                if (S >= 4175.0 && S <= 4235.0) ChapelMinTireToWL = FMath::Min(ChapelMinTireToWL, TireToWL);
            }
            UE_LOG(LogTemp, Display, TEXT("TOUR PDAS Silverstone MaggottsEntryTireToWL=%.3fm ChapelExitTireToWL=%.3fm"),
                MaggottsMinTireToWL, ChapelMinTireToWL);
            TestTrue(TEXT("Maggotts entry hugs white line cleanly (<= 0.45 m, eliminates old +4.78 m PDAS bug)"),
                MaggottsMinTireToWL >= 0.20 && MaggottsMinTireToWL <= 0.45);
            TestTrue(TEXT("Chapel exit hugs white line cleanly (<= 0.45 m, eliminates old +5.43 m PDAS bug)"),
                ChapelMinTireToWL >= 0.20 && ChapelMinTireToWL <= 0.45);
        }
    };
    VerifyPdasConvergence(*SilverSurvey, TEXT("Silverstone"), true);
    VerifyPdasConvergence(*SpaSurvey, TEXT("Spa"), false);
    VerifyPdasConvergence(*SuzukaSurvey, TEXT("Suzuka"), false);
    VerifyPdasConvergence(*MonzaSurvey, TEXT("Monza"), false);

    // 2. Pillar A (Default White-Line Hugging, ZERO Kerb Riding): High/Medium/Low across Silverstone & Spa.
    auto VerifyDefaultWhiteLineBounds = [&](const FRoute& Road, const TourCircuit::FTourCircuitSurvey& Survey,
        const FVehicleEnvelope& Env, double OuterTireM, const TCHAR* Label)
    {
        const int32 N = Survey.NumSamples();
        double MinTireGap[3] = { 99.0, 99.0, 99.0 };
        const EAIDifficulty Tiers[3] = { EAIDifficulty::Low, EAIDifficulty::Medium, EAIDifficulty::High };
        for (int32 T = 0; T < 3; ++T)
        {
            FRacingDriver Driver;
            Driver.Plan(Road, Env, 0.0, Tiers[T], EAIPersonality::Balanced);
            TestEqual(FString::Printf(TEXT("%s %s sample count matches survey"), Label, DifficultyName(Tiers[T])),
                Driver.SharedPlan.Samples.Num(), N);
            for (int32 I = 0; I < N; ++I)
            {
                const double HalfW = Survey.Width(I) * 0.01;
                const double AbsOff = FMath::Abs(Driver.SharedPlan.Samples[I].LateralOffsetM);
                const double TireToWL = HalfW - AbsOff - OuterTireM;
                MinTireGap[T] = FMath::Min(MinTireGap[T], TireToWL);
            }
            TestTrue(FString::Printf(TEXT("%s %s outer tire stays >= 0.20 m inside white line (0 kerb riding; min=%.3fm)"),
                Label, DifficultyName(Tiers[T]), MinTireGap[T]),
                MinTireGap[T] >= 0.20);
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR WHITELINE %s minTireToWL(L/M/H)=%.3f/%.3f/%.3fm"),
            Label, MinTireGap[0], MinTireGap[1], MinTireGap[2]);
        TestTrue(FString::Printf(TEXT("%s High hugs tighter than Medium and Low (High<=0.35m)"), Label),
            MinTireGap[2] <= 0.35 && MinTireGap[2] < MinTireGap[1] - 0.30 && MinTireGap[1] < MinTireGap[0] - 0.50);
    };
    VerifyDefaultWhiteLineBounds(SilvRoad, *SilverSurvey, HuracanEnv, HuracanOuterTireM, TEXT("Silverstone_Huracan"));
    VerifyDefaultWhiteLineBounds(SpaRoad, *SpaSurvey, HuracanEnv, HuracanOuterTireM, TEXT("Spa_Huracan"));
    VerifyDefaultWhiteLineBounds(SuzukaRoad, *SuzukaSurvey, HuracanEnv, HuracanOuterTireM, TEXT("Suzuka_Huracan"));
    VerifyDefaultWhiteLineBounds(MonzaRoad, *MonzaSurvey, HuracanEnv, HuracanOuterTireM, TEXT("Monza_Huracan"));
    VerifyDefaultWhiteLineBounds(SilvRoad, *SilverSurvey, PorscheEnv, PorscheOuterTireM, TEXT("Silverstone_992"));
    VerifyDefaultWhiteLineBounds(SpaRoad, *SpaSurvey, PorscheEnv, PorscheOuterTireM, TEXT("Spa_992"));
    VerifyDefaultWhiteLineBounds(SuzukaRoad, *SuzukaSurvey, PorscheEnv, PorscheOuterTireM, TEXT("Suzuka_992"));
    VerifyDefaultWhiteLineBounds(MonzaRoad, *MonzaSurvey, PorscheEnv, PorscheOuterTireM, TEXT("Monza_992"));

    // 3. Pillar A (Future Aggressive AI Opt-In Kerb Hook + PeakHeightCm <= 6.5 cm Safety Gate).
    {
        TArray<FVector2D> PtsM;
        TArray<double> StationsM, HalfWM, LA, RA, LE, RE;
        ExtractSurveyInputs(*SilverSurvey, PtsM, StationsM, HalfWM);
        BuildSurveyKerbMasks(*SilverSurvey, StationsM, LA, RA, LE, RE);

        double MaxApexMask = 0.0, MaxExitMask = 0.0;
        bool bMasksStrictlyInsidePhysicalKerb = true;
        const int32 N = PtsM.Num();
        for (int32 I = 0; I < N; ++I)
        {
            MaxApexMask = FMath::Max(MaxApexMask, FMath::Max(LA[I], RA[I]));
            MaxExitMask = FMath::Max(MaxExitMask, FMath::Max(LE[I], RE[I]));
            const double SCm = StationsM[I] * 100.0;
            const double HwCm = HalfWM[I] * 100.0;
            const double ProbeOffsetCm = HwCm + 0.5 * SilverSurvey->KerbStyle.WidthCm;
            if ((LA[I] > 1.e-4 || LE[I] > 1.e-4) && SilverSurvey->KerbEnvelopeAt(SCm, -ProbeOffsetCm, HwCm) <= 0.05)
                bMasksStrictlyInsidePhysicalKerb = false;
            if ((RA[I] > 1.e-4 || RE[I] > 1.e-4) && SilverSurvey->KerbEnvelopeAt(SCm, +ProbeOffsetCm, HwCm) <= 0.05)
                bMasksStrictlyInsidePhysicalKerb = false;
        }
        TestTrue(TEXT("Silverstone survey exposes both inner apex kerbs and outer exit kerbs"),
            MaxApexMask > 0.95 && MaxExitMask > 0.95);
        TestTrue(TEXT("Internal 14 m tapered kerb masks stay strictly inside physical KerbEnvelopeAt footprint"),
            bMasksStrictlyInsidePhysicalKerb);

        // Tall sausage kerb (> 6.5 cm) safety gate must completely disable kerb masks.
        TourCircuit::FTourCircuitSurvey SausageSurvey = *SilverSurvey;
        SausageSurvey.KerbStyle.PeakHeightCm = RacingLineCalibration::MaxRideableKerbPeakHeightCm + 1.0;
        TArray<double> SausLA, SausRA, SausLE, SausRE;
        BuildSurveyKerbMasks(SausageSurvey, StationsM, SausLA, SausRA, SausLE, SausRE);
        double MaxSausageMask = 0.0;
        for (int32 I = 0; I < N; ++I)
            MaxSausageMask = FMath::Max(MaxSausageMask, FMath::Max(FMath::Max(SausLA[I], SausRA[I]), FMath::Max(SausLE[I], SausRE[I])));
        TestEqual(TEXT("PeakHeightCm > 6.5 cm sausage kerb safety gate zeroes all opt-in kerb masks"), MaxSausageMask, 0.0);

        // Opt-in aggressive AI config extends cleanly onto apex & exit kerbs while keeping non-kerb asphalt >= 0.18 m.
        FRacingLineConfig AggrCfg = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High).ToLineConfig(HuracanEnv.HalfWidth);
        AggrCfg.ApexKerbAllowanceM = 0.65;
        AggrCfg.ExitKerbAllowanceM = 0.42;
        TArray<FVector2D> AggrPts;
        TArray<double> AggrOffs, AggrCurv;
        FPdasConvergenceStats AggrStats;
        SolveOutInOutLine(PtsM, HalfWM, LA, RA, AggrCfg, AggrPts, AggrOffs, AggrCurv, &LE, &RE, &AggrStats);

        double MaxApexKerbRideM = 0.0;
        double MaxExitKerbRideM = 0.0;
        double MinNonKerbChassisMarginM = 99.0;
        for (int32 I = 0; I < N; ++I)
        {
            const double Off = AggrOffs[I];
            const double SideApex = (Off >= 0.0) ? RA[I] : LA[I];
            const double SideExit = (Off >= 0.0) ? RE[I] : LE[I];
            const double TireBeyondWL = (FMath::Abs(Off) + HuracanOuterTireM) - HalfWM[I];
            if (SideApex > 0.5) MaxApexKerbRideM = FMath::Max(MaxApexKerbRideM, TireBeyondWL);
            if (SideExit > 0.5 && SideApex < 0.1) MaxExitKerbRideM = FMath::Max(MaxExitKerbRideM, TireBeyondWL);
            if (SideApex < 1.e-4 && SideExit < 1.e-4)
                MinNonKerbChassisMarginM = FMath::Min(MinNonKerbChassisMarginM, HalfWM[I] - FMath::Abs(Off) - HuracanEnv.HalfWidth);
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR OPT-IN KERB Silverstone: apexRide=%.3fm exitRide=%.3fm nonKerbMinMargin=%.3fm converged=%d"),
            MaxApexKerbRideM, MaxExitKerbRideM, MinNonKerbChassisMarginM, AggrStats.AllPassesConverged() ? 1 : 0);
        TestTrue(TEXT("Opt-in aggressive AI extends onto apex kerb (> 0.20 m) and outer exit kerb (> 0.05 m)"),
            AggrStats.AllPassesConverged() && MaxApexKerbRideM > 0.20 && MaxExitKerbRideM > 0.05);
        TestTrue(TEXT("Opt-in aggressive AI preserves >= 0.18 m non-kerb asphalt margin"),
            MinNonKerbChassisMarginM >= RacingLineCalibration::DefaultHardAsphaltMinMarginM - 1.e-3);
    }

    // 4. Pillar C & D: Edge-relative off-track CI gate & named SI LateralControlCalibration constants.
    {
        // Wide Silverstone Village corner: 6.80 m from centerline (> old 6.00 m limit!), 100% on dry asphalt -> PASS!
        const double WideLegalExcCm = FTrackLimits::ComputeEdgeExcursionCm(680.0, 823.0, 96.0, 0.0);
        TestTrue(TEXT("Wide Silverstone legal line (> 6.0 m centerline, on asphalt) passes edge-relative CI gate"),
            WideLegalExcCm < 0.0 && FTrackLimits::PassesEdgeRelativeGate(true, WideLegalExcCm));

        // Legal kerbed apex excursion -> PASS!
        const double KerbLegalExcCm = FTrackLimits::ComputeEdgeExcursionCm(660.0, 735.0, 96.0, 103.0);
        TestTrue(TEXT("Legal kerbed apex passes edge-relative CI gate"),
            KerbLegalExcCm < 0.0 && FTrackLimits::PassesEdgeRelativeGate(true, KerbLegalExcCm));

        // Genuine off-track excursion on narrow Spa corner: 6.25 m from centerline, +146 cm off asphalt -> FAIL!
        const double NarrowOffTrackExcCm = FTrackLimits::ComputeEdgeExcursionCm(625.0, 575.0, 96.0, 0.0);
        TestTrue(TEXT("Genuine off-track excursion on narrow Spa corner fails edge-relative CI gate"),
            NarrowOffTrackExcCm > FTrackLimits::MaxAllowedEdgeExcursionCm &&
            !FTrackLimits::PassesEdgeRelativeGate(true, NarrowOffTrackExcCm));

        // Invalid FIA lap always fails even when edge excursion is negative.
        TestFalse(TEXT("Invalid FIA lap fails edge-relative CI gate"),
            FTrackLimits::PassesEdgeRelativeGate(false, WideLegalExcCm));

        // Named SI lateral control calibration constants sanity check.
        TestTrue(TEXT("LateralControlCalibration named SI constants match Pillar C spec"),
            FMath::IsNearlyEqual(LateralControlCalibration::FreeAirSteerGuardInwardMarginM, 0.05, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::RacecraftSteerGuardInwardMarginM, 0.40, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::FreeAirThrottleGuardOvershootM, 0.08, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::RacecraftThrottleGuardInwardMarginM, 0.28, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::OutwardEdgeVelDeadbandMps, 1.20, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::RacecraftOutwardEdgeLookaheadS, 0.22, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::PressureMistakeMaxWideOffsetM, 0.30, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::PressureMistakeBrakeDelayScale, 0.35, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::LaunchCalmStartDistanceM, 12.0, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::LaunchCalmEndDistanceM, 95.0, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::LaunchMinLookaheadM, 32.0, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::StraightRacecraftEdgeMarginM, 0.35, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::CornerRacecraftEdgeMarginM, 0.55, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::HairpinRacecraftEdgeMarginM, 0.72, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::HairpinCurvatureThresholdInvM, 0.016, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::HighSpeedSweeperRelativeEdgeMarginM, 0.90, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::CleanCornerFeedforwardWeight, 0.58, 1.e-6) &&
            FMath::IsNearlyEqual(LateralControlCalibration::StanleyCrossTrackClampRad, 0.095, 1.e-6));
    }

    return true;
}
#endif
