#if WITH_DEV_AUTOMATION_TESTS
#include "TourRacingDriver.h"
#include "TourManual.h"
#include "Track/CircuitLayout.h"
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
        if (Clearance<1.79 || !FMath::IsFinite(V) || V<5. || V*V*Racer.Curvature[I]>Vehicle.Grip*9.81)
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
    TestTrue(TEXT("Out-in-out corridor expands Low -> Medium -> High and High uses apex kerb allowance"),
        PLow.EdgeMarginM > PMed.EdgeMarginM && PMed.EdgeMarginM > PHigh.EdgeMarginM &&
        PLow.MaxOffsetM < PMed.MaxOffsetM && PMed.MaxOffsetM < PHigh.MaxOffsetM &&
        PHigh.MaxOffsetM < 5.8 &&
        PLow.ApexKerbAllowanceM == 0. && PMed.ApexKerbAllowanceM == 0. && PHigh.ApexKerbAllowanceM > 0.3 &&
        PLow.ExitCurvatureWeight < PMed.ExitCurvatureWeight && PMed.ExitCurvatureWeight < PHigh.ExitCurvatureWeight &&
        PLow.CorridorBlend < PMed.CorridorBlend);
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

        // Bounds check across all knots on all tiers.
        for (const FRacingDriver* D : {&DLow, &DMed, &DHigh})
        {
            for (int32 I = 0; I < N; ++I)
            {
                const double Off = (D->Line.Points[I] - Road.Points[I]).Size() * .01;
                const double HalfW = TourCircuit::FLayout::Width(I) * .01;
                const double Margin = HalfW - Off - Pair.Value.HalfWidth;
                if (Margin < 0.25 || Off > 5.55 || !FMath::IsFinite(D->Speed[I]) || D->Speed[I] < 5.)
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

        // Extreme offset (+10 m) must clamp safely inside track bounds.
        Racecraft.SetLateralOffset(10.0, 10.0);
        for (int32 K = 0; K < 60; ++K)
            Racecraft.Drive(1. / 60., 0, Pos, Fwd, FVector2D(40., 0.), 0., 0., 145., 265., 14.,
                SteerNeutral, ThrNeutral, Brk, Tgt);
        const double PlanOff0 = Racecraft.SharedPlan.Samples[0].LateralOffsetM;
        const double TotalApplied = FMath::Abs(PlanOff0 + Racecraft.LastTelemetry.LateralOffsetM);
        TestTrue(TEXT("Extreme racecraft offset clamps safely inside track bounds"), TotalApplied <= 5.51);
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
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute Road;
    Road.Init(Samples, ATourTrack::HalfWidth);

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
    const TourBrakePlanner::FRouteBrakePlan Gt3Plan = FRacingDriver::BuildSharedHighPlan(Road, Gt3Env, 0.);
    TestTrue(TEXT("Shared GT3 High-tier route plan is valid"), Gt3Plan.IsValid());

    FVehicleEnvelope Su7Env;
    Su7Env.UseUltra(1.0, false, TEXT("race"));
    const TourBrakePlanner::FRouteBrakePlan Su7Plan = FRacingDriver::BuildSharedHighPlan(Road, Su7Env, 0.);
    TestTrue(TEXT("Shared SU7 High-tier route plan is valid"), Su7Plan.IsValid());

    // 1. Verify High-tier AI Abbey braking point & apex speed align with shared FBrakeCue.
    const TourBrakePlanner::FBrakeEnvelope Gt3BrakeEnv = Gt3Env.BuildBrakeEnvelope();
    FBrakeCue SharedCue, SharedCueZeroReact, WetCue, LegacyCue;
    FBrakeCueConfig HighAlignedCfg;
    HighAlignedCfg.ReactionTimeS = 0.0;
    HighAlignedCfg.LateralUse = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High).LateralUse;
    HighAlignedCfg.BrakeUse = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::High).BrakeUse;

    // Query approaching Abbey (T1) at High-tier approach speed.
    const double ApproachStationCm = 14000.;
    const double ApproachV = Gt3Plan.SpeedAtCenterStationM(140.);
    SharedCue.Update(ApproachStationCm, Road.Length, 0., ApproachV, Gt3Env.Grip * 9.81, 0.,
        &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3Plan);
    SharedCueZeroReact.Update(ApproachStationCm, Road.Length, 0., ApproachV, Gt3Env.Grip * 9.81, 0.,
        &Gt3BrakeEnv, HighAlignedCfg, &Gt3Plan);
    WetCue.Update(ApproachStationCm, Road.Length, 0., ApproachV, Gt3Env.Grip * 9.81 * 0.78, 0.,
        &Gt3BrakeEnv, FBrakeCueConfig{}, &Gt3Plan);
    LegacyCue.Update(ApproachStationCm, Road.Length, 0., ApproachV, Gt3Env.Grip * 9.81, 0., nullptr);

    const double HighAiApexKph = Gt3Plan.SpeedAtCenterStationM(SharedCueZeroReact.ApexStationM) * 3.6;
    UE_LOG(LogTemp, Display,
        TEXT("TOUR SYNERGY Abbey GT3: highAI_apex=%.1f kph cue_highAligned=%.1f kph cue_player=%.1f kph wet=%.1f kph legacy=%.1f kph brkPt=%.1f m apex=%.1f m"),
        HighAiApexKph, SharedCueZeroReact.TargetKph, SharedCue.TargetKph, WetCue.TargetKph, LegacyCue.TargetKph,
        SharedCue.BrakePointStationM, SharedCue.ApexStationM);

    TestTrue(TEXT("Shared cue activates for Abbey T1"), SharedCue.bSharedPlanActive && SharedCue.Turn == 1 && SharedCue.bRight);
    TestTrue(TEXT("Zero-reaction High-aligned cue apex speed matches High-tier AI within 8%"),
        FMath::Abs(SharedCueZeroReact.TargetKph - HighAiApexKph) < HighAiApexKph * 0.08);
    TestTrue(TEXT("Player cue keeps safe margin below High-tier limit yet well above legacy zero-aero"),
        SharedCue.TargetKph <= SharedCueZeroReact.TargetKph && SharedCue.TargetKph > LegacyCue.TargetKph + 10.);
    TestTrue(TEXT("Wet grip lowers shared cue target speed and moves braking earlier"),
        WetCue.TargetKph < SharedCue.TargetKph - 8. && WetCue.MarginM < SharedCue.MarginM - 10.);

    // 2. Scan along Hangar Straight approaching Stowe (T15, 4800..5060 m) and confirm braking trigger
    // aligns with High-tier AI's solved braking zone.
    double CueTriggerStationM = -1.;
    double AiBrakeStartM = -1.;
    for (int32 M = 4500; M <= 4900; M += 2)
    {
        const double V = Gt3Plan.SpeedAtCenterStationM(double(M));
        FBrakeCue Probe;
        Probe.Update(M * 100., Road.Length, 0., V, Gt3Env.Grip * 9.81, 0.,
            &Gt3BrakeEnv, HighAlignedCfg, &Gt3Plan);
        if (AiBrakeStartM < 0. && Probe.Turn == 15 && Probe.BrakePointStationM > 4500.)
            AiBrakeStartM = Probe.BrakePointStationM;
        if (CueTriggerStationM < 0. && Probe.Turn == 15 && Probe.bBrake)
            CueTriggerStationM = double(M);
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR SYNERGY Stowe GT3: highAI_brakeStart=%.1f m cue_trigger=%.1f m"),
        AiBrakeStartM, CueTriggerStationM);
    TestTrue(TEXT("Stowe shared cue triggers near High-tier AI braking initiation"),
        AiBrakeStartM > 4550. && CueTriggerStationM > 4550. &&
        FMath::Abs(CueTriggerStationM - AiBrakeStartM) < 35.0);

    // 3. Verify SU7 shared plan also produces valid Abbey cue distinct from GT3.
    const TourBrakePlanner::FBrakeEnvelope Su7BrakeEnv = Su7Env.BuildBrakeEnvelope();
    FBrakeCue Su7Cue;
    Su7Cue.Update(14000., Road.Length, 0., Su7Plan.SpeedAtCenterStationM(140.), Su7Env.Grip * 9.81, 0.,
        &Su7BrakeEnv, FBrakeCueConfig{}, &Su7Plan);
    TestTrue(TEXT("SU7 shared cue activates cleanly for Abbey T1"),
        Su7Cue.bSharedPlanActive && Su7Cue.Turn == 1 && Su7Cue.TargetKph > 95. && Su7Cue.TargetKph < 145.);

    return true;
}
#endif
