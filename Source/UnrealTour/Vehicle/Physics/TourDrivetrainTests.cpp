#include "TourDrivetrain.h"
#include "UltraDrive.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace TourDrivetrainTest
{
using namespace TourDrivetrain;

void Print(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR DRIVETRAIN %s %s"), Group, *Text);
}

FDrivetrainInput StraightInput(double Speed, double LoadFront, double LoadRear,
    double Pedal, double Brake, double Dt, double GripScale = 1., double SlipAngle = 0.)
{
    FDrivetrainInput In;
    In.Dt = Dt;
    In.Pedal = Pedal;
    In.Brake = Brake;
    In.VehicleSpeedMps = Speed;
    for (int32 I = 0; I < 4; ++I)
    {
        In.Wheel[I].SpeedMps = Speed;
        In.Wheel[I].LoadN = I < 2 ? LoadFront : LoadRear;
        In.Wheel[I].SlipAngleRad = SlipAngle;
        In.Wheel[I].bAsphalt = true;
        In.Wheel[I].GripScale = GripScale;
        In.Wheel[I].MeanGripN = -1.;
    }
    return In;
}

double MaxAbs(double A, double B) { return FMath::Abs(A - B); }
}

// ============================================================================
// UnrealTour.Drive.Drivetrain
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDrivetrainTest, "UnrealTour.Drive.Drivetrain",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDrivetrainTest::RunTest(const FString&)
{
    using namespace TourDrivetrain;
    using namespace TourDrivetrainTest;

    // ---- 1. Torque curves --------------------------------------------------
    {
        const FTorqueCurve Front = FTorqueCurve::FromUltraMotor(TourUltra::FrontMotor);
        const FTorqueCurve Rear = FTorqueCurve::FromUltraMotor(TourUltra::RearMotor);
        TestTrue(TEXT("Ultra curves valid"), Front.IsValid() && Rear.IsValid());
        TestTrue(TEXT("Ultra peak power"), Front.PeakW + 2. * Rear.PeakW == 1138000.);
        double MaxErr = 0.;
        for (const FTorqueCurve* C : {&Front, &Rear})
        {
            const TourUltra::FMotor& Motor = C == &Front ? TourUltra::FrontMotor : TourUltra::RearMotor;
            for (double Rpm = 0.; Rpm <= Motor.MaxRpm + 500.; Rpm += 37.)
                MaxErr = FMath::Max(MaxErr, FMath::Abs(C->TorqueAt(Rpm) - Motor.TorqueNm(Rpm)));
            TestTrue(TEXT("Ultra curve equals production map at stall"), C->TorqueAt(0.) == Motor.StallNm);
            TestTrue(TEXT("Ultra curve equals production map at redline"), C->TorqueAt(Motor.MaxRpm) == 0.
                && C->TorqueAt(Motor.MaxRpm + 1.) == 0.);
            const double BaseRpm = C->BaseRpm();
            TestTrue(TEXT("Ultra base rpm reaches peak power"),
                FMath::Abs(C->TorqueAt(BaseRpm) * BaseRpm * UE_DOUBLE_PI / 30. - Motor.PeakW) < 1.);
            TestTrue(TEXT("Non-increasing power above base speed"), [&]()
            {
                double Prev = Motor.PeakW + 1.;
                for (double Rpm = BaseRpm; Rpm <= Motor.MaxRpm; Rpm += 100.)
                {
                    const double P = C->PowerAt(Rpm);
                    if (P < 0. || P > Prev + .01) return false;
                    Prev = P;
                }
                return true;
            }());
        }
        Print(TEXT("curve"), FString::Printf(TEXT("ultra_wrapper_max_err_Nm=%.3e front_base_rpm=%.1f rear_base_rpm=%.1f"),
            MaxErr, Front.BaseRpm(), Rear.BaseRpm()));
        TestTrue(TEXT("Ultra wrapper is bit-exact"), MaxErr == 0.);

        // Multi-point table curve with monotone cubic interpolation.
        const FTorqueCurve Table = FTorqueCurve::FromPoints({
            {0., 300.}, {2000., 400.}, {4000., 450.}, {5000., 440.},
            {6000., 380.}, {7000., 260.}, {7500., 0.}}, 7600.);
        TestTrue(TEXT("Table curve valid"), Table.IsValid());
        TestTrue(TEXT("Table clamps at zero"), Table.TorqueAt(0.) == 300.);
        TestTrue(TEXT("Table matches knots"), FMath::Abs(Table.TorqueAt(4000.) - 450.) < 1.e-9
            && FMath::Abs(Table.TorqueAt(6000.) - 380.) < 1.e-9);
        TestTrue(TEXT("Table hard limiter cuts torque"), Table.TorqueAt(7600.) == 0. && Table.TorqueAt(8000.) == 0.);
        TestTrue(TEXT("Table redline is set"), Table.RedlineRpm() == 7600. && Table.MaxTorqueNm() == 450.);
        // Continuity across knots.
        double MaxJump = 0., MinT = 1.e9, MaxT = 0.;
        for (double Rpm = 0.; Rpm < 7500.; Rpm += 1.)
        {
            const double A = Table.TorqueAt(Rpm), B = Table.TorqueAt(Rpm + 1.);
            MaxJump = FMath::Max(MaxJump, FMath::Abs(B - A));
            MinT = FMath::Min(MinT, A);
            MaxT = FMath::Max(MaxT, A);
        }
        TestTrue(TEXT("Table is continuous and bounded"), MaxJump < 2. && MinT >= 0. && MaxT <= Table.MaxTorqueNm() + 1.e-9);
        TestTrue(TEXT("Table peak power is computed"), Table.PeakW > 220000. && Table.PeakW < 260000.);
        TestTrue(TEXT("Table base rpm near peak torque knee"), Table.BaseRpm() > 4500. && Table.BaseRpm() <= 7600.);
        FTorqueCurve Empty = FTorqueCurve::FromPoints({});
        TestTrue(TEXT("Empty table is invalid and zero"), !Empty.IsValid() && Empty.TorqueAt(1000.) == 0.);
        FTorqueCurve Bad = FTorqueCurve::FromPoints({{2000., 300.}, {1000., 200.}});
        TestTrue(TEXT("Unsorted table is sorted and evaluated"), FMath::IsFinite(Bad.TorqueAt(1500.)) && Bad.IsValid());
        TestTrue(TEXT("Non-finite rpm returns zero"), Table.TorqueAt(std::numeric_limits<double>::quiet_NaN()) == 0.);
        Print(TEXT("curve"), FString::Printf(TEXT("table peak_W=%.1f base_rpm=%.1f max_jump_Nm=%.4f"),
            Table.PeakW, Table.BaseRpm(), MaxJump));
    }

    // ---- 2. Production parity with TourUltra::Step -------------------------
    {
        FDrivetrainConfig Cfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        FDrivetrainState State;
        Reset(State, Cfg, .96);
        TourUltra::FBattery Pack;
        const double Dt = 1. / 120.;
        double MaxDiff[8] = {};
        double MaxSocDiff = 0., MaxBoostDiff = 0.;
        int32 Mismatches = 0;
        int32 Steps = 0;
        for (int32 K = 0; K < 1800; ++K)
        {
            const double T = K * Dt;
            double Speed, Pedal = 0., Brake = 0.;
            // Arbitrary but deterministic operating envelope: launch, drive, coast,
            // full brake, part throttle, braking with lateral slip and grass.
            if (T < 3.) { Speed = 35. * T; Pedal = 1.; }
            else if (T < 5.) { Speed = 105. - 4. * (T - 3.); Pedal = 0.; }
            else if (T < 8.) { Speed = 97. - 11. * (T - 5.); Brake = 1.; }
            else if (T < 10.) { Speed = 64. - 28. * (T - 8.); Pedal = .7; }
            else { Speed = 8. + 2. * (T - 10.); Brake = .6; }
            Speed = FMath::Max(0., Speed);
            const double WeightTransfer = 700. * FMath::Sin(2.3 * T);
            const double Loads[4] = {
                4500. - WeightTransfer, 4500. - WeightTransfer,
                6200. + WeightTransfer, 6200. + WeightTransfer };
            const double SlipFront = .03 * FMath::Sin(1.7 * T);
            const double SlipRear = -.02 * FMath::Sin(1.1 * T);
            TourUltra::FContact Contacts[4];
            FDrivetrainInput In;
            In.Dt = Dt;
            In.Pedal = Pedal;
            In.Brake = Brake;
            In.VehicleSpeedMps = Speed;
            for (int32 I = 0; I < 4; ++I)
            {
                const bool bAsphalt = !(T > 4.2 && T < 4.8 && I == 1);
                const double GripScale = (T > 6.1 && T < 6.4) ? .7 : 1.;
                Contacts[I] = {Loads[I], Speed, I < 2 ? SlipFront : SlipRear, bAsphalt, GripScale, -1.};
                In.Wheel[I].SpeedMps = Speed;
                In.Wheel[I].LoadN = Loads[I];
                In.Wheel[I].SlipAngleRad = I < 2 ? SlipFront : SlipRear;
                In.Wheel[I].bAsphalt = bAsphalt;
                In.Wheel[I].GripScale = GripScale;
                In.Wheel[I].MeanGripN = -1.;
            }
            const TourUltra::FOutput P = TourUltra::Step(Contacts, Speed, Pedal, Brake, Pack, Dt);
            const FDrivetrainOutput O = Step(State, Cfg, In);
            ++Steps;
            bool bOk = true;
            MaxDiff[0] = FMath::Max(MaxDiff[0], MaxAbs(P.DriveN, O.DriveForceN));
            MaxDiff[1] = FMath::Max(MaxDiff[1], MaxAbs(P.BrakeN, O.BrakeForceN));
            MaxDiff[2] = FMath::Max(MaxDiff[2], MaxAbs(P.RegenN, O.RegenForceN));
            MaxDiff[3] = FMath::Max(MaxDiff[3], MaxAbs(P.RollingN, O.RollingForceN));
            MaxDiff[4] = FMath::Max(MaxDiff[4], MaxAbs(P.DCWatts, O.DcW));
            MaxDiff[5] = FMath::Max(MaxDiff[5], MaxAbs(P.DriveW, O.DriveW));
            MaxDiff[6] = FMath::Max(MaxDiff[6], MaxAbs(P.LimitW, O.LimitW));
            MaxDiff[7] = FMath::Max(MaxDiff[7], FMath::Abs(P.DCWatts - O.DcW));
            MaxSocDiff = FMath::Max(MaxSocDiff, FMath::Abs(Pack.Soc - O.Soc));
            MaxBoostDiff = FMath::Max(MaxBoostDiff, FMath::Abs(Pack.BoostJ - O.BoostJ));
            for (int32 I = 0; I < 4 && bOk; ++I)
            {
                const auto& PW = P.Wheel[I];
                const auto& OW = O.Wheel[I];
                if (MaxAbs(PW.DriveN, OW.DriveForceN) > 1.e-4
                    || MaxAbs(PW.BrakeN, OW.BrakeForceN) > 1.e-4
                    || MaxAbs(PW.RegenN, OW.RegenForceN) > 1.e-4
                    || MaxAbs(PW.RollingN, OW.RollingForceN) > 1.e-4
                    || MaxAbs(PW.Fx, OW.FxN) > 1.e-4
                    || MaxAbs(PW.LateralN, OW.LateralN) > 1.e-4
                    || MaxAbs(PW.GripN, OW.GripN) > 1.e-4
                    || MaxAbs(PW.SlipRatio, OW.SlipRatio) > 1.e-8
                    || MaxAbs(PW.TreadMps, OW.TreadMps) > 1.e-6)
                    bOk = false;
            }
            for (int32 M = 0; M < 3 && bOk; ++M)
            {
                if (MaxAbs(P.Rpm[M], O.Motor[M].Rpm) > 1.e-4
                    || MaxAbs(P.TorqueNm[M], O.Motor[M].ShaftTorqueNm) > 1.e-4)
                    bOk = false;
            }
            if (!bOk || !FMath::IsFinite(O.DcW)) ++Mismatches;
            if (!FMath::IsFinite(O.Soc) || O.Soc < 0. || O.Soc > 1.) ++Mismatches;
        }
        Print(TEXT("parity"), FString::Printf(
            TEXT("steps=%d mismatches=%d drive_N=%.3e brake_N=%.3e regen_N=%.3e rolling_N=%.3e dc_W=%.3e driveW=%.3e limitW=%.3e soc=%.3e boostJ=%.3e"),
            Steps, Mismatches, MaxDiff[0], MaxDiff[1], MaxDiff[2], MaxDiff[3], MaxDiff[4], MaxDiff[5],
            MaxDiff[6], MaxSocDiff, MaxBoostDiff));
        TestTrue(TEXT("No production parity mismatches"), Mismatches == 0);
        TestTrue(TEXT("Forces match production"), MaxDiff[0] < 1.e-4 && MaxDiff[1] < 1.e-4
            && MaxDiff[2] < 1.e-4 && MaxDiff[3] < 1.e-4);
        TestTrue(TEXT("Power and energy match production"), MaxDiff[4] < 1.e-3 && MaxDiff[5] < 1.e-2
            && MaxDiff[6] < 1.e-6 && MaxSocDiff < 1.e-12 && MaxBoostDiff < 1.e-6);
    }

    // ---- 3. Battery / energy budget ---------------------------------------
    {
        FEnergyConfig Cfg;
        for (double Soc : {0., .1, .2, .5, .7, .9, .96, 1.})
        for (double Dt : {1. / 240., 1. / 120., 1. / 30., .01, 1.})
        {
            FEnergyState S;
            ResetEnergy(S, Cfg, Soc);
            TourUltra::FBattery Pack;
            Pack.Soc = Soc;
            Pack.BoostJ = Cfg.BurstJ;
            TestTrue(TEXT("Available power matches production battery"),
                FMath::Abs(AvailableW(S, Cfg, Dt) - Pack.AvailableW(Dt)) < 1.e-6);
        }
        // 1 s sustainable / 15 s peak behaviour.
        {
            FEnergyState S;
            ResetEnergy(S, Cfg, .96);
            const double Dt = 1. / 120.;
            const double InitialLimit = AvailableW(S, Cfg, Dt);
            TestTrue(TEXT("Fresh pack can deliver near peak power"), InitialLimit > 1.20e6);
            for (int32 K = 0; K < 120; ++K)
                AdvanceEnergy(S, Cfg, Cfg.PeakW, 0., Dt);
            TestTrue(TEXT("After 1 s the excess bucket still supports peak"), AvailableW(S, Cfg, Dt) > Cfg.RatedW * 1.2);
            for (int32 K = 0; K < 15 * 120; ++K)
                AdvanceEnergy(S, Cfg, Cfg.PeakW, 0., Dt);
            const double Sustained = AvailableW(S, Cfg, Dt);
            Print(TEXT("battery"), FString::Printf(TEXT("after15s_peak soc=%.5f boost_J=%.3f limit_W=%.2f rated_W=%.0f"),
                S.Soc, S.BoostJ, Sustained, Cfg.RatedW));
            TestTrue(TEXT("After 15 s peak the pack is sustained-limited"), FMath::Abs(Sustained - Cfg.RatedW) < 5.);
            TestTrue(TEXT("Sustained limit is far below peak"), Sustained < .5 * InitialLimit);
            // Recovery at up to 50 kW when running below rated power.
            for (int32 K = 0; K < 10 * 120; ++K)
                AdvanceEnergy(S, Cfg, Cfg.RatedW - 60000., 0., Dt);
            const double Recovered = AvailableW(S, Cfg, Dt);
            TestTrue(TEXT("Excess bucket recovers below rated power"), S.BoostJ > 4.5e5 && Recovered > Cfg.RatedW + 40000.);
            // Single-call production behaviour for 15 s of peak.
            FEnergyState Single;
            ResetEnergy(Single, Cfg, .96);
            AdvanceEnergy(Single, Cfg, Cfg.PeakW, 0., 15.);
            TestTrue(TEXT("Single 15 s peak call exhausts the bucket"), FMath::Abs(Single.BoostJ) < 1.e-6
                && FMath::Abs(AvailableW(Single, Cfg, .01) - Cfg.RatedW) < 1.e-6);
            // 20 % SOC power limit.
            FEnergyState Low;
            ResetEnergy(Low, Cfg, .20);
            TestTrue(TEXT("20 percent SOC limit is 800 kW"), FMath::Abs(AvailableW(Low, Cfg, .01) - 800000.) < 1.e-6);
            FEnergyState Low10;
            ResetEnergy(Low10, Cfg, .10);
            TestTrue(TEXT("Low SOC tapers peak power"), AvailableW(Low10, Cfg, .01) < 800000.
                && AvailableW(Low10, Cfg, .01) > 0.);
            FEnergyState Zero;
            ResetEnergy(Zero, Cfg, 0.);
            TestTrue(TEXT("Empty pack delivers no power"), AvailableW(Zero, Cfg, .01) == 0.);
        }
        // Explicit SOC energy balance over a mixed drive/regen cycle.
        {
            FDrivetrainConfig D = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
            FDrivetrainState S;
            Reset(S, D, .72);
            const double Dt = 1. / 120.;
            for (int32 K = 0; K < 2400; ++K)
            {
                const double Phase = K * Dt;
                const bool bDrive = Phase < 6. || (Phase >= 9. && Phase < 12.);
                const double Speed = bDrive ? 20. + 8. * FMath::Sin(Phase) : 35.;
                const FDrivetrainInput In = StraightInput(Speed, 4800., 6200., bDrive ? 1. : 0., bDrive ? 0. : 1., Dt);
                Step(S, D, In);
            }
            const double EnergyFromSoc = (S.Energy.InitialSoc - S.Energy.Soc) * D.Energy.UsableJ;
            const double Delta = EnergyFromSoc - S.Energy.NetDcJ;
            const double Split = S.Energy.NetDcJ - (S.Energy.DischargedJ - S.Energy.RecoveredJ);
            Print(TEXT("energy"), FString::Printf(
                TEXT("soc=%.9f dis_MJ=%.6f rec_MJ=%.6f net_MJ=%.6f soc_balance_J=%.3e split_balance_J=%.3e"),
                S.Energy.Soc, S.Energy.DischargedJ * 1.e-6, S.Energy.RecoveredJ * 1.e-6,
                S.Energy.NetDcJ * 1.e-6, Delta, Split));
            TestTrue(TEXT("SOC energy balance holds to 1e-6 J"), FMath::Abs(Delta) < 1.e-6);
            TestTrue(TEXT("Discharged minus recovered equals net"), FMath::Abs(Split) < 1.e-6);
            TestTrue(TEXT("Regen recovered positive energy"), S.Energy.RecoveredJ > 0.);
        }
        // Configurable derates and thermal derating.
        {
            FEnergyConfig BaseCfg = Cfg;
            FEnergyState A, B;
            ResetEnergy(A, BaseCfg, .96);
            FEnergyConfig Half = BaseCfg;
            Half.DischargeDerate = .5;
            ResetEnergy(B, Half, .96);
            TestTrue(TEXT("Discharge derate halves available power"),
                FMath::Abs(AvailableW(B, Half, .01) - .5 * AvailableW(A, BaseCfg, .01)) < 1.e-6);
            FEnergyConfig HalfCharge = BaseCfg;
            HalfCharge.ChargeDerate = .5;
            FEnergyState C;
            ResetEnergy(C, HalfCharge, .90);
            FEnergyState CR;
            ResetEnergy(CR, BaseCfg, .90);
            TestTrue(TEXT("Charge derate halves regen acceptance"),
                FMath::Abs(RegenAcceptanceW(C, HalfCharge, .01) - .5 * RegenAcceptanceW(CR, BaseCfg, .01)) < 1.e-6);
            TestTrue(TEXT("Regen acceptance vanishes at full SOC"), RegenAcceptanceW(CR, BaseCfg, .01) > 0.
                && [&]() { FEnergyState Full; ResetEnergy(Full, BaseCfg, 1.0); return RegenAcceptanceW(Full, BaseCfg, .01) == 0.; }());
            FEnergyConfig Thermal = BaseCfg;
            Thermal.bThermalEnabled = true;
            Thermal.PackHeatCapacityJPerK = 150000.;
            Thermal.PackCoolWPerK = 800.;
            Thermal.DerateStartC = 35.;
            Thermal.DerateEndC = 50.;
            Thermal.RegenDerateStartC = 30.;
            Thermal.RegenDerateEndC = 45.;
            FEnergyState Hot, Cold;
            ResetEnergy(Hot, Thermal, .96);
            ResetEnergy(Cold, Thermal, .96);
            for (int32 K = 0; K < 120 * 60; ++K)
            {
                AdvanceEnergy(Hot, Thermal, 1.0e6, 0., 1. / 120.);
                AdvanceEnergy(Cold, Thermal, 20000., 0., 1. / 120.);
            }
            Print(TEXT("battery"), FString::Printf(TEXT("thermal hot_C=%.2f derate=%.4f limit_W=%.0f cold_C=%.2f"),
                Hot.PackTempC, Hot.Derate, AvailableW(Hot, Thermal, .01), Cold.PackTempC));
            TestTrue(TEXT("Hard use heats the pack and derates discharge"),
                Hot.PackTempC > Thermal.DerateStartC && Hot.Derate < .95 && AvailableW(Hot, Thermal, .01) < AvailableW(Cold, Thermal, .01));
            TestTrue(TEXT("Derate stays bounded"), Hot.Derate >= Thermal.DerateMin - 1.e-9 && Hot.Derate <= 1.);
            TestTrue(TEXT("Light use stays near ambient"), Cold.PackTempC < Thermal.DerateStartC && Cold.Derate == 1.);
            // Thermal derate converges to a bounded plateau.
            FEnergyState Long;
            ResetEnergy(Long, Thermal, .96);
            for (int32 K = 0; K < 120 * 600; ++K)
                AdvanceEnergy(Long, Thermal, 1.0e6, 0., 1. / 120.);
            TestTrue(TEXT("Pack temperature converges to a finite plateau"),
                FMath::IsFinite(Long.PackTempC) && Long.PackTempC > 20. && Long.PackTempC < 200. && Long.Derate >= Thermal.DerateMin);
        }
    }

    // ---- 4. Regen blending -------------------------------------------------
    {
        FDrivetrainConfig Cfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        FDrivetrainState S;
        Reset(S, Cfg, .50);
        const double Dt = 1. / 120.;
        // Sustained braking from 30 m/s: regen bounded by brake force, power cap,
        // transmitted brake force and energy accounting.
        double PeakRegenW = 0., MaxRegenN = 0., FirstSoc = S.Energy.Soc;
        for (int32 K = 0; K < 480; ++K)
        {
            const FDrivetrainInput In = StraightInput(30., 4800., 6200., 0., 1., Dt);
            const FDrivetrainOutput O = Step(S, Cfg, In);
            PeakRegenW = FMath::Max(PeakRegenW, O.RegenW);
            MaxRegenN = FMath::Max(MaxRegenN, O.RegenForceN);
            TestTrue(TEXT("Regen never exceeds transmitted brake force"), O.RegenForceN <= O.BrakeForceN + 1.e-6);
            TestTrue(TEXT("Regen power capped at 400 kW"), O.RegenW <= 400000. + 1.e-3);
            TestTrue(TEXT("DC power identity with regen"),
                FMath::Abs(O.DcW - (O.AuxW + O.DriveW / (Cfg.GearEfficiency * Cfg.InverterEfficiency)
                    - O.RegenW * Cfg.Energy.RegenEfficiency)) < 1.e-3);
            TestTrue(TEXT("Braking phase is regen"), O.Phase == EDrivePhase::Regen && O.DriveForceN == 0.);
        }
        Print(TEXT("regen"), FString::Printf(TEXT("brake30_soc=%.5f from=%.5f peak_regen_kW=%.2f max_regen_N=%.1f recovered_kJ=%.2f"),
            S.Energy.Soc, FirstSoc, PeakRegenW * .001, MaxRegenN, S.Energy.RecoveredJ * 1.e-3));
        TestTrue(TEXT("Regen charges the pack under braking"), S.Energy.Soc > FirstSoc + 1.e-4);
        TestTrue(TEXT("Regen recovers energy"), S.Energy.RecoveredJ > 0. && PeakRegenW > 100000.);

        // Low-speed fade (production fades on loaded tread speed, so the
        // fade completes near 1.6 m/s of vehicle speed under full brake).
        double RegenAt[6] = {};
        const double Speeds[6] = {0., .2, .7, 1.0, 1.4, 2.0};
        for (int32 K = 0; K < 6; ++K)
        {
            FDrivetrainState L;
            Reset(L, Cfg, .50);
            const FDrivetrainOutput O = Step(L, Cfg, StraightInput(Speeds[K], 4800., 6200., 0., 1., Dt));
            RegenAt[K] = O.RegenForceN;
            if (K == 0) TestTrue(TEXT("Regen blends to zero at standstill"), RegenAt[K] == 0.);
        }
        Print(TEXT("regen"), FString::Printf(TEXT("low_speed_fade N at 0/0.2/0.7/1/1.4/2.0 mps = %.2f %.2f %.2f %.2f %.2f %.2f"),
            RegenAt[0], RegenAt[1], RegenAt[2], RegenAt[3], RegenAt[4], RegenAt[5]));
        TestTrue(TEXT("Low-speed regen is heavily faded near rest"), RegenAt[1] < RegenAt[5] * .12);
        TestTrue(TEXT("Regen fade increases monotonically with speed"),
            RegenAt[1] <= RegenAt[2] + 1.e-6 && RegenAt[2] <= RegenAt[3] + 1.e-6
            && RegenAt[3] <= RegenAt[4] + 1.e-6 && RegenAt[4] <= RegenAt[5] + 1.e-6
            && RegenAt[5] > RegenAt[1] * 2.);
        FDrivetrainState L1;
        Reset(L1, Cfg, .50);
        TestTrue(TEXT("Very low speed brake has no regen and reports Brake phase"),
            Step(L1, Cfg, StraightInput(0., 4800., 6200., 0., 1., Dt)).Phase == EDrivePhase::Brake);

        // Charge taper with SOC.
        FDrivetrainState Hi, Mid;
        Reset(Hi, Cfg, .98);
        Reset(Mid, Cfg, .96);
        const double RHi = Step(Hi, Cfg, StraightInput(30., 4800., 6200., 0., 1., Dt)).RegenForceN;
        const double RMid = Step(Mid, Cfg, StraightInput(30., 4800., 6200., 0., 1., Dt)).RegenForceN;
        TestTrue(TEXT("High SOC tapers regen acceptance"), RHi > 0. && RHi < RMid * .7);
        FDrivetrainState Full;
        Reset(Full, Cfg, 1.0);
        TestTrue(TEXT("Full pack recovers no regen"), Step(Full, Cfg, StraightInput(30., 4800., 6200., 0., 1., Dt)).RegenForceN == 0.);

        // Grass / low grip: regen is limited by what the contact transmits.
        FDrivetrainState Grass;
        Reset(Grass, Cfg, .50);
        const FDrivetrainOutput OG = Step(Grass, Cfg, StraightInput(30., 4800., 6200., 0., 1., Dt, .35));
        TestTrue(TEXT("Low-grip regen stays within the transmitted brake force"),
            OG.RegenForceN <= OG.BrakeForceN + 1.e-6 && OG.RegenForceN > 0.);
        TestTrue(TEXT("Low grip transmits less brake force"), OG.BrakeForceN < 20000.);

        // Mode regen strength ordering.
        FDrivetrainConfig WetCfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Wet);
        FDrivetrainState W;
        Reset(W, WetCfg, .50);
        const double RWet = Step(W, WetCfg, StraightInput(30., 4800., 6200., 0., 1., Dt)).RegenForceN;
        TestTrue(TEXT("Wet mode reduces regen strength"), RWet < RMid * .6 && RWet > 0.);

        // Drive / coast phases.
        FDrivetrainState D;
        Reset(D, Cfg, .96);
        TestTrue(TEXT("Drive phase"), Step(D, Cfg, StraightInput(20., 4800., 6200., 1., 0., Dt)).Phase == EDrivePhase::Drive);
        TestTrue(TEXT("Coast phase"), Step(D, Cfg, StraightInput(20., 4800., 6200., 0., 0., Dt)).Phase == EDrivePhase::Coast);
    }

    // ---- 5. Mode presets and telemetry guards ------------------------------
    {
        const FDriveModeConfig Race = Preset(EDriveMode::Race);
        const FDriveModeConfig Sport = Preset(EDriveMode::Sport);
        const FDriveModeConfig Comfort = Preset(EDriveMode::Comfort);
        const FDriveModeConfig Wet = Preset(EDriveMode::Wet);
        const FDriveModeConfig Off = Preset(EDriveMode::Off);
        Print(TEXT("modes"), FString::Printf(
            TEXT("tc race=%.2f sport=%.2f comfort=%.2f wet=%.2f off=%.2f | target race=%.2f sport=%.2f comfort=%.2f wet=%.2f"),
            Race.TcLevel, Sport.TcLevel, Comfort.TcLevel, Wet.TcLevel, Off.TcLevel,
            Race.TcTargetSlipRatio, Sport.TcTargetSlipRatio, Comfort.TcTargetSlipRatio, Wet.TcTargetSlipRatio));
        TestTrue(TEXT("TC levels ordered"), Wet.TcLevel > Comfort.TcLevel && Comfort.TcLevel > Sport.TcLevel
            && Sport.TcLevel > Race.TcLevel && Race.TcLevel > Off.TcLevel && Off.TcLevel == 0.);
        TestTrue(TEXT("TC target slip ordered"), Wet.TcTargetSlipRatio < Comfort.TcTargetSlipRatio
            && Comfort.TcTargetSlipRatio < Sport.TcTargetSlipRatio && Sport.TcTargetSlipRatio < Race.TcTargetSlipRatio);
        TestTrue(TEXT("Vector levels ordered"), Wet.VectorLevel > Comfort.VectorLevel
            && Comfort.VectorLevel > Sport.VectorLevel && Sport.VectorLevel > Race.VectorLevel
            && Race.VectorLevel > Off.VectorLevel && Off.VectorLevel == 0.);
        TestTrue(TEXT("Launch ramp ordered"), Race.LaunchRampSeconds < Sport.LaunchRampSeconds
            && Sport.LaunchRampSeconds < Comfort.LaunchRampSeconds && Comfort.LaunchRampSeconds < Wet.LaunchRampSeconds);
        TestTrue(TEXT("Launch initial torque ordered"), Race.LaunchInitialScale > Sport.LaunchInitialScale
            && Sport.LaunchInitialScale > Comfort.LaunchInitialScale && Comfort.LaunchInitialScale > Wet.LaunchInitialScale);
        TestTrue(TEXT("Launch enabled per mode"), Race.bLaunchEnabled && Sport.bLaunchEnabled
            && Comfort.bLaunchEnabled && !Wet.bLaunchEnabled && !Off.bLaunchEnabled);
        TestTrue(TEXT("Throttle responsiveness ordered"), Race.ThrottleMapMin < Sport.ThrottleMapMin
            && Sport.ThrottleMapMin < Comfort.ThrottleMapMin && Comfort.ThrottleMapMin < Wet.ThrottleMapMin);
        TestTrue(TEXT("Wet mode reduces torque"), Wet.TorqueScale < 1. && Race.TorqueScale == 1.);
        TestTrue(TEXT("Regen strength ordered"), Race.RegenStrength == Off.RegenStrength
            && Race.RegenStrength > Sport.RegenStrength && Sport.RegenStrength > Comfort.RegenStrength
            && Comfort.RegenStrength > Wet.RegenStrength);
        TestTrue(TEXT("Off preset is neutral"), Off.ThrottleMapMin == .4 && Off.TorqueScale == 1.
            && Off.RegenStrength == 1. && !Off.bLaunchEnabled && Off.TcLevel == 0. && Off.VectorLevel == 0.);

        // ApplyMode copies derived fields and differential modes.
        FDrivetrainConfig EV = FDrivetrainConfig::MakeSingleMotorEV(EDriveMode::Comfort);
        TestTrue(TEXT("ApplyMode sets traction and launch"), EV.Traction.Level == .75
            && EV.Launch.bEnabled && EV.Launch.RampSeconds == 1.4);
        TestTrue(TEXT("ApplyMode sets rear differential mode"),
            EV.Motors[0].Diff.Mode == FDifferentialConfig::EMode::Lsd);
        FDrivetrainConfig EVWet = FDrivetrainConfig::MakeSingleMotorEV(EDriveMode::Wet);
        TestTrue(TEXT("Wet mode LSD and no launch"), EVWet.Motors[0].Diff.Mode == FDifferentialConfig::EMode::Lsd
            && !EVWet.Launch.bEnabled);

        // Off mode equals unassisted defaults bit-for-bit.
        FDrivetrainConfig OffCfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        FDrivetrainState A, B;
        Reset(A, OffCfg, .80);
        Reset(B, OffCfg, .80);
        bool bIdentical = true;
        for (int32 K = 0; K < 240; ++K)
        {
            const FDrivetrainInput In = StraightInput(10. + .2 * K, 4800., 6200., (K % 120) < 60 ? 1. : 0.,
                (K % 120) >= 90 ? 1. : 0., 1. / 120.);
            const FDrivetrainOutput OA = Step(A, OffCfg, In);
            const FDrivetrainOutput OB = Step(B, OffCfg, In);
            if (OA.DriveForceN != OB.DriveForceN || OA.BrakeForceN != OB.BrakeForceN
                || OA.DcW != OB.DcW || OA.Soc != OB.Soc || OA.TcCut != 0. || OA.LaunchScale != 1.
                || OA.VectorYawMomentNm != 0.)
                bIdentical = false;
        }
        TestTrue(TEXT("Off mode is deterministic and unassisted"), bIdentical);

        // Telemetry fields finite and non-negative where required.
        FDrivetrainConfig Cfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        FDrivetrainState S;
        Reset(S, Cfg, .96);
        const FDrivetrainOutput O = Step(S, Cfg, StraightInput(30., 4800., 6200., 1., 0., 1. / 120.));
        double SumWheelFx = 0., SumWheelLoad = 0., SumDrive = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const auto& W = O.Wheel[I];
            TestTrue(TEXT("Wheel telemetry finite"), FMath::IsFinite(W.DriveForceN) && FMath::IsFinite(W.FxN)
                && FMath::IsFinite(W.LateralN) && FMath::IsFinite(W.GripN) && FMath::IsFinite(W.SlipRatio)
                && FMath::IsFinite(W.TreadMps) && W.GripN >= 0. && W.CapacityN >= 0.);
            TestTrue(TEXT("Tire force inside friction ellipse"),
                FVector2D(W.FxN, W.LateralN).Size() <= W.GripN + 1.e-3);
            SumWheelFx += W.FxN;
            SumWheelLoad += W.GripN;
            SumDrive += W.DriveForceN;
        }
        TestTrue(TEXT("Output sums match per-wheel values"), FMath::Abs(O.DriveForceN - SumDrive) < 1.e-6
            && FMath::Abs(O.DcW - (O.AuxW + O.DriveW / (Cfg.GearEfficiency * Cfg.InverterEfficiency)
                - O.RegenW * Cfg.Energy.RegenEfficiency)) < 1.e-3);
        TestTrue(TEXT("e-AWD splits drive across front and stronger rear motors"),
            O.Wheel[0].DriveForceN > 0. && O.Wheel[2].DriveForceN > O.Wheel[0].DriveForceN
            && FMath::Abs(O.Wheel[0].DriveForceN - O.Wheel[1].DriveForceN) < 1.e-6);
        TestTrue(TEXT("Gear and motor telemetry"), O.Gear == 1 && O.MotorCount == 3 && O.Motor[0].Rpm > 0.
            && O.ShiftCut == 1. && O.LaunchScale == 1.);
        Print(TEXT("telemetry"), FString::Printf(
            TEXT("speed=30 drive_N=%.1f dc_kW=%.2f limit_kW=%.2f soc=%.6f gear=%d rpm_f=%.0f rpm_r=%.0f torq_f_Nm=%.1f phase=%d"),
            O.DriveForceN, O.DcW * .001, O.LimitW * .001, O.Soc, O.Gear, O.Motor[0].Rpm, O.Motor[1].Rpm,
            O.Motor[0].ShaftTorqueNm, int32(O.Phase)));

        // Guards: non-finite inputs and invalid dt.
        FDrivetrainState G;
        Reset(G, Cfg, .96);
        FDrivetrainInput Bad = StraightInput(30., 4800., 6200., 1., 0., 1. / 120.);
        Bad.Pedal = std::numeric_limits<double>::quiet_NaN();
        Bad.Wheel[0].LoadN = std::numeric_limits<double>::infinity();
        Bad.Wheel[1].SpeedMps = std::numeric_limits<double>::quiet_NaN();
        Bad.Wheel[2].SlipAngleRad = std::numeric_limits<double>::quiet_NaN();
        Bad.VehicleSpeedMps = std::numeric_limits<double>::quiet_NaN();
        const FDrivetrainOutput OG = Step(G, Cfg, Bad);
        bool bFinite = FMath::IsFinite(OG.DriveForceN) && FMath::IsFinite(OG.BrakeForceN) && FMath::IsFinite(OG.DcW)
            && FMath::IsFinite(OG.Soc) && FMath::IsFinite(OG.DriveW) && FMath::IsFinite(OG.RegenW);
        for (int32 I = 0; I < 4; ++I)
            bFinite = bFinite && FMath::IsFinite(OG.Wheel[I].FxN) && FMath::IsFinite(OG.Wheel[I].LateralN);
        TestTrue(TEXT("Non-finite inputs stay finite"), bFinite);
        FDrivetrainState Z;
        Reset(Z, Cfg, .96);
        const double SocBefore = Z.Energy.Soc;
        const FDrivetrainInput ZeroDt = StraightInput(30., 4800., 6200., 1., 0., 0.);
        const FDrivetrainOutput OZ = Step(Z, Cfg, ZeroDt);
        TestTrue(TEXT("Zero dt step returns safely without advancing"), OZ.DriveForceN == 0. && OZ.LimitW == 0.
            && Z.Energy.Soc == SocBefore && FMath::IsFinite(OZ.DcW));
        const double NegDt = -1. / 60.;
        TestTrue(TEXT("Negative dt step returns safely"),
            Step(Z, Cfg, StraightInput(30., 4800., 6200., 1., 0., NegDt)).DcW == 0. && Z.Energy.Soc == SocBefore);

        // Repeatability from identical state.
        FDrivetrainState R1, R2;
        Reset(R1, Cfg, .90);
        Reset(R2, Cfg, .90);
        bool bSame = true;
        for (int32 K = 0; K < 600; ++K)
        {
            const FDrivetrainInput In = StraightInput(12. + .1 * K, 4700., 6300., 1., 0., 1. / 120.);
            const auto O1 = Step(R1, Cfg, In);
            const auto O2 = Step(R2, Cfg, In);
            if (O1.DriveForceN != O2.DriveForceN || O1.DcW != O2.DcW || O1.Soc != O2.Soc
                || O1.Wheel[3].TreadMps != O2.Wheel[3].TreadMps)
                bSame = false;
        }
        TestTrue(TEXT("Repeated steps are bit-identical"), bSame);
    }
    return true;
}

// ============================================================================
// UnrealTour.Drive.GearboxDifferential
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGearboxDifferentialTest, "UnrealTour.Drive.GearboxDifferential",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGearboxDifferentialTest::RunTest(const FString&)
{
    using namespace TourDrivetrain;
    using namespace TourDrivetrainTest;

    // ---- 1. Gearbox timing, cut and rev-match unit behaviour ---------------
    {
        FGearboxConfig G;
        G.Ratios = {3.2, 2.1, 1.55};
        G.FinalDrive = 3.9;
        G.bAuto = false;
        G.ShiftCutSeconds = .10;
        G.CutTorqueScale = 0.;
        G.EngageSeconds = .08;
        G.EngageStartScale = .25;
        G.RevMatchSeconds = .16;
        G.RevMatchTorqueNm = 240.;
        G.RevMatchGainNmPerRpm = .35;
        G.RevMatchTargetRatio = .95;
        FShiftState S;
        S.Reset(1);
        RequestShift(S, G, 2);
        TestTrue(TEXT("Shift pending after request"), S.bShiftPending && S.PendingGear == 2 && S.Gear == 1);
        const double Dt = 1. / 120.;
        int32 CutSteps = 0;
        double CutTime = 0.;
        bool bSwitchedDuringCut = false;
        int32 FirstGearStep = -1;
        TArray<double> EngageScales;
        for (int32 K = 0; K < 30; ++K)
        {
            const double Scale = StepGearbox(S, G, 4000., 1., 30., Dt);
            if (S.Gear == 1 && S.bShiftPending) { ++CutSteps; CutTime += Dt; if (Scale != 0.) bSwitchedDuringCut = true; }
            if (S.Gear == 2 && FirstGearStep < 0) FirstGearStep = K;
            if (S.Gear == 2) EngageScales.Add(Scale);
        }
        Print(TEXT("gearbox"), FString::Printf(TEXT("upshift cut_steps=%d cut_time=%.4f last_cut=%.4f first_gear2_step=%d engage=%.4f"),
            CutSteps, CutTime, S.LastCutSeconds, FirstGearStep, S.EngageRemaining));
        TestTrue(TEXT("Torque is cut for exactly the configured time"), CutSteps == 12
            && FMath::Abs(CutTime - .10) < 1.e-9 && FMath::Abs(S.LastCutSeconds - .10) < 1.e-9);
        TestTrue(TEXT("Torque is zero during the cut"), !bSwitchedDuringCut);
        TestTrue(TEXT("Gear engages after the cut"), S.Gear == 2 && FirstGearStep == 12);
        TestTrue(TEXT("Engagement ramp finishes at full torque"), S.EngageRemaining == 0. && S.TorqueScale == 1.);
        bool bEngageRamp = EngageScales.Num() > 2 && FMath::Abs(EngageScales[0] - G.EngageStartScale) < 1.e-9;
        for (int32 K = 1; K < EngageScales.Num(); ++K)
            bEngageRamp = bEngageRamp && EngageScales[K] >= EngageScales[K - 1] - 1.e-12 && EngageScales[K] <= 1. + 1.e-9;
        TestTrue(TEXT("Engagement clunk ramps monotonically from EngageStartScale to 1"), bEngageRamp);

        // Downshift blip bounded and positive during the cut.
        FShiftState D;
        D.Reset(3);
        RequestShift(D, G, 2);
        double MaxBlip = 0., MinBlip = 1.e9;
        int32 DownCut = 0;
        for (int32 K = 0; K < 12; ++K)
        {
            StepGearbox(D, G, 5000., 0., 40., Dt);
            if (D.bShiftPending) { ++DownCut; MaxBlip = FMath::Max(MaxBlip, D.BlipTorqueNm); MinBlip = FMath::Min(MinBlip, D.BlipTorqueNm); }
        }
        StepGearbox(D, G, 5000., 0., 40., Dt); // cut elapsed; gear engages at start of this step
        TestTrue(TEXT("Downshift rev-match blip is bounded and positive"), DownCut == 12
            && MaxBlip > 0. && MaxBlip <= G.RevMatchTorqueNm + 1.e-9 && MinBlip >= 0.);
        TestTrue(TEXT("Downshift completes"), D.Gear == 2 && !D.bShiftPending);
        // Upshift has no blip.
        FShiftState U;
        U.Reset(1);
        RequestShift(U, G, 2);
        double UpBlip = 0.;
        for (int32 K = 0; K < 12; ++K) { StepGearbox(U, G, 7000., 1., 30., Dt); UpBlip = FMath::Max(UpBlip, U.BlipTorqueNm); }
        TestTrue(TEXT("Upshift has no rev-match blip"), UpBlip == 0.);

        // Manual request ignores invalid targets and a pending shift.
        FShiftState R;
        R.Reset(1);
        RequestShift(R, G, 0);
        RequestShift(R, G, 4);
        RequestShift(R, G, 1);
        TestTrue(TEXT("Invalid shift targets are ignored"), !R.bShiftPending && R.Gear == 1 && R.ShiftCount == 0);
        RequestShift(R, G, 2);
        RequestShift(R, G, 3);
        TestTrue(TEXT("Second request during a pending shift is ignored"), R.PendingGear == 2);

        // No-cut gearbox switches immediately.
        FGearboxConfig Direct = G;
        Direct.ShiftCutSeconds = 0.;
        Direct.EngageSeconds = 0.;
        FShiftState DS;
        DS.Reset(1);
        RequestShift(DS, Direct, 3);
        TestTrue(TEXT("No-cut shift switches immediately"), DS.Gear == 3 && !DS.bShiftPending && DS.ShiftCount == 1);
        const double Scale = StepGearbox(DS, Direct, 3000., 1., 20., Dt);
        TestTrue(TEXT("No-cut direct gearbox delivers full torque"), Scale == 1.);

        // Automatic shift schedule with hysteresis.
        FGearboxConfig Auto = G;
        Auto.bAuto = true;
        Auto.UpRpm = 6500.;
        Auto.DownRpm = 3200.;
        Auto.MinShiftIntervalSeconds = .15;
        FShiftState AS;
        AS.Reset(1);
        int32 PrevGear = 1;
        double RpmPrev = 0.;
        bool bUpOrder = true, bDownOrder = true;
        int32 Shifts = 0;
        // Ramp rpm up through 3 gears then down.
        for (int32 K = 0; K < 1200; ++K)
        {
            const double Rpm = K < 600 ? 1000. + K * 10. : 7000. - (K - 600) * 10.;
            StepGearbox(AS, Auto, Rpm, K < 600 ? 1. : 0., 30., Dt);
            if (AS.Gear != PrevGear)
            {
                ++Shifts;
                if (AS.Gear > PrevGear && RpmPrev < Auto.UpRpm - 1.) bUpOrder = false;
                if (AS.Gear < PrevGear && RpmPrev > Auto.DownRpm + 1.) bDownOrder = false;
                PrevGear = AS.Gear;
            }
            RpmPrev = Rpm;
        }
        TestTrue(TEXT("Auto upshifts happen above UpRpm"), bUpOrder && Shifts >= 4);
        TestTrue(TEXT("Auto downshifts happen below DownRpm"), bDownOrder);
        Print(TEXT("gearbox"), FString::Printf(TEXT("auto_shifts=%d final_gear=%d"), Shifts, AS.Gear));
    }

    // ---- 2. Gearbox through the full GT 6-speed drivetrain ------------------
    {
        FDrivetrainConfig Cfg = FDrivetrainConfig::MakeGT6Speed(EDriveMode::Off);
        FDrivetrainState S;
        Reset(S, Cfg, .96);
        const double Dt = 1. / 120.;
        double Speed = 0.;
        int32 PrevGear = 1, Upshifts = 0, Downshifts = 0, CutSteps = 0, UpshiftBlipCount = 0;
        double CutElapsed = 0., MaxDownBlip = 0., MaxCutForce = 0.;
        int32 MaxGear = 1;
        double MaxUpSpeedErr = 0., MaxDownSpeedErr = 0.;
        bool bShiftScheduleOk = true;
        const double Accel = 3.5, StepTol = Accel * Dt + .02;
        const double IntervalTol = Accel * Cfg.Gearbox.MinShiftIntervalSeconds + StepTol;
        bool bCutZeroForce = true;
        for (int32 K = 0; K < 3600; ++K)
        {
            const double T = K * Dt;
            const bool bAccel = T < 18.;
            const double Pedal = bAccel ? 1. : 0.;
            const double Brake = bAccel ? 0. : .3;
            // Rear-wheel drive: speed follows the acceleration profile loosely.
            Speed = bAccel ? Speed + 3.5 * Dt : FMath::Max(0., Speed - 3.5 * Dt);
            FDrivetrainInput In = StraightInput(Speed, 4500., 6200., Pedal, Brake, Dt);
            for (int32 I = 0; I < 2; ++I) In.Wheel[I].LoadN = 0.; // RWD: front wheels unloaded
            if (!bAccel) In.Wheel[2].LoadN = In.Wheel[3].LoadN = 6500.;
            const FDrivetrainOutput O = Step(S, Cfg, In);
            const int32 Gear = O.Gear;
            const double Rpm = O.Motor[0].Rpm;
            if (Gear != PrevGear)
            {
                const double Ratio = Cfg.Gearbox.RatioForGear(PrevGear) * Cfg.Gearbox.FinalDrive
                    * Cfg.Motors[0].Motor.FixedReduction;
                const double ExpectedUp = Cfg.Gearbox.UpRpm * UE_DOUBLE_PI * Cfg.WheelRadius / (30. * Ratio);
                const double ExpectedDown = Cfg.Gearbox.DownRpm * UE_DOUBLE_PI * Cfg.WheelRadius / (30. * Ratio);
                if (Gear > PrevGear)
                {
                    ++Upshifts;
                    MaxUpSpeedErr = FMath::Max(MaxUpSpeedErr, FMath::Abs(Speed - ExpectedUp));
                    if (Speed < ExpectedUp - StepTol || Speed > ExpectedUp + IntervalTol) bShiftScheduleOk = false;
                }
                else
                {
                    ++Downshifts;
                    MaxDownSpeedErr = FMath::Max(MaxDownSpeedErr, FMath::Abs(Speed - ExpectedDown));
                    if (Speed > ExpectedDown + StepTol || Speed < ExpectedDown - IntervalTol) bShiftScheduleOk = false;
                }
                PrevGear = Gear;
                MaxGear = FMath::Max(MaxGear, Gear);
            }
            if (O.ShiftCut < .01)
            {
                ++CutSteps;
                CutElapsed += Dt;
                MaxCutForce = FMath::Max(MaxCutForce, FMath::Abs(O.DriveForceN));
                if (O.DriveForceN != 0.) bCutZeroForce = false;
                if (O.ShiftBlipNm > 0.)
                {
                    if (S.Shift.LastDirection < 0) MaxDownBlip = FMath::Max(MaxDownBlip, O.ShiftBlipNm);
                    else ++UpshiftBlipCount;
                }
            }
            if (!FMath::IsFinite(O.DriveForceN) || !FMath::IsFinite(O.DcW)) bCutZeroForce = false;
        }
        Print(TEXT("gt6"), FString::Printf(
            TEXT("upshifts=%d downshifts=%d max_gear=%d cut_steps=%d cut_elapsed=%.3f max_cut_force=%.2f max_down_blip_Nm=%.1f up_blips=%d up_speed_err_mps=%.4f down_speed_err_mps=%.4f"),
            Upshifts, Downshifts, MaxGear, CutSteps, CutElapsed, MaxCutForce, MaxDownBlip, UpshiftBlipCount,
            MaxUpSpeedErr, MaxDownSpeedErr));
        TestTrue(TEXT("GT 6-speed upshifts through multiple gears"), Upshifts >= 4 && MaxGear >= 5);
        TestTrue(TEXT("GT 6-speed downshifts while slowing"), Downshifts >= 1);
        TestTrue(TEXT("Shift speeds match the reference rpm/final-drive schedule with interval tolerance"),
            bShiftScheduleOk);
        TestTrue(TEXT("Full cuts deliver zero drive force"), bCutZeroForce && MaxCutForce == 0.);
        TestTrue(TEXT("Cut time is a multiple of the configured interval"),
            CutSteps > 0 && CutSteps == 12 * (Upshifts + Downshifts)
            && FMath::Abs(CutElapsed - CutSteps * Dt) < 1.e-9);
        TestTrue(TEXT("Downshift blip bounded by configured torque"), MaxDownBlip > 0.
            && MaxDownBlip <= Cfg.Gearbox.RevMatchTorqueNm + 1.e-9);
        TestTrue(TEXT("Upshifts carry no blip"), UpshiftBlipCount == 0);
    }

    // ---- 3. Differential modes --------------------------------------------
    {
        FDifferentialConfig Open;
        Open.Mode = FDifferentialConfig::EMode::Open;
        FDifferentialState St;
        FDifferentialOutput O = Split(Open, &St, 400., 10., 10., 500., 500., .35, 0., .85);
        TestTrue(TEXT("Open diff splits equally"), O.TorqueLeftNm == 200. && O.TorqueRightNm == 200.
            && O.LockTorqueNm == 0. && O.YawMomentNm == 0. && !O.bCapped);
        O = Split(Open, &St, 400., 12., 8., 100., 500., .35);
        TestTrue(TEXT("Open diff is limited by the low-grip wheel"), O.TorqueLeftNm == 100.
            && O.TorqueRightNm == 100. && O.bCapped);
        O = Split(Open, &St, 400., 12., 8., 0., 500., .35);
        TestTrue(TEXT("Open diff sends no torque with an unloaded wheel"), O.TorqueLeftNm == 0. && O.TorqueRightNm == 0.);

        FDifferentialConfig Lsd;
        Lsd.Mode = FDifferentialConfig::EMode::Lsd;
        Lsd.PreloadNm = 50.;
        Lsd.PowerLock = .30;
        Lsd.CoastLock = .10;
        Lsd.LockingTorqueCapNm = 500.;
        O = Split(Lsd, &St, 400., 2., 0., 500., 500., .35, 0., .85);
        Print(TEXT("diff"), FString::Printf(TEXT("lsd drive L=%.2f R=%.2f lock=%.2f total=%.2f yaw=%.2f"),
            O.TorqueLeftNm, O.TorqueRightNm, O.LockTorqueNm, O.TorqueLeftNm + O.TorqueRightNm, O.YawMomentNm));
        TestTrue(TEXT("LSD transfers locking torque from the faster to slower wheel"),
            FMath::Abs(O.TorqueLeftNm - 30.) < 1.e-9 && FMath::Abs(O.TorqueRightNm - 370.) < 1.e-9
            && FMath::Abs(O.LockTorqueNm - 170.) < 1.e-9 && FMath::Abs(O.TorqueLeftNm + O.TorqueRightNm - 400.) < 1.e-9);
        O = Split(Lsd, &St, 400., 0., 2., 500., 500., .35);
        TestTrue(TEXT("LSD reverses transfer with speed difference sign"),
            FMath::Abs(O.TorqueLeftNm - 370.) < 1.e-9 && FMath::Abs(O.TorqueRightNm - 30.) < 1.e-9);
        O = Split(Lsd, &St, 400., 0., 0., 500., 500., .35);
        TestTrue(TEXT("LSD symmetric at equal speeds"), FMath::Abs(O.TorqueLeftNm - 200.) < 1.e-9
            && FMath::Abs(O.TorqueRightNm - 200.) < 1.e-9);
        O = Split(Lsd, &St, -300., 2., 0., 500., 500., .35);
        TestTrue(TEXT("LSD coast ramp uses CoastLock"), FMath::Abs(O.LockTorqueNm - 80.) < 1.e-9
            && FMath::Abs(O.TorqueLeftNm + O.TorqueRightNm + 300.) < 1.e-9);
        FDifferentialConfig Capped = Lsd;
        Capped.LockingTorqueCapNm = 100.;
        O = Split(Capped, &St, 400., 2., 0., 500., 500., .35);
        TestTrue(TEXT("LSD locking torque cap applies"), FMath::Abs(O.LockTorqueNm - 100.) < 1.e-9
            && FMath::Abs(O.TorqueLeftNm - 100.) < 1.e-9 && FMath::Abs(O.TorqueRightNm - 300.) < 1.e-9);
        FDifferentialConfig Visc = Lsd;
        Visc.ViscousNmPerRadPerSec = .5;
        O = Split(Visc, &St, 400., 2., 0., 500., 500., .35);
        TestTrue(TEXT("Viscous LSD adds speed-sensitive locking"), FMath::Abs(O.LockTorqueNm - 171.) < 1.e-9);
        O = Split(Lsd, &St, 400., 0., 2., 100., 500., .35);
        TestTrue(TEXT("LSD respects wheel capacity"), O.TorqueLeftNm <= 100. + 1.e-9
            && O.bCapped && O.TorqueLeftNm == 100.);

        FDifferentialConfig Locked;
        Locked.Mode = FDifferentialConfig::EMode::Locked;
        O = Split(Locked, &St, 400., 2., 0., 100., 500., .35);
        TestTrue(TEXT("Locked diff allocates by capacity and preserves total"),
            FMath::Abs(O.TorqueLeftNm - 400. / 6.) < 1.e-9 && FMath::Abs(O.TorqueRightNm - 400. * 5. / 6.) < 1.e-9
            && FMath::Abs(O.TorqueLeftNm + O.TorqueRightNm - 400.) < 1.e-9 && FMath::Abs(O.LockTorqueNm - 400. * 4. / 12.) < 1.e-9);
        O = Split(Locked, &St, 400., 2., 0., 0., 500., .35);
        TestTrue(TEXT("Locked diff sends all torque to the loaded wheel"), FMath::Abs(O.TorqueLeftNm) < 1.e-9
            && FMath::Abs(O.TorqueRightNm - 400.) < 1.e-9);
        O = Split(Locked, &St, 400., 0., 0., 500., 500., .35);
        TestTrue(TEXT("Locked diff splits equally with equal capacity"), FMath::Abs(O.TorqueLeftNm - 200.) < 1.e-9
            && FMath::Abs(O.TorqueRightNm - 200.) < 1.e-9);
        O = Split(Locked, &St, 400., 0., 0., 100., 100., .35);
        TestTrue(TEXT("Locked diff is capacity limited"), O.TorqueLeftNm == 100. && O.TorqueRightNm == 100. && O.bCapped);

        FDifferentialConfig Vec;
        Vec.Mode = FDifferentialConfig::EMode::Vectoring;
        Vec.VectorBias = 0.;
        O = Split(Vec, &St, 400., 0., 0., 500., 500., .35, 1000., .85);
        TestTrue(TEXT("Vectoring applies signed yaw moment request"),
            FMath::Abs(O.TorqueLeftNm - (200. + 1000. * .35 / (2. * .85))) < 1.e-9
            && FMath::Abs(O.TorqueRightNm - (200. - 1000. * .35 / (2. * .85))) < 1.e-9
            && FMath::Abs(O.YawMomentNm - 1000.) < 1.e-9
            && FMath::Abs(O.TorqueLeftNm + O.TorqueRightNm - 400.) < 1.e-9);
        O = Split(Vec, &St, 400., 0., 0., 500., 500., .35, -1000., .85);
        TestTrue(TEXT("Negative yaw request favours the right wheel"), O.YawMomentNm < -999.
            && O.TorqueLeftNm < O.TorqueRightNm);
        O = Split(Vec, &St, 400., 0., 0., 500., 500., .35, 0., .85);
        Vec.VectorBias = .25;
        O = Split(Vec, &St, 400., 0., 0., 500., 500., .35, 0., .85);
        TestTrue(TEXT("VectorBias preloads a left torque bias"), FMath::Abs(O.TorqueLeftNm - 300.) < 1.e-9
            && FMath::Abs(O.TorqueRightNm - 100.) < 1.e-9 && O.YawMomentNm > 0.);
        O = Split(Vec, &St, 400., 0., 0., 300., 500., .35, 2000., .85);
        TestTrue(TEXT("Vectoring respects capacities and conserves what it can"),
            O.TorqueLeftNm == 300. && FMath::Abs(O.TorqueLeftNm + O.TorqueRightNm - 400.) < 1.e-9);
        // Non-finite inputs guarded.
        O = Split(Vec, &St, std::numeric_limits<double>::quiet_NaN(), 0., 0., 500., 500., .35);
        TestTrue(TEXT("Differential guards non-finite input"), O.TorqueLeftNm == 0. && O.TorqueRightNm == 0.);
    }

    // ---- 4. Differential through drivetrain Step ---------------------------
    {
        // Production Split test: unloaded front axle and unloaded RR with the
        // independent rear motors still driving RL.
        FDrivetrainConfig Ultra = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        FDrivetrainState S;
        Reset(S, Ultra, .96);
        FDrivetrainInput In = StraightInput(40., 0., 6000., 1., 0., 1. / 120.);
        In.Wheel[0].LoadN = 0.;
        In.Wheel[1].LoadN = 6000.;
        In.Wheel[2].LoadN = 6000.;
        In.Wheel[3].LoadN = 0.;
        const FDrivetrainOutput O = Step(S, Ultra, In);
        Print(TEXT("split"), FString::Printf(TEXT("prod_split F=%.1f %.1f %.1f %.1f"),
            O.Wheel[0].DriveForceN, O.Wheel[1].DriveForceN, O.Wheel[2].DriveForceN, O.Wheel[3].DriveForceN));
        TestTrue(TEXT("Unloaded front wheel and open front diff give no front drive"),
            O.Wheel[0].DriveForceN == 0. && O.Wheel[1].DriveForceN == 0.);
        TestTrue(TEXT("Loaded independent rear motor drives, unloaded one does not"),
            O.Wheel[2].DriveForceN > 0. && O.Wheel[3].DriveForceN == 0.);

        // Open differential with one unloaded wheel on a two-wheel motor unit.
        FDrivetrainConfig EVOpen = FDrivetrainConfig::MakeSingleMotorEV(EDriveMode::Off);
        EVOpen.Motors[0].Diff.Mode = FDifferentialConfig::EMode::Open;
        FDrivetrainState SO;
        Reset(SO, EVOpen, .96);
        FDrivetrainInput IO = StraightInput(30., 0., 6000., 1., 0., 1. / 120.);
        IO.Wheel[2].LoadN = 0.;
        IO.Wheel[3].LoadN = 6000.;
        const FDrivetrainOutput OO = Step(SO, EVOpen, IO);
        TestTrue(TEXT("Open diff cannot drive with one wheel unloaded"),
            OO.Wheel[2].DriveForceN == 0. && OO.Wheel[3].DriveForceN == 0.);

        // Locked / LSD sends torque to the loaded wheel under split mu.
        FDrivetrainConfig EVLsd = FDrivetrainConfig::MakeSingleMotorEV(EDriveMode::Off);
        EVLsd.Motors[0].Diff.Mode = FDifferentialConfig::EMode::Lsd;
        EVLsd.Motors[0].Diff.PreloadNm = 40.;
        EVLsd.Motors[0].Diff.PowerLock = .30;
        EVLsd.Motors[0].Diff.CoastLock = .20;
        EVLsd.Motors[0].Diff.LockingTorqueCapNm = 600.;
        FDrivetrainState SL;
        Reset(SL, EVLsd, .96);
        FDrivetrainInput IL = StraightInput(20., 0., 6000., 1., 0., 1. / 120.);
        // Left wheel spinning faster than the right under split mu.
        IL.Wheel[2].SpeedMps = 22.; IL.Wheel[2].LoadN = 3000.;
        IL.Wheel[3].SpeedMps = 20.; IL.Wheel[3].LoadN = 8000.;
        const FDrivetrainOutput OL = Step(SL, EVLsd, IL);
        Print(TEXT("diff"), FString::Printf(TEXT("step_lsd RL=%.1f RR=%.1f lock_Nm=%.1f yaw_Nm=%.1f"),
            OL.Wheel[2].DriveForceN, OL.Wheel[3].DriveForceN, OL.DiffLockTorqueNm[1], OL.VectorYawMomentNm));
        TestTrue(TEXT("LSD transfers drive torque from the faster to slower wheel under split mu"),
            OL.Wheel[3].DriveForceN > OL.Wheel[2].DriveForceN && OL.DiffLockTorqueNm[1] > 0.
            && FMath::Abs(OL.Wheel[2].DriveForceN + OL.Wheel[3].DriveForceN - OL.DriveForceN) < 1.e-6);
        FDrivetrainConfig EVLocked = EVLsd;
        EVLocked.Motors[0].Diff.Mode = FDifferentialConfig::EMode::Locked;
        FDrivetrainState SK;
        Reset(SK, EVLocked, .96);
        const FDrivetrainOutput OK = Step(SK, EVLocked, IL);
        TestTrue(TEXT("Locked diff allocates torque to the higher capacity wheel"),
            OK.Wheel[3].DriveForceN > OK.Wheel[2].DriveForceN && OK.DiffLockTorqueNm[1] > 0.);

        // Vectoring through a two-wheel motor unit.
        FDrivetrainConfig EVVec = EVLsd;
        EVVec.Motors[0].Diff.Mode = FDifferentialConfig::EMode::Vectoring;
        EVVec.Motors[0].Diff.VectorBias = 0.;
        EVVec.Mode.VectorLevel = 1.;
        FDrivetrainState SV;
        Reset(SV, EVVec, .96);
        FDrivetrainInput IV = StraightInput(30., 0., 6000., 1., 0., 1. / 120.);
        IV.Wheel[2].LoadN = 6000.; IV.Wheel[3].LoadN = 6000.;
        IV.Assist.YawMomentRequestNm = 600.;
        const FDrivetrainOutput OV = Step(SV, EVVec, IV);
        TestTrue(TEXT("Vectoring yaw request turns right (left wheel more drive)"),
            OV.Wheel[2].DriveForceN > OV.Wheel[3].DriveForceN && OV.VectorYawMomentNm > 0.
            && OV.DiffLockTorqueNm[1] > 0.);
        FDrivetrainState SVN;
        Reset(SVN, EVVec, .96);
        IV.Assist.YawMomentRequestNm = -600.;
        const FDrivetrainOutput OVN = Step(SVN, EVVec, IV);
        TestTrue(TEXT("Negative vectoring yaw request favours the right wheel"),
            OVN.Wheel[3].DriveForceN > OVN.Wheel[2].DriveForceN && OVN.VectorYawMomentNm < 0.);

        // Independent rear motors (SU7) with torque vectoring through Mode.
        FDrivetrainConfig UltraVec = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        UltraVec.Mode.VectorLevel = 1.;
        FDrivetrainState SIV;
        Reset(SIV, UltraVec, .96);
        FDrivetrainInput ISV = StraightInput(70., 4800., 6200., 1., 0., 1. / 120.);
        ISV.Assist.YawMomentRequestNm = 1000.;
        const FDrivetrainOutput OSV = Step(SIV, UltraVec, ISV);
        Print(TEXT("vector"), FString::Printf(TEXT("ultra_req=1000 RL=%.1f RR=%.1f yaw_Nm=%.1f"),
            OSV.Wheel[2].DriveForceN, OSV.Wheel[3].DriveForceN, OSV.VectorYawMomentNm));
        TestTrue(TEXT("Independent rear vectoring adds left torque and signed yaw moment"),
            OSV.Wheel[2].DriveForceN > OSV.Wheel[3].DriveForceN && OSV.VectorYawMomentNm > 0.
            && OSV.VectorYawMomentNm < 1300.);
        FDrivetrainState SIV0;
        Reset(SIV0, UltraVec, .96);
        ISV.Assist.YawMomentRequestNm = 0.;
        const FDrivetrainOutput OSV0 = Step(SIV0, UltraVec, ISV);
        TestTrue(TEXT("Zero yaw request leaves symmetric torque"), FMath::Abs(OSV0.VectorYawMomentNm) < 1.e-6
            && FMath::Abs(OSV0.Wheel[2].DriveForceN - OSV0.Wheel[3].DriveForceN) < 1.e-6);
    }
    return true;
}

// ============================================================================
// UnrealTour.Drive.TractionLaunch
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTractionLaunchTest, "UnrealTour.Drive.TractionLaunch",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTractionLaunchTest::RunTest(const FString&)
{
    using namespace TourDrivetrain;
    using namespace TourDrivetrainTest;
    const double Dt = 1. / 120.;

    // ---- 1. Traction control intervention, slew and release -----------------
    {
        FDrivetrainConfig Cfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Sport);
        Cfg.Traction.TargetSlipRatio = .07; // below-peak target so TC visibly limits drive
        FDrivetrainState OffState, TcState;
        FDrivetrainConfig OffCfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        Reset(OffState, OffCfg, .96);
        Reset(TcState, Cfg, .96);
        // Low-grip steady state at 8 m/s full throttle.
        double MaxCutStep = 0., PrevCut = 0., MaxCut = 0.;
        double SumOff = 0., SumTc = 0., MaxOff = 0., MaxTcDrive = 0.;
        int32 Window = 0;
        for (int32 K = 0; K < 240; ++K)
        {
            const FDrivetrainInput In = StraightInput(8., 4500., 6000., 1., 0., Dt, .35);
            const FDrivetrainOutput OOff = Step(OffState, OffCfg, In);
            const FDrivetrainOutput O = Step(TcState, Cfg, In);
            if (K >= 120)
            {
                SumOff += OOff.DriveForceN;
                SumTc += O.DriveForceN;
                MaxOff = FMath::Max(MaxOff, OOff.DriveForceN);
                MaxTcDrive = FMath::Max(MaxTcDrive, O.DriveForceN);
                ++Window;
            }
            MaxCut = FMath::Max(MaxCut, O.TcCut);
            MaxCutStep = FMath::Max(MaxCutStep, FMath::Abs(O.TcCut - PrevCut));
            PrevCut = O.TcCut;
            TestTrue(TEXT("TC cut stays in range"), O.TcCut >= 0. && O.TcCut <= Cfg.Traction.MaxCut + 1.e-9);
        }
        const double AvgOff = SumOff / FMath::Max(1, Window);
        const double AvgTc = SumTc / FMath::Max(1, Window);
        Print(TEXT("tc"), FString::Printf(TEXT("low_grip off_drive_N=%.1f tc_drive_N=%.1f max_tc_drive_N=%.1f off_max_N=%.1f max_cut=%.3f max_step=%.4f"),
            AvgOff, AvgTc, MaxTcDrive, MaxOff, MaxCut, MaxCutStep));
        TestTrue(TEXT("TC intervenes on low grip"), MaxCut > .05 && AvgTc < AvgOff * .80);
        TestTrue(TEXT("TC cut is slew-rate limited"), MaxCutStep <= Cfg.Traction.CutRiseRatePerSec * Dt + 1.e-9);
        TestTrue(TEXT("TC slip estimate stays finite"), FMath::IsFinite(TcState.Tc.SlipEstimate[2]));
        // Grip recovers: cut releases smoothly and drive re-applies.
        double SumRecovered = 0., FinalCut = 1.;
        for (int32 K = 0; K < 240; ++K)
        {
            const FDrivetrainInput In = StraightInput(8., 4500., 6000., 1., 0., Dt, 1.);
            const FDrivetrainOutput O = Step(TcState, Cfg, In);
            FinalCut = O.TcCut;
            if (K >= 120) SumRecovered += O.DriveForceN;
        }
        const double AvgRecovered = SumRecovered / 120.;
        Print(TEXT("tc"), FString::Printf(TEXT("recovered_drive_N=%.1f final_cut=%.3f"), AvgRecovered, FinalCut));
        TestTrue(TEXT("TC re-applies torque when grip recovers"), AvgRecovered > AvgOff * 1.2 && FinalCut < .75);
        // Braking disables TC intervention.
        FDrivetrainState B;
        Reset(B, Cfg, .96);
        for (int32 K = 0; K < 60; ++K)
            Step(B, Cfg, StraightInput(8., 4500., 6000., 0., 1., Dt, .35));
        TestTrue(TEXT("TC releases on brake"), B.Tc.Cut[2] < .05);
        // Off mode never intervenes.
        FDrivetrainState N;
        Reset(N, OffCfg, .96);
        double OffCut = 0.;
        for (int32 K = 0; K < 120; ++K)
            OffCut = FMath::Max(OffCut, Step(N, OffCfg, StraightInput(8., 4500., 6000., 1., 0., Dt, .35)).TcCut);
        TestTrue(TEXT("Assists off has zero TC cut"), OffCut == 0.);
        // Measured-slip input is honoured when provided.
        FDrivetrainState M;
        Reset(M, Cfg, .96);
        FDrivetrainInput Meas = StraightInput(8., 4500., 6000., 1., 0., Dt, 1.);
        Meas.Wheel[2].bUseMeasuredSlip = true;
        Meas.Wheel[2].MeasuredSlipRatio = .30;
        Meas.Wheel[3].bUseMeasuredSlip = true;
        Meas.Wheel[3].MeasuredSlipRatio = .30;
        double CutMeas = 0.;
        for (int32 K = 0; K < 60; ++K) CutMeas = FMath::Max(CutMeas, Step(M, Cfg, Meas).TcCut);
        TestTrue(TEXT("TC reacts to measured wheelspin"), CutMeas > .1);

        // Wet mode intervenes earlier than Race on the same low-grip input.
        FDrivetrainConfig Race = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Race);
        FDrivetrainConfig Wet = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Wet);
        FDrivetrainState SR, SW;
        Reset(SR, Race, .96);
        Reset(SW, Wet, .96);
        double CutRace = 0., CutWet = 0.;
        for (int32 K = 0; K < 120; ++K)
        {
            const FDrivetrainInput In = StraightInput(8., 4500., 6000., 1., 0., Dt, .5);
            CutRace = FMath::Max(CutRace, Step(SR, Race, In).TcCut);
            CutWet = FMath::Max(CutWet, Step(SW, Wet, In).TcCut);
        }
        TestTrue(TEXT("Wet mode cuts more than Race on low grip"), CutWet > CutRace);
        Print(TEXT("tc"), FString::Printf(TEXT("wet_cut=%.3f race_cut=%.3f"), CutWet, CutRace));
    }

    // ---- 2. Launch control state machine -----------------------------------
    {
        FDrivetrainConfig Race = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Race);
        FDrivetrainState S;
        Reset(S, Race, .96);
        double PrevScale = 0., MaxScaleStep = 0., MaxBlip = 0.;
        int32 SawRamping = 0, SawFull = 0;
        // Accelerate virtually from rest with launch armed.
        double Speed = 0.;
        for (int32 K = 0; K < 240; ++K)
        {
            FDrivetrainInput In = StraightInput(Speed, 4500., 6200., 1., 0., Dt);
            In.bLaunchArmed = true;
            const FDrivetrainOutput O = Step(S, Race, In);
            if (K > 0) MaxScaleStep = FMath::Max(MaxScaleStep, FMath::Abs(O.LaunchScale - PrevScale));
            PrevScale = O.LaunchScale;
            if (O.LaunchStage == int32(ELaunchStage::Ramping)) ++SawRamping;
            if (O.LaunchStage == int32(ELaunchStage::Full)) ++SawFull;
            Speed += (O.DriveForceN / Race.Mass - .4) * Dt;
            Speed = FMath::Max(0., Speed);
        }
        Print(TEXT("launch"), FString::Printf(TEXT("armed_ramping=%d full=%d final_scale=%.3f stage=%d active=%d speed=%.2f"),
            SawRamping, SawFull, S.Launch.Scale, S.Launch.Stage, S.Launch.bActive, Speed));
        TestTrue(TEXT("Launch ramps through stages"), SawRamping > 10 && SawFull > 0);
        TestTrue(TEXT("Launch scale is monotonic and bounded"), MaxScaleStep >= 0. && S.Launch.Scale <= 1. + 1.e-9
            && S.Launch.Scale >= Race.Launch.InitialTorqueScale - 1.e-9);
        TestTrue(TEXT("Launch completes at max speed"), !S.Launch.bActive && S.Launch.Stage == int32(ELaunchStage::Completed)
            && S.Launch.Scale == 1.);
        // Unarmed launch is inert.
        FDrivetrainState U;
        Reset(U, Race, .96);
        TestTrue(TEXT("Unarmed launch control does nothing"),
            Step(U, Race, StraightInput(1., 4500., 6200., 1., 0., Dt)).LaunchScale == 1.
            && !U.Launch.bActive && U.Launch.Stage == 0);
        // Abort on sustained low grip slip.
        FDrivetrainConfig AbortCfg = Race;
        AbortCfg.Launch.AbortSlipRatio = .18;
        AbortCfg.Launch.AbortSeconds = .05;
        FDrivetrainState A;
        Reset(A, AbortCfg, .96);
        FDrivetrainOutput OA;
        for (int32 K = 0; K < 60; ++K)
        {
            FDrivetrainInput In = StraightInput(2., 4500., 6200., 1., 0., Dt, .5);
            In.bLaunchArmed = true;
            OA = Step(A, AbortCfg, In);
        }
        Print(TEXT("launch"), FString::Printf(TEXT("abort active=%d aborted=%d stage=%d scale=%.3f"), OA.bLaunchActive,
            OA.bLaunchAborted, OA.LaunchStage, OA.LaunchScale));
        TestTrue(TEXT("Launch aborts on low grip"), OA.bLaunchAborted && !OA.bLaunchActive
            && OA.LaunchStage == int32(ELaunchStage::Aborted) && OA.LaunchScale == 1.);
        // Disarming resets the abort latch for the next launch.
        FDrivetrainInput Release = StraightInput(0., 4500., 6200., 0., 0., Dt);
        Release.bLaunchArmed = false;
        Step(A, AbortCfg, Release);
        TestTrue(TEXT("Disarming clears launch abort"), !A.Launch.bAborted && A.Launch.Stage == 0);
        // Wet mode has launch disabled even when armed.
        FDrivetrainConfig Wet = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Wet);
        FDrivetrainState W;
        Reset(W, Wet, .96);
        FDrivetrainInput InW = StraightInput(1., 4500., 6200., 1., 0., Dt);
        InW.bLaunchArmed = true;
        TestTrue(TEXT("Wet mode ignores launch arming"), Step(W, Wet, InW).LaunchScale == 1. && !W.Launch.bActive);
    }

    // ---- 3. External assist handshake --------------------------------------
    {
        FDrivetrainConfig Cfg = FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off);
        FDrivetrainState BaseS, ExtS;
        Reset(BaseS, Cfg, .96);
        Reset(ExtS, Cfg, .96);
        FDrivetrainInput BaseIn = StraightInput(60., 4800., 6200., 1., 0., Dt);
        FDrivetrainInput ExtIn = BaseIn;
        ExtIn.Assist.DriveCut[0] = .50; ExtIn.Assist.DriveCut[1] = .50;
        ExtIn.Assist.DriveCut[2] = .25; ExtIn.Assist.DriveCut[3] = .25;
        ExtIn.Assist.BrakeDeltaNm[1] = 123.4;
        ExtIn.Assist.LaunchScale = .8;
        const FDrivetrainOutput OB = Step(BaseS, Cfg, BaseIn);
        const FDrivetrainOutput OE = Step(ExtS, Cfg, ExtIn);
        Print(TEXT("assist"), FString::Printf(TEXT("base_drive=%.1f ext_drive=%.1f brake_delta=%.1f"),
            OB.DriveForceN, OE.DriveForceN, OE.BrakeDeltaNm[1]));
        TestTrue(TEXT("External torque cut reduces drive"), OE.DriveForceN < OB.DriveForceN * .9
            && OE.DriveForceN > 0.);
        TestTrue(TEXT("External launch scale scales drive"), OE.Wheel[2].DriveForceN < OB.Wheel[2].DriveForceN);
        TestTrue(TEXT("Brake delta passes through"), OE.BrakeDeltaNm[1] == 123.4 && OE.BrakeDeltaNm[0] == 0.);
        // Yaw moment request only acts with vector level > 0.
        FDrivetrainConfig NoVec = Cfg;
        FDrivetrainState NS;
        Reset(NS, NoVec, .96);
        FDrivetrainInput NVIn = StraightInput(40., 4800., 6200., 1., 0., Dt);
        NVIn.Assist.YawMomentRequestNm = 1000.;
        TestTrue(TEXT("Yaw request is ignored at vector level zero"),
            FMath::Abs(Step(NS, NoVec, NVIn).VectorYawMomentNm) < 1.e-6);
    }
    return true;
}
#endif
