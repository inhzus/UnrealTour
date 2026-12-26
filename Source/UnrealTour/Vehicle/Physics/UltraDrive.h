#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourBrakes.h"
#include "TourAssists.h"
#include "TourBrakeController.h"
#include "TourBrakeAero.h"
#include "TourBrakeDrivetrain.h"
#include "TourBrakeGrip.h"
#include "TourBrakeSurface.h"

// Production Ultra envelope, SI unless suffixed. Evidence and priors in Docs/UltraRuntime.md.
// Pure calculations. No dependency on route, driver, game mode or test options.
namespace TourUltra
{
    enum class EVehicleKind : uint8
    {
        UltraEV = 0,  // Xiaomi SU7 Ultra dual-motor EV (default calibrations)
        GT3RWD = 1,   // Lamborghini Huracan GT3: mid-engine NA V10, 6-speed sequential, RWD
    };

    struct FSpec
    {
        static constexpr double Mass=2435., Radius=.350; // curb + driver, effective rolling radius
        static constexpr double Gravity=9.81, AirDensity=1.225, CdA=.72, DownArea=.48, Crr=.013;
        static constexpr double GearEfficiency=.97, InverterMotorEfficiency=.928, RegenEfficiency=.80;
        static constexpr double RatedW=600000., PeakW=1330000., AuxW=2000.;
        static constexpr double BurstJ=(PeakW-RatedW)*15., UsableJ=90.*3600000.;
        static constexpr double PeakRegenW=400000., PeakRegenG=.6;
        static constexpr double DryMu=1.22, GrassMu=.50;
        static constexpr double PeakSlip=.10;
        // Combined-slip lateral shape (normalized by peak angle).
        static constexpr double PeakAngle=.125; // rad, 7.16 degrees
        static constexpr double SlideGrip=.82;  // post-peak sliding fraction
        static constexpr double SlideWidth=.8;
        // Empirical high-speed output envelope, calibrated on 100-200 km/h.
        // See Docs/UltraCalibration.md for normalization, uncertainty and holdouts.
        static constexpr double PowerFalloff=.20;
        // Rotational inertia of one wheel + tire + brake rotor assembly [Estimated: 1.2 kg*m^2].
        static constexpr double WheelInertiaKgM2=1.2;
    };

    // [Real/Tuned] Continuous brake-priority throttle attenuation ramp (RFC-AI-2.0 Phase 2A):
    // BrakePriorityStart (0.04) matches TourBrakeController::FControllerConfig::GT3Race().Pedal.AnalogDeadzone
    // so tiny trail-brake release noise never triggers binary throttle cutoffs;
    // BrakePriorityFull (0.12) enforces strict zero positive drive torque under real braking.
    inline constexpr double BrakePriorityStart=.04;        // dimensionless brake pedal fraction
    inline constexpr double BrakePriorityFull=.12;         // dimensionless brake pedal fraction
    // [Estimated] GT3 downshift dog-ring engagement negative clutch torque ceiling:
    // caps flywheel inertia back-drag torque relative to steady engine braking FrictionTorqueNm
    // (symmetric to the positive upshift cap) with a 40 N*m low-RPM floor.
    inline constexpr double DownshiftClutchCapFactor=1.15; // dimensionless multiplier on FrictionTorqueNm
    inline constexpr double DownshiftClutchMinNm=40.;      // N*m, minimum negative clutch damping floor
    // [Real/Estimated] Half-shaft/mount torsional unloading time constant when the clutch opens
    // at downshift auto-blip initiation (symmetric to upshift ShiftCutDrivelineTauS = 0.020 s).
    inline constexpr double ShiftBlipUnloadTauS=.020;      // s, downshift clutch-open unload tau
    // [Estimated] Post-downshift negative back-torque limiter persistence window:
    // covers the 62 ms dog-ring engagement ramp plus a residual crank-sync tail so
    // ShiftEngageTimer expiry never drops the cap abruptly while EngineRpm < ShaftRpm
    // (eliminates the High Loop 3->2 7.6 g/s post-engagement torque cliff).
    inline constexpr double DownshiftSyncDurationS=.180;   // s, post-downshift negative back-torque sync window
    // [Real/Estimated] Bosch MS6.4-style post-downshift driveline anti-shunt ramp:
    // caps positive drive-torque re-application and power-on blip unload rate to
    // <= 36.0 m/s^3 (~3.67 g/s, margin below the 5.0 g/s RFC G3 gate) across a 280 ms
    // post-downshift window (enough for full 2nd-gear torque ~0.88 g at 3.67 g/s).
    inline constexpr double DownshiftTorqueRampDurationS=.280; // s, post-downshift positive torque slew window
    inline constexpr double DownshiftMaxAccelRateMps3=36.0;    // m/s^3 (~3.67 g/s), max post-downshift driveline jerk
    // [Tuned] Corner-braking vs corner-exit auto-downshift guards (RFC-AI-2.0 G3):
    // - AutoDownLatGBrakeBypass (0.16 = BrakePriorityFull + AnalogDeadzone margin) permits
    //   active corner-entry / trail braking (> 16% pedal, strictly zero throttle authority)
    //   to downshift cleanly without stranding the car in 5th-6th gear, while high-lat-G
    //   coasting and final brake-release tails (<= 0.16) stay inhibited unless lugging
    //   (< 3500 rpm); 250 rpm hysteresis prevents threshold hunting under pedal modulation.
    // - AutoDownFirstGearRpm (3500 rpm, ~52 km/h in 2nd) reserves the short 2.85 1st gear
    //   for launch and slow hairpins rather than mid-corner 65 km/h sweepers (e.g. Loop).
    // - AutoDownThrottleInhibit (0.35) blocks abrupt full-throttle corner-exit kickdowns
    //   unless genuinely lugging below AutoDownPowerLugRpm (2800 rpm, below the V10 3000 rpm knee).
    inline constexpr double AutoDownLatGBrakeBypass=.16;   // dimensionless active corner-braking bypass threshold
    inline constexpr double AutoDownHysteresisRpm=250.;    // rpm, high-lat-G downshift threshold hysteresis
    inline constexpr double AutoDownFirstGearRpm=3500.;    // rpm, 2->1 downshift ceiling reserving 1st for launch/hairpins
    inline constexpr double AutoDownThrottleInhibit=.35;   // dimensionless throttle fraction inhibiting exit kickdown
    inline constexpr double AutoDownPowerLugRpm=2800.;     // rpm, power-on severe lugging recovery downshift floor
    // [Tuned] Standstill speed below which coasting resets RelaxKappa directly to steady KappaTarget.
    inline constexpr double CoastRelaxResetSpeedMps=1.0;   // m/s, standstill coast relaxation reset ceiling
    // [Tuned] Progressive throttle pedal curve coefficients: Demand(p) = p * (Linear + Quadratic * p).
    inline constexpr double PedalProgressLinear=.4;        // dimensionless, linear term of progressive throttle curve
    inline constexpr double PedalProgressQuadratic=.6;     // dimensionless, quadratic term of progressive throttle curve
    // [Estimated] Bosch MS6.4 GT3 idle-air control valve (IACV) friction feedforward taper band above IdleRpm
    // during standing-start hold: cancels proportional-only idle droop (~57 rpm) so 0% throttle holds exact IdleRpm (1450 rpm)
    // without interfering with high-RPM blip overrun deceleration.
    inline constexpr double StartHoldIdleFeedForwardBandRpm=250.; // rpm, IACV feedforward taper width above IdleRpm
    // [Tuned] Xiaomi SU7 Ultra standing-start stationary pre-charge virtual motor RPM & display curve
    // (RFC-StandingStart-FiveRedLights): zero wheel torque & zero traction power while bStartHold==true,
    // driving audible 800V inverter/rotor whine (0..12000 rpm) and instrument cluster rev bar (950..6800 rpm).
    inline constexpr double EvStartHoldMaxVirtualRpm=12000.;   // rpm, stationary pre-charge virtual motor RPM ceiling
    inline constexpr double EvStartHoldSpoolTauS=.140;         // s, first-order virtual pre-charge spool time constant
    inline constexpr double EvStartHoldDisplayIdleRpm=950.;    // rpm, EV instrument cluster idle RPM baseline during hold
    inline constexpr double EvStartHoldDisplayPeakRpm=6800.;   // rpm, EV full-throttle stationary pre-charge display RPM (< 8200 redline)

    // [Real] P1 Motorsport authenticity defaults for Huracan GT3 EVO2:
    // FIA GT3 race cars have no road-car Emergency Brake Assist (EBA), no road-car
    // stability control (ESC default 0.0; user override still supported via Settings/CLI),
    // and mechanical RWD Drexler LSD only (no electric torque vectoring).
    inline constexpr bool Gt3BrakeAssistEnabled = false;          // bool, EBA disabled on Huracan GT3
    inline constexpr double Gt3DefaultEscLevel = 0.0;             // dimensionless, authentic FIA GT3 default ESC level
    inline constexpr double Gt3DefaultVectorLevel = 0.0;          // dimensionless, RWD GT3 has no EV torque vectoring

    // Inline POD engine full-load torque curve (zero heap allocation inside 960 Hz Chaos callback).
    struct FRpmTorquePoint
    {
        double Rpm = 0.;
        double TorqueNm = 0.;
    };

    struct FEngineTorqueCurve
    {
        static constexpr int32 MaxPoints = 16;
        FRpmTorquePoint Points[MaxPoints] = {};
        int32 Count = 0;

        double Evaluate(double Rpm) const
        {
            if (Count <= 0) return 0.;
            if (Rpm <= Points[0].Rpm) return Points[0].TorqueNm;
            if (Rpm >= Points[Count - 1].Rpm) return Points[Count - 1].TorqueNm;
            for (int32 K = 0; K < Count - 1; ++K)
            {
                if (Rpm <= Points[K + 1].Rpm)
                {
                    const double Alpha = (Rpm - Points[K].Rpm) / FMath::Max(1., Points[K + 1].Rpm - Points[K].Rpm);
                    return FMath::Lerp(Points[K].TorqueNm, Points[K + 1].TorqueNm, Alpha);
                }
            }
            return Points[Count - 1].TorqueNm;
        }

        static FEngineTorqueCurve HuracanGt3V10()
        {
            FEngineTorqueCurve C;
            static constexpr FRpmTorquePoint V10[13] = {
                {1000., 330.}, {2000., 385.}, {3000., 445.}, {4000., 502.},
                {5000., 542.}, {5750., 554.}, {6500., 544.}, {7000., 539.},
                {7500., 536.}, {7800., 520.}, {8000., 504.}, {8250., 480.},
                {8700., 418.}
            };
            C.Count = 13;
            for (int32 I = 0; I < C.Count; ++I) C.Points[I] = V10[I];
            return C;
        }

        static FEngineTorqueCurve ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::Porsche992Gt3R:
                // Wave 1 physics-2 override slot: replace with 4.2L NA Flat-6 torque curve (9,250 RPM redline).
                return HuracanGt3V10();
            case ETourVehicleId::HuracanGt3:
            default:
                return HuracanGt3V10();
            }
        }
    };

    // Per-vehicle sequential gearbox & ECU shift calibration (Wave 1 physics-2 override slot).
    struct FShiftTuning
    {
        double ShiftCutDurationS = .036;
        double ShiftEngageDurationS = .062;
        double ShiftBlipDurationS = .080;
        double AutoUpMinRpm = 5600.;
        double AutoDownBaseRpm = 4300.;
        double AutoDownLugRpm = 3500.;
        double AutoDownBrakeRpm = 5250.;
        double LaunchPreloadRpm = 4800.;
        double LsdLockCapNm = 650.;

        static FShiftTuning HuracanGt3() { return FShiftTuning{}; }

        static FShiftTuning ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::Porsche992Gt3R:
                // Wave 1 physics-2 override slot: calibrate shift windows & RPM thresholds for 9,250 RPM Flat-6.
                return HuracanGt3();
            case ETourVehicleId::HuracanGt3:
            default:
                return HuracanGt3();
            }
        }
    };

    // Per-vehicle chassis, engine, gearbox and aero parameters. Defaults are
    // the calibrated SU7 Ultra production values, so existing SU7 callers stay
    // bit-identical; ApplyProfile() switches the state to a GT3 profile.
    struct FVehicleProfile
    {
        EVehicleKind Kind = EVehicleKind::UltraEV;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        ETourVehicleClass VehicleClass = ETourVehicleClass::EvTrack;
        ETourDrivetrainLayout DrivetrainLayout = ETourDrivetrainLayout::AwdEv;
        double MassKg = FSpec::Mass;
        double WheelRadiusM = FSpec::Radius;
        double RearWheelRadiusM = 0.; // <= 0 uses WheelRadiusM (supports staggered F/R tire radii)
        double WheelbaseM = 3.0;
        double CgFromFrontAxleM = 1.55;
        double CgHeightM = 0.42; // m, static chassis CG height above road
        double TrackM = 1.70;
        double FrontAxleM = 1.55, RearAxleM = 1.45; // CG-relative axle offsets
        double HalfTrackM = 0.85;
        double StaticFrontShare = 0.48333333333333334; // RearAxle / Wheelbase
        int32 NumForwardGears = 6;
        // GT3 engine / sequential gearbox (ignored by the UltraEV path).
        // Estimated Silverstone restricted V10 tune. Intake flow limits high-rpm
        // torque, giving peak power at 7800 rpm. See Step10 for provenance.
        double IdleRpm = 1450., RedlineRpm = 8600., UpshiftRpm = 8400., DownshiftRpm = 4500.;
        double PeakTorqueNm = 554., TorquePeakRpm = 5750.;
        double PeakPowerW = 424743., PowerPeakRpm = 7800.;
        double GearRatios[6] = {2.85, 1.95, 1.48, 1.20, 1.00, 0.86};
        double FinalDrive = 4.37;
        double DrivetrainEfficiency = 0.92;
        double ShiftTimeS = 0.050;
        double EngineBrakeNm = 62.;
        double BaseCdA = 0.95, BaseClA = 2.40, FrontAeroBalance = 0.39;
        // Step 4/7 GT3 realistic engine/clutch/Drexler mechanical LSD parameters.
        // [Source] Lamborghini Huracan GT3 EVO2 Drexler 1.5-way clutch-pack LSD:
        // 90 Nm static preload, 45% power ramp for RWD exit traction, 60% coast
        // ramp for mid-engine trail-braking / lift-off stability.
        double EngineInertiaKgM2 = 0.22;
        double ClutchMaxTorqueNm = 950.;
        double ReverseRatio = 2.90;
        double LsdPreloadNm = 90.;
        double LsdPowerLock = 0.45;
        double LsdCoastLock = 0.60;
        FEngineTorqueCurve EngineTorqueCurve;
        FShiftTuning ShiftTuning;

        // Orthogonal class & capability predicates (preferred over hardcoded identity checks).
        bool IsGt3Class() const { return VehicleClass == ETourVehicleClass::Gt3 || Kind == EVehicleKind::GT3RWD; }
        bool bGT3() const { return IsGt3Class(); }
        bool HasSequentialGearbox() const { return IsGt3Class(); }
        bool HasTorqueVectoring() const { return DrivetrainLayout == ETourDrivetrainLayout::AwdEv && !IsGt3Class(); }
        bool HasRegenBraking() const { return DrivetrainLayout == ETourDrivetrainLayout::AwdEv && !IsGt3Class(); }
        bool IsRwd() const { return IsGt3Class() || DrivetrainLayout != ETourDrivetrainLayout::AwdEv; }
        double WheelRadiusForCorner(int32 Wheel) const { return (Wheel >= 2 && RearWheelRadiusM > 0.01) ? RearWheelRadiusM : WheelRadiusM; }
        double AxleX(int32 Wheel) const { return Wheel < 2 ? FrontAxleM : -RearAxleM; }
        double AxleY(int32 Wheel) const { return (Wheel % 2) ? HalfTrackM : -HalfTrackM; }
    };

    struct FMotor
    {
        double Ratio, MaxRpm, StallNm, PeakW;
        double Rpm(double TreadMps) const;
        double TorqueNm(double Rpm) const;
    };
    inline constexpr FMotor FrontMotor{7.5,21000.,500.,288000.};
    inline constexpr FMotor RearMotor{9.5,27200.,635.,425000.}; // each of two rear drives

    struct FBattery
    {
        double Soc=.96, BoostJ=FSpec::BurstJ;
        double AvailableW(double Dt) const;
        void Advance(double DCWatts,double Dt);
    };

    struct FContact
    {
        double LoadN=0., SpeedMps=0., SlipAngleRad=0.;
        bool Asphalt=false;
        double GripScale=1.;
        double MeanGripN=-1.; // Time-weighted capacity across supported and unsupported samples.
        // Suspension telemetry at this contact (N and m).
        double TravelM=0., VcompMps=0., SpringN=0., DamperN=0., ArbN=0., BumpStopN=0.;
        // Stage 2 surface/camber overrides. SurfaceKind<0 derives Dry/ Grass
        // from Asphalt so existing call sites keep the calibrated behaviour.
        int32 SurfaceKind=-1;
        double Wetness=0.;
        double CamberRad=0.;
        // Step 2/3 mixed-surface fractions (trailing; defaults preserve the
        // single-surface and compat paths).
        double KerbFraction=0., GrassFraction=0., OffTrackFraction=0.;
    };

    struct FWheel
    {
        double GripN=0., LateralN=0., DriveN=0., BrakeN=0., RegenN=0., RollingN=0.;
        double SlipRatio=0., TreadMps=0.;
        // Combined-slip telemetry: longitudinal force fraction, normalized
        // lateral slip demand and total friction utilization.
        double Qx=0., Qy=0., CombinedG=0.;
        double Fx=0.;
        // Stage 2 tire state telemetry.
        double TempC=85., CarcassC=85., Wear=0., Grain=0.;
        double MuScale=1., RelaxAlphaRad=0., RelaxKappa=0., SlipAngleEffRad=0., AlignTorqueNm=0.;
        // Step 13 Pacejka MF6.2 pneumatic trail, load-dependent alpha_peak & 3-zone thermal telemetry.
        double TireTempInnerC=85., TireTempMidC=85., TireTempOuterC=85.;
        double TireFlashTempC=85., TireGasRimC=70., TirePressureKPa=TourTireMF62::Constants::Gt3NominalPressureKPa;
        double PneumaticTrailM=0., EffectiveAlphaPeakDeg=7.16;
        // Stage 5 brake telemetry.
        double DiscTempC=40., BrakeFade=1., AbsScale=1., HandbrakeNm=0.;
        bool bAbsActive=false;
        // Braking overhaul telemetry.
        double BrakePressureBar=0., BrakeFrictionTorqueNm=0., BrakeRegenTorqueNm=0., BrakeTotalTorqueNm=0.;
        double BrakeDiscSurfaceC=40., BrakePadC=40., BrakeCaliperC=40., BrakeFluidC=40.;
        double BrakePadFade=1., BrakeAbsDuty=0., BrakePadMu=0.;
        int32 BrakeAbsCycles=0;
        bool bBrakeLocked=false;
        // Step 3 wheel-rotational dynamics and per-wheel intervention telemetry.
        double WheelOmegaRad=0., WheelSlipMeasured=0., TireSlideScale=1.;
        double WheelDriveTorqueRequestNm=0., TcCutPerWheel=0., EbdScale=1.;
        double EscBrakeDeltaNm=0., DriveCutPerWheel=0., TvBrakeDeltaNm=0.;
        double AbsTargetSlip=.10, AbsSlip=0., EbdDeltaNm=0., SurfaceMuScale=1.;
        bool bWheelLocked=false, bWheelSpinning=false;
        double LongitudinalN() const { return Fx; }
    };

    struct FOutput
    {
        FWheel Wheel[4]; // FL FR RL RR, signed tire forces. Regen is included in BrakeN.
        double Rpm[3]={}, TorqueNm[3]={}; // front differential, RL, RR
        double DriveN=0., BrakeN=0., RegenN=0., RollingN=0., DragN=0., DownN=0.;
        // Active-mode transmitted longitudinal drive force satisfying
        // AppliedDriveN - BrakeN - RollingN == sum(Fx). Compat keeps DriveN.
        double AppliedDriveN=0.;
        double DCWatts=0., LimitW=0., DriveW=0., RegenW=0.;
        // Stage 3 drivetrain/assist state telemetry.
        int32 Gear=1, DiffMode=0;
        double ShiftCut=1., LaunchScale=1.;
        double BrakePressureFront=0., BrakePressureRear=0., BrakeRegenEnergyJ=0.;
        // Stage 6-9 active-overhaul telemetry.
        double AeroWheelDownN[4]={0.,0.,0.,0.};
        double AeroSideN=0., AeroYawMomentNm=0., AeroCopFromFrontM=1.8;
        double AssistTcCut=0., AssistDriveCut=0., AssistEscYawMomentNm=0.;
        double AssistLaunchScale=1.;
        double BrakeInput=0.;
        bool bAssistEscActive=false, bAssistTcActive=false, bAssistLaunchActive=false;
        double SteeringWheelTorqueNm=0., FfbNormalized=0.;
        // Braking overhaul aggregate telemetry.
        double BrakeEffectivePedal=0., BrakeEbdFrontShare=.668, RegenBlendScale=1.;
        double BrakePadFadeMin=1., BrakeDiscFadeMin=1., BrakeFluidFadeMin=1., BrakeFluidMaxC=40.;
        double AeroBrakeDeploy=0., AeroBrakeExtraDownN=0., AeroBrakeExtraDragN=0.;
        bool bBrakeAssistActive=false, bDigitalBrake=false, bBrakeWarning=false;
        bool bBrakeAbsActive=false, bBrakeLocked=false, bBrakePadFadeWarning=false, bBrakeFluidWarning=false;
        // Step 3 per-wheel assist/observability telemetry.
        double AssistTcCutWheel[4]={0.,0.,0.,0.};
        double AssistTargetSlip[4]={.10,.10,.10,.10};
        double AssistEscBrakeNm[4]={0.,0.,0.,0.};
        double AssistRegenScale=1.;
        double AssistVectorBias=0., AssistVectorYawMomentNm=0.;
        int32 AssistPreset=0, AssistMode=0, AssistLaunchStage=0, AbsMode=1;
        double EbdFrontLeftTrim=0., EbdRearLeftTrim=0.;
        double WheelLockedCount=0., WheelSpinningCount=0.;
        // Step 3 aggregate config/observability fields for the 91-column contract.
        double AssistTcLevel=0., AssistEscLevel=0., AssistVectorLevel=0., AssistLaunchLevel=0.;
        double AssistYawTargetRad=0., AssistYawErrorRad=0., AssistSideslipRad=0.;
        double EbdBaseShare=.668;
        int32 AssistTcEvents=0, AssistEscEvents=0, AssistLaunchRuns=0, AssistLaunchAborts=0;
        int32 AbsLevel=int32(TourBrakeController::EAbsMode::Default);
        bool bAssistLaunchAborted=false, bEbdEnabled=true;
        // Step 4 GT3 realistic engine/clutch/gearbox/LSD observability.
        double EngineRpm=0., ClutchEngagement=1., ShiftBlip=0., LsdLockTorqueNm=0.;
        bool bLimiterActive=false, bOverRevProtected=false;
        // P1/P2/P4 read-only HUD & audio telemetry contract fields.
        double AssistTc1Level=0., AssistTc2Level=0., AssistEtcsLevel=0.;
        bool bAssistTcIgnitionCutPulse=false;
        double AssistTcIntensity=0., BrakeAbsIntensity=0.;
        bool bTorqueVectoringSupported=false;
    };

    // Persistent per-vehicle tire state (relaxation, thermal, wear, mode).
    struct FVehicleState
    {
        TourTire::FTireState Tire[4];
        TourTire::FParams Params;
        TourTire::ECombinedMode Combined=TourTire::ECombinedMode::LateralPriority;
        bool bTransient=true;
        bool bThermal=true;
        bool bLongitudinalTransient=false;
        bool bBrakeV2=false;
        bool bAeroGT=false;
        bool bAssists=false;
        bool bSurfaceActive=false;
        bool bSteeringActive=false;
        bool bPhysicsCompat=true;
        double AeroRideHeightFrontM=.10, AeroRideHeightRearM=.10;
        double AeroPitchRad=0., AeroRollRad=0., AeroYawRad=0.;
        double AeroCoolantTempC=60., AeroDraft=0.;
        // Step 7: previous-substep axle longitudinal force for wishbone anti-dive/anti-squat.
        double LastAxleFxFrontN=0., LastAxleFxRearN=0.;
        TourAssists::FConfig AssistConfig;
        TourAssists::FState AssistState;
        double AssistYawRateRad=0., AssistSteerRad=0., AssistSideslipRad=0.;
        double AssistBrakeDeltaNm[4]={0.,0.,0.,0.};
        double CombinedLateralYield=.15; // active FrictionEllipse lateral yield strength
        double ActiveLateralGripScale=1.016; // GT tuning: offsets FrictionEllipse tan-normalisation loss
        // Optional staggered per-axle tire load reference (N); 0 = use Params.LoadRefN (SU7 default).
        double FrontLoadRefN=0., RearLoadRefN=0.;
        TourBrakes::FBrakeSpec BrakeSpec;
        TourBrakes::FBrakeState BrakeState;
        // Braking overhaul package (active default; disabled by ResetCompat).
        bool bBrakePackage=true;
        TourBrakeGrip::FCompoundSpec Compound;
        TourBrakeGrip::FLaunchEnvelopeSpec LaunchEnvelope;
        TourBrakeAero::FActiveAeroSpec AeroBrakeSpec;
        TourBrakeAero::FAeroBrakeState AeroBrakeState;
        TourBrakeController::FControllerConfig BrakeControllerConfig;
        TourBrakeController::FControllerState BrakeControllerState;
        TourBrakeDrivetrain::FRegenSpec RegenSpec;
        TourBrakeDrivetrain::FRegenState RegenState;
        TourBrakeSurface::FState BrakeSurfaceState;
        bool bBrakeSurfaceActive=true;
        FVehicleProfile Profile;
        // GT3 drivetrain state (ignored by the UltraEV path).
        int32 Gear=1;
        int32 PendingGear=1;
        int32 PendingShiftRequest=0; // -1 down, 0 none, +1 up (manual paddles; sets ManualShiftHoldTimer)
        int32 AdvisoryShiftRequest=0; // -1 down, 0 none, +1 up (AI/ECU advisory; does NOT set ManualShiftHoldTimer)
        double EngineRpm=1450.;
        double EngineThrottle=0.;
        double ClutchEngagement=0.;
        double ShiftTimer=0.;
        double ShiftCutTimer=0.;
        double ShiftBlipTimer=0.;
        double ShiftEngageTimer=0.;
        double DownshiftSyncTimer=0.;
        double DownshiftTorqueRampTimer=0.;
        double ShiftCooldown=0.;
        double ManualShiftHoldTimer=0.;
        double BlipThrottle=0.;
        double LimiterPhase=0.;
        double EngineTorqueNm=0.;
        double LsdLockTorqueNm=0.;
        double LastAxleTorqueNm=0.;
        int32 ShiftEvents=0;
        bool bLimiterActive=false;
        bool bOverRevProtected=false;
        bool bManualShiftMode=false;
        // Step 2: active footprint/swept contact geometry (compat rollback uses
        // the original single midpoint ray).
        bool bContactFootprint=false;
        // Step 3: production wheel rotational state and richer assist inputs.
        // Active defaults enable it; ResetCompat disables it (exact rollback).
        bool bWheelDynamics=false;
        double WheelOmega[4]={0.,0.,0.,0.};
        double WheelSlipMeasured[4]={0.,0.,0.,0.};
        double WheelSlideScale[4]={1.,1.,1.,1.};
        bool WheelDynInitialized[4]={false,false,false,false};
        double WheelDriveTorqueRequestNm[4]={0.,0.,0.,0.};
        double WheelLockTime[4]={0.,0.,0.,0.};
        double WheelSpinTime[4]={0.,0.,0.,0.};
        bool WheelLocked[4]={false,false,false,false};
        bool WheelSpinning[4]={false,false,false,false};
        double AssistLateralAccelMps2=0., AssistYawAccelRadS2=0., AssistRollRad=0.;
        double AssistSteerRateRadS=0., AssistDownforceN=0.;
        double AssistLastYawRateRad=0., AssistLastSteerRad=0.;
        bool bAssistInputsInitialized=false;
        double AssistRegenScale=1.;
        // Step 12: 4-wheel unsprung corner mass (45 kg) + vertical tire spring
        // (220 kN/m) state persisted across 960 Hz substeps, plus ISO-8608 road
        // micro-roughness gate (disabled under -TourStraight / flat benchmarks).
        bool bUnsprungDynamics=false;
        bool bRoadRoughnessActive=false;
        double UnsprungZ[4]={0.,0.,0.,0.};
        double UnsprungVz[4]={0.,0.,0.,0.};
        double UnsprungTireLoadN[4]={0.,0.,0.,0.};
        bool UnsprungInitialized[4]={false,false,false,false};
        // Step 13: Huracan GT3 EVO2 Pirelli P Zero DHE Pacejka MF6.2 core tire,
        // over-peak pneumatic trail reversal, and 3-zone + flash + brake-to-rim thermal state.
        bool bUseTireMF62=false;
        TourTireMF62::FMF62Params TireMF62Front;
        TourTireMF62::FMF62Params TireMF62Rear;
        TourTireMF62::FThermal3ZoneParams Thermal3ZoneParams;
        TourTireMF62::FThermal3ZoneState Thermal3Zone[4];
        double LastSyncedTreadC[4]={78.,78.,78.,78.};
        // Standing-start 10 s grid hold state (RFC-StandingStart-FiveRedLights):
        // synchronized per substep from TourContact::FControls::bStartHold.
        bool bStartHold=false;
        double StartHoldVirtualRpm=0.;
        bool bStartHoldAnchorValid=false;
        FVector StartHoldAnchorM=FVector::ZeroVector;
        void Reset()
        {
            Params=TourTire::FParams();
            // Production-calibrated tire thermal profile: flat 75-110 C grip
            // window with slow heating/cooling preserves the straight-line
            // envelope. Module defaults remain the more aggressive profile
            // used by dedicated tire tests/benchmarks.
            Params.HeatFraction=.05;
            Params.CarcassHeatFraction=.03;
            Params.TreadHeatCapacityJPerK=30000.;
            Params.CarcassHeatCapacityJPerK=60000.;
            Params.CoolBaseWPerK=2.;
            Params.CoolSpeedWPerKPerMps=.28;
            Params.CarcassCoolWPerK=1.;
            Params.CarcassCoolSpeedWPerKPerMps=.05;
            Params.TreadCarcassWPerK=25.;
            Params.MaxTreadC=200.;
            Params.PressureGripSensitivity=0.;
            Params.ColdPressureKPa=250.;
            Params.PressureOptimalKPa=250.;
            Params.WearRatePerMJ=2.e-5;
            Params.GrainColdRatePerMJ=4.e-4;
            Params.GrainColdPowerW=100.;
            Params.GrainRecoveryPerS=2.e-3;
            Params.HeatCycleWear=0.;
            Params.HeatCycleGripLoss=0.;
            // Slightly shorter longitudinal relaxation keeps the calibrated
            // 0-100/400 m envelope while preserving throttle/brake lag feel.
            Params.RelaxLongM=.03;
            Params.RelaxLatM=.26;
            // Active overhaul defaults: friction-ellipse combined slip with
            // longitudinal relaxation, BrakeV2 ABS/fade, GT aero map, subtle
            // assists, surface classification/kerb/floor and steering physics.
            Combined=TourTire::ECombinedMode::FrictionEllipse;
            bTransient=true;
            bThermal=true;
            bLongitudinalTransient=true;
            bBrakeV2=true;
            bAeroGT=true;
            bAssists=true;
            bSurfaceActive=true;
            bSteeringActive=true;
            bPhysicsCompat=false;
            bContactFootprint=true;
            bWheelDynamics=true;
            bUnsprungDynamics=true;
            bRoadRoughnessActive=false;
            bUseTireMF62=false;
            TireMF62Front=TourTireMF62::FMF62Params::PirelliDheGT3Front();
            TireMF62Rear=TourTireMF62::FMF62Params::PirelliDheGT3Rear();
            Thermal3ZoneParams=TourTireMF62::FThermal3ZoneParams{};
            for (int32 I=0; I<4; ++I)
            {
                Thermal3Zone[I].Init(85.,70.,Thermal3ZoneParams);
                LastSyncedTreadC[I]=85.;
            }
            for (int32 I=0; I<4; ++I)
            {
                UnsprungZ[I]=0.; UnsprungVz[I]=0.; UnsprungTireLoadN[I]=0.;
                UnsprungInitialized[I]=false;
            }
            for (int32 I=0; I<4; ++I)
            {
                WheelOmega[I]=0.; WheelSlipMeasured[I]=0.; WheelSlideScale[I]=1.;
                WheelDynInitialized[I]=false; WheelDriveTorqueRequestNm[I]=0.;
                WheelLockTime[I]=0.; WheelSpinTime[I]=0.;
                WheelLocked[I]=false; WheelSpinning[I]=false;
            }
            AssistLateralAccelMps2=AssistYawAccelRadS2=AssistRollRad=0.;
            AssistSteerRateRadS=AssistDownforceN=0.;
            AssistLastYawRateRad=AssistLastSteerRad=0.;
            bAssistInputsInitialized=false;
            AssistRegenScale=1.;
            AeroRideHeightFrontM=AeroRideHeightRearM=.10;
            AeroPitchRad=AeroRollRad=AeroYawRad=0.;
            AeroCoolantTempC=60.;
            AeroDraft=0.;
            LastAxleFxFrontN=LastAxleFxRearN=0.;
            AssistConfig=TourAssists::FConfig::ProductionGT();
            AssistConfig.bUseWheelSlipSensor=true;
            AssistState.Reset();
            AssistYawRateRad=AssistSteerRad=AssistSideslipRad=0.;
            for (double& Delta : AssistBrakeDeltaNm) Delta=0.;
            CombinedLateralYield=.15;
            ActiveLateralGripScale=1.016;
            FrontLoadRefN=0.;
            RearLoadRefN=0.;
            for (auto& T : Tire) TourTire::InitState(T,Params);
            BrakeSpec=bBrakeV2 ? TourBrakes::FBrakeSpec() : TourBrakes::FBrakeSpec::ProductionCompat();
            if (bBrakeV2)
            {
                // Production-calibrated v2 brake thermal profile: a single
                // 300-0 calibration stop stays fade-free, while repeated
                // stops/stints still fade and recover.
                BrakeSpec.DiscHeatCapacityJPerK=15000.;
                BrakeSpec.FadeStartC=680.;
                BrakeSpec.FadeEndC=1000.;
                BrakeSpec.MinFade=.5;
                BrakeSpec.PressureReleaseTau=.03;
            }
            TourBrakes::ResetState(BrakeState,BrakeSpec);
            // Braking overhaul active defaults: GT3 race compound, hardware,
            // thermal nodes, active braking aero, controller, regen and launch
            // traction envelope. Compat rollback restores RoadPS4S below.
            Compound=TourBrakeGrip::FCompoundSpec::RaceSlickGT3();
            TourBrakeGrip::ApplyCompound(Compound,Params);
            Params.RelaxLatM=Compound.RelaxLatM;
            Params.RelaxLongM=Compound.RelaxLongM;
            LaunchEnvelope=TourBrakeGrip::FLaunchEnvelopeSpec::Default();
            bBrakePackage=true;
            AeroBrakeSpec=TourBrakeAero::FActiveAeroSpec::GT3Race();
            TourBrakeAero::ResetState(AeroBrakeState);
            BrakeControllerConfig=TourBrakeController::FControllerConfig::GT3Race();
            TourBrakeController::ResetState(BrakeControllerState,BrakeControllerConfig);
            RegenSpec=TourBrakeDrivetrain::FRegenSpec::Production();
            TourBrakeDrivetrain::ResetState(RegenState,RegenSpec);
            TourBrakeSurface::ResetState(BrakeSurfaceState);
            bBrakeSurfaceActive=true;
            Gear=1;
            PendingGear=1;
            PendingShiftRequest=0;
            AdvisoryShiftRequest=0;
            EngineRpm=Profile.IdleRpm;
            EngineThrottle=0.;
            ClutchEngagement=0.;
            ShiftTimer=0.;
            ShiftCutTimer=0.;
            ShiftBlipTimer=0.;
            ShiftEngageTimer=0.;
            DownshiftSyncTimer=0.;
            DownshiftTorqueRampTimer=0.;
            ShiftCooldown=0.;
            ManualShiftHoldTimer=0.;
            BlipThrottle=0.;
            LimiterPhase=0.;
            EngineTorqueNm=0.;
            LsdLockTorqueNm=0.;
            LastAxleTorqueNm=0.;
            ShiftEvents=0;
            bLimiterActive=false;
            bOverRevProtected=false;
            bManualShiftMode=false;
            bStartHold=false;
            StartHoldVirtualRpm=0.;
            bStartHoldAnchorValid=false;
            StartHoldAnchorM=FVector::ZeroVector;
            if (Profile.bGT3())
            {
                // Named Huracan GT3 EVO2 physical tire & brake hardware parameters:
                // [Real] Static wheel load = 1300 kg * 9.81 / 4 = 3188 N average; staggered
                // Pirelli P Zero DHE GT3 slicks (305/645-18 Front on 42% static 2678 N/wheel,
                // 325/705-18 Rear on 58% static 3698 N/wheel) keep front/rear load sensitivity
                // balanced at high speed instead of penalising the heavier rear axle.
                static constexpr double Gt3StaticWheelLoadRefN=3200.;    // N, average per-wheel reference load (planner)
                static constexpr double Gt3FrontLoadRefN=2915.;          // N, 305/645-18 front slick design load ref
                static constexpr double Gt3RearLoadRefN=3725.;           // N, 325/705-18 wider rear slick design load ref
                // [Real/Estimated] Pirelli P Zero DHE GT3 slick multi-lap stint thermal,
                // pressure & wear model: operating window 72-102 C (peak 85 C), overheat
                // falloff above 102 C down to 0.78 at 135 C; cold fill 155 kPa (~22.5 psi)
                // rising to optimal hot 186 kPa (~27.0 psi); thin tread 3,800 J/K, carcass
                // 14,500 J/K; progressive stint wear 0.0045 / MJ (~30-45 min sprint stint).
                static constexpr double Gt3SlickLoadSlope=.104;          // dimensionless race-slick mu loss per LoadRefN overload (matches PirelliDheGT3)
                static constexpr double Gt3TreadHeatCapacityJPerK=3800.; // J/K, race-slick outer tread thermal mass
                static constexpr double Gt3CarcassHeatCapacityJPerK=14500.; // J/K, race-slick carcass thermal mass
                static constexpr double Gt3HeatFraction=.060;            // dimensionless, race-slick tread slip-heat share (calibrated for DryMu 1.58 slip power so 72-102 C window holds)
                static constexpr double Gt3CoolSpeedWPerKPerMps=.16;     // W/(K*(m/s)), race-slick convective airflow cooling rate (holds 75-95 C window on Silverstone)
                static constexpr double Gt3OptimalTempC=85.;             // C, Pirelli DHE GT3 peak grip temp
                static constexpr double Gt3WindowLowC=72.;               // C, operating window lower bound
                static constexpr double Gt3WindowHighC=102.;             // C, operating window upper bound
                static constexpr double Gt3HotTempC=135.;                // C, severe overheat grip floor temp
                static constexpr double Gt3HotGrip=.78;                  // dimensionless, overheated grip fraction
                static constexpr double Gt3ColdPressureKPa=155.;         // kPa (~22.5 psi cold fill at 25 C -> 186.2 kPa at 85 C)
                static constexpr double Gt3PressureOptimalKPa=186.;      // kPa (~27.0 psi hot Pirelli GT3 target)
                static constexpr double Gt3PressureGripSensitivity=1.6;  // dimensionless quadratic pressure sensitivity
                static constexpr double Gt3WearRatePerMJ=.0045;          // wear fraction per MJ slip energy
                static constexpr double Gt3WarmGridTempC=78.;            // C, race-start tire-warmer grid temp
                static constexpr double Gt3WarmGridGasRimTempC=72.;      // [Estimated] C, formation-lap rim/cavity temperature at 78 C tire-warmer start (~181 kPa cold->hot)
                // [Real] FIA GT3 cast-iron brake hardware (carbon-ceramic/carbon-carbon banned by FIA GT3 regs):
                // 380 mm F / 355 mm R grey cast-iron rotors (density 7200 kg/m^3, cp 480 J/(kg*K),
                // pad mean radius 0.75*R = 142.5 / 133 mm), Pagid RSL29 / Brembo sintered race pad on iron
                // (mu_opt 0.50 F / 0.48 R, cold bite 0.90 below 150 C), Brembo GT3 6-piston F (30/34/38 mm
                // differential pistons -> 2749 mm^2, eq. 6x24 mm = 2714 mm^2) / 4-piston R (eq. 4x23 mm)
                // calipers, 112 bar dual-master peak line pressure, braided
                // race-line 35 ms build tau, and crisp GT3 pedal attack (18/s keyboard ~55 ms, 32/s analog)
                // + Bosch M5 Motorsport ABS (8/s re-apply, 40/s release) so 240+ km/h braking utilizes full
                // aero-assisted tire grip (~2.0-2.2 g initial bite).
                static constexpr double Gt3CastIronDensityKgM3=7200.;    // kg/m^3 (grey cast iron rotor)
                static constexpr double Gt3CastIronCpJPerKgK=480.;       // J/(kg*K) (grey cast iron specific heat)
                static constexpr double Gt3FrontDiscRadiusM=.190;        // m (380 mm front rotor outer radius)
                static constexpr double Gt3RearDiscRadiusM=.1775;        // m (355 mm rear rotor outer radius)
                static constexpr double Gt3FrontPadMeanRadiusM=.1425;    // m (0.75 * 190 mm front swept radius)
                static constexpr double Gt3RearPadMeanRadiusM=.133;      // m (0.75 * 177.5 mm rear swept radius)
                static constexpr double Gt3FrontPadMuOptimal=.50;        // dimensionless (Pagid RSL29 on cast iron)
                static constexpr double Gt3RearPadMuOptimal=.48;         // dimensionless (rear endurance/sprint pad)
                static constexpr double Gt3PadColdFraction=.90;          // dimensionless (sprint race pad cold bite)
                static constexpr double Gt3PadOptimalLowC=150.;          // C (race pad operating window lower bound)
                static constexpr double Gt3WarmGridBrakeTempC=110.;      // C (formation-lap warm cast-iron race brakes on grid)
                static constexpr double Gt3FrontPistonDiameterM=.0235;   // m (6-piston Brembo GT3 front, 2602 mm^2)
                static constexpr double Gt3RearPistonDiameterM=.0225;    // m (4-piston Brembo GT3 rear, 1590 mm^2)
                static constexpr double Gt3MasterMaxPressureBar=112.;    // bar (high-downforce braking at 250 km/h)
                static constexpr double Gt3BrakeAttackTauS=.030;         // s (braided steel race-line build tau, matches 30 ms release)
                static constexpr double Gt3BrakeReleaseTauS=.030;        // s (braided steel race-line release tau)
                static constexpr double Gt3KeyboardBrakeAttackPerS=22.;  // s^-1 (45 ms crisp GT3 keyboard brake stamp without road-car EBA)
                static constexpr double Gt3KeyboardBrakeReleasePerS=20.; // s^-1 (50 ms crisp trail-brake release)
                static constexpr double Gt3AnalogBrakeAttackPerS=32.;    // s^-1 (31 ms direct pedal response)
                static constexpr double Gt3AbsApplyRatePerS=12.5;        // s^-1 (Bosch M5 GT3 ABS hydraulic re-apply; yields ~2-4% threshold-vs-ABS trade-off & 95-108 m FIA GT3 band)
                static constexpr double Gt3AbsReleaseRatePerS=32.;       // s^-1 (Bosch M5 GT3 ABS bounded solenoid dump, avoids 50% initial bite hole)
                // [Real/Estimated] Bosch M5 Motorsport ABS slip regulation: regulates
                // longitudinal slip slightly below the 10% slick peak (~7.1% target,
                // ~92-94% peak capacity utilization) so threshold stops stay lockup-free
                // with crisp <=50 ms rise and preserve lateral turn-in headroom.
                static constexpr double Gt3AbsTargetSlip=.071;           // dimensionless (Bosch M5 GT3 regulated slip target)
                static constexpr double Gt3AbsLowSlip=.059;              // dimensionless (Bosch M5 GT3 release hysteresis floor)
                static constexpr double Gt3AbsHighSlip=.108;             // dimensionless (Bosch M5 GT3 high-slip dump onset)
                static constexpr double Gt3AbsFeedForwardGain=.90;       // dimensionless (motorsport ABS solenoid cycling headroom)
                // [Source/Rationale] GT3 race slicks exhibit sharper post-peak grip dropoff
                // (~24% drop past 7.16 deg peak vs 18% road/track tire) and stronger combined
                // longitudinal-lateral friction-ellipse coupling for trail-braking and RWD exit.
                static constexpr double Gt3SlickSlideGrip=.76;           // dimensionless sliding plateau fraction
                static constexpr double Gt3SlickSlideWidth=.65;          // dimensionless post-peak falloff width
                static constexpr double Gt3CombinedLateralYield=.55;     // dimensionless FrictionEllipse lateral yield

                Compound=TourBrakeGrip::FCompoundSpec::PirelliDheGT3();
                Compound.LoadRefN=Gt3StaticWheelLoadRefN;
                Compound.LoadSlope=Gt3SlickLoadSlope;
                FrontLoadRefN=Gt3FrontLoadRefN;
                RearLoadRefN=Gt3RearLoadRefN;
                TourBrakeGrip::ApplyCompound(Compound,Params);
                Params.RelaxLatM=Compound.RelaxLatM;
                Params.RelaxLongM=Compound.RelaxLongM;
                Params.SlideGrip=Gt3SlickSlideGrip;
                Params.SlideWidth=Gt3SlickSlideWidth;
                Params.TreadHeatCapacityJPerK=Gt3TreadHeatCapacityJPerK;
                Params.CarcassHeatCapacityJPerK=Gt3CarcassHeatCapacityJPerK;
                Params.HeatFraction=Gt3HeatFraction;
                Params.CoolSpeedWPerKPerMps=Gt3CoolSpeedWPerKPerMps;
                Params.OptimalTempC=Gt3OptimalTempC;
                Params.WindowLowC=Gt3WindowLowC;
                Params.WindowHighC=Gt3WindowHighC;
                Params.HotTempC=Gt3HotTempC;
                Params.HotGrip=Gt3HotGrip;
                Params.ColdPressureKPa=Gt3ColdPressureKPa;
                Params.PressureOptimalKPa=Gt3PressureOptimalKPa;
                Params.PressureGripSensitivity=Gt3PressureGripSensitivity;
                Params.WearRatePerMJ=Gt3WearRatePerMJ;
                for (auto& T : Tire) TourTire::InitState(T,Params,Gt3WarmGridTempC);
                // Step 13: Enable Pacejka MF6.2 + over-peak pneumatic trail reversal + 3-zone thermal for GT3.
                bUseTireMF62=true;
                TireMF62Front=TourTireMF62::FMF62Params::ForGt3Axle(Profile.VehicleId, true);
                TireMF62Rear=TourTireMF62::FMF62Params::ForGt3Axle(Profile.VehicleId, false);
                Thermal3ZoneParams=TourTireMF62::FThermal3ZoneParams{};
                for (int32 I=0; I<4; ++I)
                {
                    Thermal3Zone[I].Init(Gt3WarmGridTempC,Gt3WarmGridGasRimTempC,Thermal3ZoneParams);
                    Tire[I].TreadC=Thermal3Zone[I].MeanTreadC();
                    Tire[I].CarcassC=Thermal3Zone[I].CarcassC;
                    Tire[I].PressureKPa=Thermal3Zone[I].PressureKPa;
                    Tire[I].LastThermalScale=Thermal3Zone[I].EffectiveGripScale;
                    LastSyncedTreadC[I]=Tire[I].TreadC;
                }
                CombinedLateralYield=Gt3CombinedLateralYield;
                // GT3 uses pure unscaled Pirelli P Zero DHE DryMu without the
                // SU7 Ultra FrictionEllipse 1.016 lateral-only offset.
                ActiveLateralGripScale=1.;

                // Sequential GT3 drivetrain has no EV launch envelope or regeneration.
                LaunchEnvelope.bEnabled=false;
                BrakeControllerConfig.Hardware.Front.Disc.Material=TourBrakeHardware::EDiscMaterial::CastIron;
                BrakeControllerConfig.Hardware.Rear.Disc.Material=TourBrakeHardware::EDiscMaterial::CastIron;
                BrakeControllerConfig.Hardware.Front.Disc.DensityKgM3=Gt3CastIronDensityKgM3;
                BrakeControllerConfig.Hardware.Rear.Disc.DensityKgM3=Gt3CastIronDensityKgM3;
                BrakeControllerConfig.Hardware.Front.Disc.SpecificHeatJPerKgK=Gt3CastIronCpJPerKgK;
                BrakeControllerConfig.Hardware.Rear.Disc.SpecificHeatJPerKgK=Gt3CastIronCpJPerKgK;
                BrakeControllerConfig.Hardware.Front.Disc.OuterRadiusM=Gt3FrontDiscRadiusM;
                BrakeControllerConfig.Hardware.Rear.Disc.OuterRadiusM=Gt3RearDiscRadiusM;
                BrakeControllerConfig.Hardware.Front.Pad.MuOptimal=Gt3FrontPadMuOptimal;
                BrakeControllerConfig.Hardware.Rear.Pad.MuOptimal=Gt3RearPadMuOptimal;
                BrakeControllerConfig.Hardware.Front.Pad.ColdFraction=Gt3PadColdFraction;
                BrakeControllerConfig.Hardware.Rear.Pad.ColdFraction=Gt3PadColdFraction;
                BrakeControllerConfig.Hardware.Front.Pad.OptimalLowC=Gt3PadOptimalLowC;
                BrakeControllerConfig.Hardware.Rear.Pad.OptimalLowC=Gt3PadOptimalLowC;
                BrakeControllerConfig.Hardware.Front.Caliper.PadMeanRadiusM=Gt3FrontPadMeanRadiusM;
                BrakeControllerConfig.Hardware.Rear.Caliper.PadMeanRadiusM=Gt3RearPadMeanRadiusM;
                BrakeControllerConfig.Hardware.Front.Caliper.PistonDiameterM=Gt3FrontPistonDiameterM;
                BrakeControllerConfig.Hardware.Rear.Caliper.PistonDiameterM=Gt3RearPistonDiameterM;
                BrakeControllerConfig.Hardware.Front.WheelRadiusM=Profile.WheelRadiusM;
                BrakeControllerConfig.Hardware.Rear.WheelRadiusM=Profile.WheelRadiusM;
                BrakeControllerConfig.Hardware.Master.MaxLinePressureBar=Gt3MasterMaxPressureBar;
                BrakeControllerConfig.Hardware.Master.AttackTauS=Gt3BrakeAttackTauS;
                BrakeControllerConfig.Hardware.Master.ReleaseTauS=Gt3BrakeReleaseTauS;
                BrakeControllerConfig.Hardware.Master.bBrakeByWire=false;
                BrakeControllerConfig.Pedal.KeyboardAttackPerS=Gt3KeyboardBrakeAttackPerS;
                BrakeControllerConfig.Pedal.KeyboardReleasePerS=Gt3KeyboardBrakeReleasePerS;
                BrakeControllerConfig.Pedal.AnalogAttackPerS=Gt3AnalogBrakeAttackPerS;
                BrakeControllerConfig.Pedal.bBrakeAssist=Gt3BrakeAssistEnabled;
                BrakeControllerConfig.Abs.ApplyRatePerS=Gt3AbsApplyRatePerS;
                BrakeControllerConfig.Abs.ReleaseRatePerS=Gt3AbsReleaseRatePerS;
                BrakeControllerConfig.Abs.TargetSlip=Gt3AbsTargetSlip;
                BrakeControllerConfig.Abs.LowSlip=Gt3AbsLowSlip;
                BrakeControllerConfig.Abs.HighSlip=Gt3AbsHighSlip;
                BrakeControllerConfig.Abs.FeedForwardGain=Gt3AbsFeedForwardGain;
                BrakeControllerConfig.Abs.bUseWheelSlipSensor=true;
                BrakeControllerConfig.Abs.BaseTargetSlip=Gt3AbsTargetSlip;
                BrakeControllerConfig.Abs.BaseLowSlip=Gt3AbsLowSlip;
                BrakeControllerConfig.Abs.BaseHighSlip=Gt3AbsHighSlip;
                BrakeControllerConfig.Abs.BaseApplyRatePerS=Gt3AbsApplyRatePerS;
                BrakeControllerConfig.Abs.BaseReleaseRatePerS=Gt3AbsReleaseRatePerS;
                BrakeControllerConfig.Abs.BaseFeedbackGain=BrakeControllerConfig.Abs.FeedbackGain;
                BrakeControllerConfig.Abs.BaseLateralSlipPenalty=BrakeControllerConfig.Abs.LateralSlipPenalty;
                static constexpr double Gt3BrakeBaseFrontBias=.61;       // dimensionless (real FIA GT3 60-63% static front brake bias)
                BrakeControllerConfig.Ebd.BaseFrontShare=Gt3BrakeBaseFrontBias;
                BrakeControllerConfig.Ebd.MinFrontShare=.42;
                BrakeControllerConfig.Ebd.MaxFrontShare=.78;
                BrakeControllerConfig.Ebd.ReferenceShare=Profile.StaticFrontShare;
                BrakeControllerConfig.Regen.bEnabled=false;
                TourBrakeController::ResetState(BrakeControllerState,BrakeControllerConfig,Gt3WarmGridBrakeTempC);
                RegenSpec.PeakRegenW=0.;
                RegenSpec.PeakRegenG=0.;
                RegenSpec.FrontMotorPeakW=0.;
                RegenSpec.RearMotorPeakW=0.;
                RegenSpec.FrontMotorStallNm=0.;
                RegenSpec.RearMotorStallNm=0.;
                RegenSpec.MassKg=Profile.MassKg;
                RegenSpec.RadiusM=Profile.WheelRadiusM;
                TourBrakeDrivetrain::ResetState(RegenState,RegenSpec);
                AssistConfig=TourAssists::FConfig::ProductionGT();
                AssistConfig.WheelbaseM=Profile.WheelbaseM;
                AssistConfig.TrackM=Profile.TrackM;
                AssistConfig.TcTargetSlipRatio=.12;
                AssistConfig.TcMaxCut=TourAssists::Constants::IceTc2MaxCutAuthority;
                AssistConfig.bIceIgnitionCut=true;
                AssistConfig.Tc2Level=TourAssists::Constants::Gt3DefaultTc2Level;
                AssistConfig.TcIgnitionCutPeriodS=TourAssists::Constants::IceIgnitionCutPeriodS;
                AssistConfig.TcSlewUpPerS=TourAssists::Constants::IceTcSlewUpPerS;
                AssistConfig.TcSlewDownPerS=TourAssists::Constants::IceTcSlewDownPerS;
                AssistConfig.EscLevel=Gt3DefaultEscLevel;
                AssistConfig.VectorLevel=Gt3DefaultVectorLevel;
                AssistConfig.EscSideslipThresholdRad=.09;
                AssistConfig.EscMaxYawMomentNm=900.;
                AssistConfig.bUseWheelSlipSensor=true;
                AssistState.Reset();
            }
        }
        // Switch to a vehicle profile and rebuild all profile-dependent state.
        void ApplyProfile(const FVehicleProfile& In)
        {
            Profile=In;
            Reset();
        }
        // Rollback profile: calibrated pre-overhaul compatibility path (also
        // used by the stateless 6-argument Step overload and -TourPhysicsCompat).
        void ResetCompat()
        {
            Profile=FVehicleProfile();
            bBrakeV2=false;
            Reset();
            Combined=TourTire::ECombinedMode::LateralPriority;
            bLongitudinalTransient=false;
            bBrakeV2=false;
            bAeroGT=false;
            bAssists=false;
            bSurfaceActive=false;
            bSteeringActive=false;
            bPhysicsCompat=true;
            bContactFootprint=false;
            bWheelDynamics=false;
            bUnsprungDynamics=false;
            bRoadRoughnessActive=false;
            bUseTireMF62=false;
            for (int32 I=0; I<4; ++I)
            {
                UnsprungZ[I]=0.; UnsprungVz[I]=0.; UnsprungTireLoadN[I]=0.;
                UnsprungInitialized[I]=false;
            }
            for (int32 I=0; I<4; ++I)
            {
                WheelOmega[I]=0.; WheelSlipMeasured[I]=0.; WheelSlideScale[I]=1.;
                WheelDynInitialized[I]=false; WheelDriveTorqueRequestNm[I]=0.;
                WheelLockTime[I]=0.; WheelSpinTime[I]=0.;
                WheelLocked[I]=false; WheelSpinning[I]=false;
            }
            AssistLateralAccelMps2=AssistYawAccelRadS2=AssistRollRad=0.;
            AssistSteerRateRadS=AssistDownforceN=0.;
            AssistLastYawRateRad=AssistLastSteerRad=0.;
            bAssistInputsInitialized=false;
            AssistRegenScale=1.;
            AeroRideHeightFrontM=AeroRideHeightRearM=.10;
            AeroPitchRad=AeroRollRad=AeroYawRad=0.;
            AeroCoolantTempC=60.;
            AeroDraft=0.;
            LastAxleFxFrontN=LastAxleFxRearN=0.;
            AssistConfig=TourAssists::FConfig();
            AssistState.Reset();
            AssistYawRateRad=AssistSteerRad=AssistSideslipRad=0.;
            for (double& Delta : AssistBrakeDeltaNm) Delta=0.;
            CombinedLateralYield=0.;
            ActiveLateralGripScale=1.;
            BrakeSpec=TourBrakes::FBrakeSpec::ProductionCompat();
            TourBrakes::ResetState(BrakeState,BrakeSpec);
            // Restore the calibrated road compound and disable the overhaul
            // package so compat reproduces the pre-overhaul envelope.
            Compound=TourBrakeGrip::FCompoundSpec::RoadPS4S();
            TourBrakeGrip::ApplyCompound(Compound,Params);
            Params.RelaxLatM=.26;
            Params.RelaxLongM=.03;
            LaunchEnvelope=TourBrakeGrip::FLaunchEnvelopeSpec::Default();
            LaunchEnvelope.bEnabled=false;
            bBrakePackage=false;
            AeroBrakeSpec=TourBrakeAero::FActiveAeroSpec::Baseline();
            TourBrakeAero::ResetState(AeroBrakeState);
            BrakeControllerConfig=TourBrakeController::FControllerConfig::Compat();
            TourBrakeController::ResetState(BrakeControllerState,BrakeControllerConfig);
            RegenSpec=TourBrakeDrivetrain::FRegenSpec::Production();
            TourBrakeDrivetrain::ResetState(RegenState,RegenSpec);
            TourBrakeSurface::ResetState(BrakeSurfaceState);
            bBrakeSurfaceActive=false;
            bStartHold=false;
            StartHoldVirtualRpm=0.;
            bStartHoldAnchorValid=false;
            StartHoldAnchorM=FVector::ZeroVector;
        }
        FVehicleState() { Reset(); }
    };

    double Grip(double LoadN,bool Asphalt);
    double Drag(double SpeedMps);
    double Downforce(double SpeedMps);
    // Normalized combined-slip shape g(r): cubic rise to the peak at r=1,
    // then a smooth fall to the sliding plateau.
    double SlipShape(double R);
    // Remaining longitudinal capacity fraction after the lateral force at
    // normalized slip angle qy (friction ellipse with lateral priority).
    double LongitudinalLimit(double Qy);
    // Resolves the driver's net longitudinal force request against the given
    // lateral slip demand qy. Lateral force follows SlipShape and the
    // friction ellipse caps qx; default ABS/TCS preserves lateral grip.
    void CombinedForces(double GripN,double Qy,double FxRequest,
        double& Qx,double& Fx,double& Fy,double& G);
    // Straight-line upper bound for speed planning. Actual grip depends on each contact.
    double FullDriveN(double SpeedMps,double AvailableDCWatts);
    FOutput Step(const FContact (&Contacts)[4],double SpeedMps,double Pedal,double Brake,
                 FBattery& Pack,double Dt);
    FOutput Step(const FContact (&Contacts)[4],double SpeedMps,double Pedal,double Brake,
                 FBattery& Pack,FVehicleState* Vehicle,double Dt);
}
