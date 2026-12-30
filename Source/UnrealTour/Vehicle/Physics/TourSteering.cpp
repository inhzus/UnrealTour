#include "TourSteering.h"

namespace TourSteering
{
namespace
{
inline double FiniteOr(double V,double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V,double Lo,double Hi) { return FMath::Clamp(FiniteOr(V,Lo),Lo,Hi); }

// Physics 1.2 named SI / dimensionless constants for steering geometry,
// speed envelope, EPS, column ODE, input curves, motion feel, and countersteer.
namespace SteeringConstants
{
    inline constexpr double EpsilonTiny = 1.e-9;                  // dimensionless, [Tuned] zero-angle/taper guard
    inline constexpr double EpsilonSmall = 1.e-6;                 // dimensionless, [Tuned] division / threshold guard
    inline constexpr double EpsilonMicro = 1.e-12;                // N*m, [Tuned] zero rack-torque fast-exit guard
    inline constexpr double EpsilonMilli = 1.e-3;                 // dimensionless, [Tuned] parameter floor guard
    inline constexpr double EpsilonTenK = 1.e-4;                  // dimensionless, [Tuned] deadband / activity floor
    inline constexpr double EpsilonHundredK = 1.e-5;              // rad, [Tuned] active countersteer threshold

    // Ackermann & geometry fallbacks
    inline constexpr double MaxAckermannCenterRad = 1.2;          // rad (~68.8 deg), [Estimated] road-wheel center clamp
    inline constexpr double MinWheelbaseM = .5;                   // m, [Estimated] minimum wheelbase clamp
    inline constexpr double DefaultWheelbaseM = 3.;               // m, [Real] SU7 Ultra fallback wheelbase
    inline constexpr double MinTrackM = .5;                       // m, [Estimated] minimum track clamp
    inline constexpr double DefaultTrackM = 1.7;                  // m, [Real] SU7 Ultra fallback track
    inline constexpr double MinTurnRadiusM = .1;                  // m, [Estimated] inner-wheel turn radius floor
    inline constexpr double MinSteeringRatio = .5;                // rad/rad, [Estimated] minimum rack ratio floor
    inline constexpr double MinMaxSteerRad = .05;                 // rad, [Estimated] minimum center lock clamp
    inline constexpr double DefaultMaxSteerRad = .55;             // rad, [Estimated] default center lock fallback
    inline constexpr double DefaultLegacyMechTrailM = .017;       // m, [Real] SU7 legacy fallback mechanical trail
    inline constexpr double DefaultLegacyCasterTrailM = .02;      // m, [Estimated] legacy FeedbackFromTire caster trail

    // PhysicalSteerLimitDeg bounds
    inline constexpr double MinEnvelopeSpeedMps = 1.;             // m/s, [Tuned] speed floor for Ackermann kinematics
    inline constexpr double MinEnvelopeWheelbaseM = 1.;           // m, [Estimated] wheelbase floor
    inline constexpr double DefaultGt3WheelbaseM = 2.65;          // m, [Real] Huracan GT3 nominal wheelbase fallback
    inline constexpr double MinEnvelopeLatAccelMps2 = 2.;         // m/s^2, [Estimated] lateral acceleration floor
    inline constexpr double DefaultEnvelopeLatAccelMps2 = 20.;    // m/s^2, [Estimated] default max aero lateral accel
    inline constexpr double MinEnvelopePeakSlipDeg = 2.;          // deg, [Estimated] minimum peak slip floor
    inline constexpr double DefaultEnvelopePeakSlipDeg = 7.16;    // deg, [Real] default peak slip angle fallback
    inline constexpr double DefaultEnvelopeMaxLockDeg = 26.;      // deg, [Real] FIA GT3 front rack lock fallback
    inline constexpr double MaxEnvelopeLockDeg = 40.;             // deg, [Estimated] upper clamp on road-wheel lock
    inline constexpr double DefaultSlipReserveScale = 1.15;       // dimensionless, [Tuned] default peak slip reserve
    inline constexpr double MinSlipReserveScale = .5;             // dimensionless, [Tuned] min slip reserve clamp
    inline constexpr double MaxSlipReserveScale = 2.0;            // dimensionless, [Tuned] max slip reserve clamp
    inline constexpr double DefaultMinSlipFloorScale = .85;       // dimensionless, [Tuned] default slip floor multiplier
    inline constexpr double MinSlipFloorScaleClamp = .2;          // dimensionless, [Tuned] lower bound on slip floor

    // HighSpeedAuthorityScale bounds
    inline constexpr double MinTaperStartSpeedMps = 5.;           // m/s, [Tuned] minimum taper onset speed
    inline constexpr double DefaultTaperStartSpeedMps = 33.33;    // m/s (120 km/h), [Tuned] default taper onset
    inline constexpr double MinTaperSpanMps = 5.;                 // m/s, [Tuned] minimum taper transition width
    inline constexpr double DefaultTaperEndSpeedMps = 65.28;      // m/s (235 km/h), [Tuned] default taper plateau
    inline constexpr double MinHighSpeedAuthority = .35;          // dimensionless, [Tuned] lower bound on authority scale
    inline constexpr double DefaultCounterYawStartRadS = .12;     // rad/s, [Tuned] default yaw countersteer onset
    inline constexpr double DefaultCounterYawFullRadS = .35;      // rad/s, [Tuned] default yaw countersteer unlock
    inline constexpr double DefaultCounterSlipStartRad = .035;    // rad, [Tuned] default sideslip countersteer onset
    inline constexpr double DefaultCounterSlipFullRad = .105;     // rad, [Tuned] default sideslip countersteer unlock

    // Column ODE bounds
    inline constexpr double MinColumnInertiaKgM2 = 1.e-4;         // kg*m^2, [Estimated] column inertia floor
    inline constexpr double MinColumnMaxWheelRad = .1;            // rad, [Estimated] minimum wheel lock floor
    inline constexpr int32 MaxColumnSubsteps = 64;                // count, [Tuned] substep safety ceiling

    // Input curve & StepSteer bounds
    inline constexpr double MaxSteerDeadzone = .95;               // dimensionless, [Tuned] steer deadzone upper clamp
    inline constexpr double MaxPedalDeadzone = .9;                // dimensionless, [Tuned] pedal deadzone upper clamp
    inline constexpr double MinCurveExponent = .2;                // dimensionless, [Tuned] curve exponent floor
    inline constexpr double MaxCurveExponent = 4.;                // dimensionless, [Tuned] curve exponent ceiling
    inline constexpr double MinSteerRatePerS = .1;                // s^-1, [Tuned] minimum filter tracking rate
    inline constexpr double DefaultReturnRatePerS = 18.;          // s^-1, [Tuned] default return-to-center rate
    inline constexpr double DefaultReverseRatePerS = 22.;         // s^-1, [Tuned] default cross-zero reversal rate
    inline constexpr double DefaultDigitalRatePerS = 5.25;        // s^-1, [Tuned] default keyboard tap turn-in rate
    inline constexpr double DefaultWheelRatePerS = 16.;           // s^-1, [Tuned] default analog tracking rate

    // Countersteer assist internal guards [Tuned]
    inline constexpr double DefaultCounterSteerLimitRad = 0.45;   // rad
    inline constexpr double MaxBetaHalfPiFrac = 0.49;             // dimensionless
    inline constexpr double MinRearArmM = 0.25;                   // m
    inline constexpr double MinCounterKinematicsSpeedMps = 0.5;   // m/s
    inline constexpr double MaxRefUndersteerGradient = 0.05;      // s^2/m
    inline constexpr double MaxRefSteerTanRad = 0.7;              // rad
    inline constexpr double MaxIntoSpinDampCap = 0.90;            // dimensionless
    inline constexpr double MinAssistLockFrac = 0.1;              // dimensionless
    inline constexpr double MinAssistSlewRateRadS = 0.05;         // rad/s
}
}

FEpsParams FEpsParams::ForVehicle(ETourVehicleId VehicleId)
{
    FEpsParams P;
    for (const FGt3EpsProfile& Entry : Gt3EpsTable)
    {
        if (Entry.VehicleId == VehicleId)
        {
            P.AssistLowSpeed = Entry.AssistLowSpeed;
            P.AssistHighSpeed = Entry.AssistHighSpeed;
            P.MaxAssistTorqueNm = Entry.MaxAssistTorqueNm;
            P.FfbPeakTorqueNm = Entry.FfbPeakTorqueNm;
            return P;
        }
    }
    // Non-GT3 (Xiaomi SU7 Ultra EV / legacy fallback): 100% untouched default FEpsParams{}.
    return P;
}

FAnglePair Ackermann(double CenterAngleRad,const FSteerGeometry& G)
{
    using namespace SteeringConstants;
    FAnglePair Out;
    const double Center=Clamp(CenterAngleRad,-MaxAckermannCenterRad,MaxAckermannCenterRad);
    const double Wb=FMath::Max(MinWheelbaseM,FiniteOr(G.WheelbaseM,DefaultWheelbaseM));
    const double Track=FMath::Max(MinTrackM,FiniteOr(G.TrackM,DefaultTrackM));
    const double Ack=Clamp(G.AckermannFactor,0.,1.);
    if (FMath::Abs(Center)<EpsilonTiny) return Out;
    const double Sign=Center>=0. ? 1. : -1.;
    const double AbsC=FMath::Abs(Center);
    // Full Ackermann geometry from the turn centre on the rear axle line.
    const double Radius=Wb/FMath::Max(EpsilonSmall,FMath::Tan(AbsC));
    const double InnerFull=FMath::Atan2(Wb,FMath::Max(MinTurnRadiusM,Radius-Track*.5));
    const double OuterFull=FMath::Atan2(Wb,FMath::Max(MinTurnRadiusM,Radius+Track*.5));
    const double Inner=AbsC+Ack*(InnerFull-AbsC);
    const double Outer=AbsC+Ack*(OuterFull-AbsC);
    Out.InnerRad=Sign*Inner;
    Out.OuterRad=Sign*Outer;
    return Out;
}

double PhysicalSteerLimitDeg(double SpeedMps,double WheelbaseM,double MaxLockDeg,
    double PeakSlipAngleDeg,double MaxLatAccelMps2,const FSteerEnvelopeParams& Params)
{
    using namespace SteeringConstants;
    const double V=FMath::Max(MinEnvelopeSpeedMps,FMath::Abs(FiniteOr(SpeedMps,0.)));
    const double L=FMath::Max(MinEnvelopeWheelbaseM,FiniteOr(WheelbaseM,DefaultGt3WheelbaseM));
    const double Ay=FMath::Max(MinEnvelopeLatAccelMps2,FiniteOr(MaxLatAccelMps2,DefaultEnvelopeLatAccelMps2));
    const double PeakAlpha=FMath::Max(MinEnvelopePeakSlipDeg,FiniteOr(PeakSlipAngleDeg,DefaultEnvelopePeakSlipDeg));
    const double MaxLock=FMath::Clamp(FiniteOr(MaxLockDeg,DefaultEnvelopeMaxLockDeg),PeakAlpha,MaxEnvelopeLockDeg);
    const double Reserve=FMath::Clamp(FiniteOr(Params.SlipAngleReserveScale,DefaultSlipReserveScale),MinSlipReserveScale,MaxSlipReserveScale);
    const double FloorScale=FMath::Clamp(FiniteOr(Params.MinSlipFloorScale,DefaultMinSlipFloorScale),MinSlipFloorScaleClamp,Reserve);
    const double KinDeg=FMath::RadiansToDegrees(FMath::Atan(L*Ay/(V*V)));
    return FMath::Clamp(KinDeg+PeakAlpha*Reserve,PeakAlpha*FloorScale,MaxLock);
}

double HighSpeedAuthorityScale(double SpeedMps,double Demand,double YawRateRadS,double SideslipRad,
    const FHighSpeedSteerParams& Params)
{
    using namespace SteeringConstants;
    const double V=FMath::Abs(FiniteOr(SpeedMps,0.));
    const double StartV=FMath::Max(MinTaperStartSpeedMps,FiniteOr(Params.TaperStartSpeedMps,DefaultTaperStartSpeedMps));
    const double EndV=FMath::Max(StartV+MinTaperSpanMps,FiniteOr(Params.TaperEndSpeedMps,DefaultTaperEndSpeedMps));
    const double MinScale=Clamp(Params.HighSpeedAuthorityScale,MinHighSpeedAuthority,1.);
    const double Taper=FMath::SmoothStep(StartV,EndV,V);
    const double BaseScale=FMath::Lerp(1.,MinScale,Taper);
    if (BaseScale>=1.-EpsilonTiny) return 1.;
    const double Cmd=Clamp(Demand,-1.,1.);
    if (FMath::Abs(Cmd)<=EpsilonSmall) return BaseScale;
    const double Yaw=FiniteOr(YawRateRadS,0.);
    const double Slip=FiniteOr(SideslipRad,0.);
    const double YawStart=FMath::Max(EpsilonMilli,FiniteOr(Params.CountersteerYawStartRadS,DefaultCounterYawStartRadS));
    const double YawFull=FMath::Max(YawStart+EpsilonMilli,FiniteOr(Params.CountersteerYawFullRadS,DefaultCounterYawFullRadS));
    const double SlipStart=FMath::Max(EpsilonMilli,FiniteOr(Params.CountersteerSlipStartRad,DefaultCounterSlipStartRad));
    const double SlipFull=FMath::Max(SlipStart+EpsilonMilli,FiniteOr(Params.CountersteerSlipFullRad,DefaultCounterSlipFullRad));
    // UE frame (+X forward, +Y right, +Z yaw right):
    // Right oversteer has Yaw > 0 and Slip = atan2(V.Right, V.Fwd) < 0;
    // countersteering left (Cmd < 0) has Cmd*Yaw < 0 and Cmd*Slip > 0.
    const double YawCounter=(Cmd*Yaw<0.) ? FMath::SmoothStep(YawStart,YawFull,FMath::Abs(Yaw)) : 0.;
    const double SlipCounter=(Cmd*Slip>0.) ? FMath::SmoothStep(SlipStart,SlipFull,FMath::Abs(Slip)) : 0.;
    const double CounterBlend=FMath::Max(YawCounter,SlipCounter);
    return FMath::Lerp(BaseScale,1.,CounterBlend);
}

double SpeedScaledDemand(double Demand,double SpeedMps,double YawRateRadS,double SideslipRad,
    const FHighSpeedSteerParams& Params)
{
    const double Cmd=Clamp(Demand,-1.,1.);
    const double Scale=HighSpeedAuthorityScale(SpeedMps,Cmd,YawRateRadS,SideslipRad,Params);
    return Clamp(Cmd*Scale,-1.,1.);
}

double LiveGripSteerEnvelopeDeg(const FLiveSteerEnvelopeInput& In)
{
    using namespace SteeringConstants;
    using namespace LiveEnvelopeConstants;
    const double V = FMath::Max(MinEnvelopeSpeedMps, FMath::Abs(FiniteOr(In.SpeedMps, 0.0)));
    const double L = FMath::Max(MinEnvelopeWheelbaseM, FiniteOr(In.WheelbaseM, DefaultGt3WheelbaseM));
    const double PeakAlpha = FMath::Max(MinEnvelopePeakSlipDeg, FiniteOr(In.PeakSlipAngleDeg, DefaultEnvelopePeakSlipDeg));
    const double MaxLock = FMath::Clamp(FiniteOr(In.MaxLockDeg, DefaultEnvelopeMaxLockDeg), PeakAlpha, MaxEnvelopeLockDeg);
    const double Mu = FMath::Clamp(FiniteOr(In.EffectiveMu, DefaultDryEffectiveMu), MinEffectiveMu, MaxEffectiveMu);
    const double Mass = FMath::Max(MinMassKg, FiniteOr(In.MassKg, 1315.0));
    const double Rho = FMath::Max(0.2, FiniteOr(In.AirDensityKgM3, DefaultAirDensityKgM3));
    const double ClA = FMath::Max(0.0, FiniteOr(In.AeroClA, 0.0));
    const double G = FMath::Max(1.0, FiniteOr(In.GravityMps2, DefaultGravityMps2));

    const double DownforceAccelMps2 = (0.5 * Rho * ClA * V * V) / Mass;
    const double LiveAyMps2 = FMath::Clamp(Mu * (G + DownforceAccelMps2), MinLatAccelMps2, MaxLatAccelMps2);
    const double KinDeg = FMath::RadiansToDegrees(FMath::Atan(L * LiveAyMps2 / (V * V)));

    const double Cmd = Clamp(In.Demand, -1.0, 1.0);
    const double Yaw = FiniteOr(In.YawRateRadS, 0.0);
    const double Slip = FiniteOr(In.SideslipRad, 0.0);
    double CounterBlend = 0.0;
    if (FMath::Abs(Cmd) > EpsilonSmall)
    {
        const double YawCounter = (Cmd * Yaw < 0.0)
            ? FMath::SmoothStep(Defaults::CountersteerYawStartRadS, Defaults::CountersteerYawFullRadS, FMath::Abs(Yaw))
            : 0.0;
        const double SlipCounter = (Cmd * Slip > 0.0)
            ? FMath::SmoothStep(Defaults::CountersteerSlipStartRad, Defaults::CountersteerSlipFullRad, FMath::Abs(Slip))
            : 0.0;
        CounterBlend = FMath::Max(YawCounter, SlipCounter);
    }

    // Scale peak slip reserve gently with live grip ratio so wet/loose surfaces do not
    // command excessive dry-slick slip angles while preserving full countersteer lock.
    const double GripRatio = FMath::Clamp(Mu / DefaultDryEffectiveMu, 0.45, 1.10);
    const double Hydro = Clamp(In.HydroplaneFactor, 0.0, 1.0);
    const double HydroReserveScale = (Hydro > EpsilonTiny)
        ? FMath::Lerp(1.0, HydroplaneSteadyReserveFloor, Hydro)
        : 1.0;
    const double HydroFloorScale = (Hydro > EpsilonTiny)
        ? FMath::Lerp(1.0, HydroplaneFloorScaleMin, Hydro)
        : 1.0;
    const double BaseReserve = SteadyReserveScale * FMath::Lerp(1.0 - WetReserveGain, 1.0, FMath::Clamp(GripRatio, 0.0, 1.0)) * HydroReserveScale;
    const double Reserve = FMath::Lerp(BaseReserve, CountersteerReserveScale, CounterBlend);
    const double FloorDeg = PeakAlpha * DefaultMinSlipFloorScale * FMath::Lerp(0.85, 1.0, FMath::Clamp(GripRatio, 0.0, 1.0)) * HydroFloorScale;
    return FMath::Clamp(KinDeg + PeakAlpha * Reserve, FloorDeg, MaxLock);
}

FLiveSteerEnvelopeInput BuildGt3LiveSteerEnvelopeInput(
    double SpeedMps,
    double WheelbaseM,
    double MaxLockDeg,
    double FallbackPeakSlipAngleDeg,
    double LiveFrontAlphaPeakDeg,
    double LiveFrontMuY,
    double LiveFrontHydroplaneFactor,
    double FallbackGripScale,
    double FallbackFrontWetness,
    double MassKg,
    double AirDensityKgM3,
    double BaseAeroClA,
    double AeroTrimClAScale,
    double AeroDraftFactor,
    double DraftFrontDownforceLoss,
    double DamageDownforceScale,
    double Demand,
    double YawRateRadS,
    double SideslipRad)
{
    using namespace LiveEnvelopeConstants;
    FLiveSteerEnvelopeInput EnvIn;
    EnvIn.SpeedMps = FMath::Max(0.0, FiniteOr(SpeedMps, 0.0));
    EnvIn.WheelbaseM = WheelbaseM;
    EnvIn.MaxLockDeg = MaxLockDeg;

    const bool bValidLiveAlpha = FMath::IsFinite(LiveFrontAlphaPeakDeg)
        && LiveFrontAlphaPeakDeg >= LiveAlphaPeakValidMinDeg
        && LiveFrontAlphaPeakDeg <= LiveAlphaPeakValidMaxDeg;
    EnvIn.PeakSlipAngleDeg = bValidLiveAlpha ? LiveFrontAlphaPeakDeg : FallbackPeakSlipAngleDeg;

    const double Hydro = Clamp(LiveFrontHydroplaneFactor, 0.0, 1.0);
    EnvIn.HydroplaneFactor = Hydro;

    const bool bValidLiveMu = FMath::IsFinite(LiveFrontMuY) && LiveFrontMuY >= LiveFrontMuValidMin;
    if (bValidLiveMu)
    {
        EnvIn.EffectiveMu = FMath::Clamp(LiveFrontMuY, MinEffectiveMu, MaxEffectiveMu);
    }
    else
    {
        const double LiveSurfMuScale = FMath::Clamp(FiniteOr(FallbackGripScale, 1.0), 0.35, 1.15);
        const double WetMuScale = 1.0 - 0.32 * Clamp(FallbackFrontWetness, 0.0, 1.0);
        EnvIn.EffectiveMu = FMath::Clamp(DefaultDryEffectiveMu * LiveSurfMuScale * WetMuScale,
            MinEffectiveMu, MaxEffectiveMu);
    }

    EnvIn.MassKg = MassKg;
    EnvIn.AirDensityKgM3 = (FMath::IsFinite(AirDensityKgM3) && AirDensityKgM3 > 0.2)
        ? AirDensityKgM3
        : DefaultAirDensityKgM3;

    const double TrimScale = (FMath::IsFinite(AeroTrimClAScale) && AeroTrimClAScale > 0.1) ? AeroTrimClAScale : 1.0;
    const double Draft = Clamp(AeroDraftFactor, 0.0, 1.0);
    const double DraftLoss = FMath::Clamp(FiniteOr(DraftFrontDownforceLoss, 0.0), 0.0, 0.50);
    const double DraftScale = (Draft > 0.0) ? FMath::Clamp(1.0 - DraftLoss * Draft, 0.40, 1.0) : 1.0;
    const double DmgScale = (FMath::IsFinite(DamageDownforceScale) && DamageDownforceScale > 0.1)
        ? FMath::Clamp(DamageDownforceScale, 0.20, 1.0) : 1.0;
    EnvIn.AeroClA = FMath::Max(0.0, FiniteOr(BaseAeroClA, 0.0)) * TrimScale * DraftScale * DmgScale;

    EnvIn.Demand = Demand;
    EnvIn.YawRateRadS = YawRateRadS;
    EnvIn.SideslipRad = SideslipRad;
    return EnvIn;
}

void ApplyHighSpeedRateDamping(FInputFilter& InOutFilter, double SpeedMps,
    double Demand, double YawRateRadS, double SideslipRad)
{
    using namespace SteeringConstants;
    using namespace LiveEnvelopeConstants;
    const double V = FMath::Abs(FiniteOr(SpeedMps, 0.0));
    const double Taper = FMath::SmoothStep(RateDampStartSpeedMps, RateDampEndSpeedMps, V);
    if (Taper <= EpsilonTiny) return;

    const double Cmd = Clamp(Demand, -1.0, 1.0);
    const double Yaw = FiniteOr(YawRateRadS, 0.0);
    const double Slip = FiniteOr(SideslipRad, 0.0);
    double CounterBlend = 0.0;
    if (FMath::Abs(Cmd) > EpsilonSmall)
    {
        const double YawCounter = (Cmd * Yaw < 0.0)
            ? FMath::SmoothStep(Defaults::CountersteerYawStartRadS, Defaults::CountersteerYawFullRadS, FMath::Abs(Yaw))
            : 0.0;
        const double SlipCounter = (Cmd * Slip > 0.0)
            ? FMath::SmoothStep(Defaults::CountersteerSlipStartRad, Defaults::CountersteerSlipFullRad, FMath::Abs(Slip))
            : 0.0;
        CounterBlend = FMath::Max(YawCounter, SlipCounter);
    }

    const double TurnInScale = FMath::Lerp(FMath::Lerp(1.0, RateDampMinTurnInScale, Taper), 1.0, CounterBlend);
    InOutFilter.DigitalRatePerS *= TurnInScale;
    InOutFilter.WheelRatePerS *= TurnInScale;
}

double CenterAngleFromSteeringWheel(double SteeringWheelRad,const FSteerGeometry& G)
{
    using namespace SteeringConstants;
    const double Ratio=FMath::Max(MinSteeringRatio,FiniteOr(G.SteeringRatio,DefaultSteeringRatio));
    const double MaxSteer=FMath::Max(MinMaxSteerRad,FiniteOr(G.MaxSteerRad,DefaultMaxSteerRad));
    return Clamp(SteeringWheelRad/Ratio,-MaxSteer,MaxSteer);
}

double SteeringWheelFromCenterAngle(double CenterAngleRad,const FSteerGeometry& G)
{
    using namespace SteeringConstants;
    const double Ratio=FMath::Max(MinSteeringRatio,FiniteOr(G.SteeringRatio,DefaultSteeringRatio));
    const double MaxSteer=FMath::Max(MinMaxSteerRad,FiniteOr(G.MaxSteerRad,DefaultMaxSteerRad));
    return Clamp(CenterAngleRad,-MaxSteer,MaxSteer)*Ratio;
}

FSteerFeedback FeedbackFromTire(double LateralForceN,double TireAlignTorqueNm,double SlipAngleRad,
    const FSteerGeometry& G,double FfbPeakTorqueNm,double ServoTorqueLimitNm)
{
    using namespace SteeringConstants;
    FSteerFeedback Out;
    const double Wb=FMath::Max(MinWheelbaseM,FiniteOr(G.WheelbaseM,DefaultWheelbaseM));
    const double Trail=FMath::Abs(FiniteOr(G.MechanicalTrailM,DefaultLegacyMechTrailM))+
        FMath::Abs(FiniteOr(G.CasterTrailM,DefaultLegacyCasterTrailM));
    const double Ratio=FMath::Max(MinSteeringRatio,FiniteOr(G.SteeringRatio,DefaultSteeringRatio));
    Out.TireAlignTorqueNm=FiniteOr(TireAlignTorqueNm,0.);
    // Kingpin moment combines pneumatic/aligning torque with the lateral force
    // acting through mechanical + caster trail; servo clamps the assist.
    Out.KingpinMomentNm=FiniteOr(LateralForceN,0.)*Trail+Out.TireAlignTorqueNm;
    Out.SteeringWheelTorqueNm=FMath::Clamp(Out.KingpinMomentNm/Ratio,
        -FMath::Abs(ServoTorqueLimitNm),FMath::Abs(ServoTorqueLimitNm));
    const double Peak=FMath::Max(EpsilonSmall,FiniteOr(FfbPeakTorqueNm,DefaultFfbPeakTorqueNm));
    Out.FfbNormalized=FMath::Clamp(Out.SteeringWheelTorqueNm/Peak,-1.,1.);
    (void)SlipAngleRad;
    (void)Wb;
    return Out;
}

double EvalEpsTorqueNm(double RackTorqueNm,double SpeedMps,const FEpsParams& Eps)
{
    using namespace SteeringConstants;
    const double Rack=FiniteOr(RackTorqueNm,0.);
    if (!Eps.bEnabled || FMath::Abs(Rack)<=EpsilonMicro) return 0.;
    const double V=FMath::Abs(FiniteOr(SpeedMps,0.));
    const double VLo=FMath::Max(0.,FiniteOr(Eps.SpeedLowMps,DefaultEpsSpeedLowMps));
    const double VHi=FMath::Max(VLo+1.,FiniteOr(Eps.SpeedHighMps,DefaultEpsSpeedHighMps));
    const double AlphaLo=Clamp(Eps.AssistLowSpeed,0.,DefaultEpsMaxAssistFraction);
    const double AlphaHi=Clamp(Eps.AssistHighSpeed,0.,DefaultEpsMaxAssistFraction);
    const double Blend=FMath::SmoothStep(VLo,VHi,V);
    const double Alpha=FMath::Lerp(AlphaLo,AlphaHi,Blend);
    const double MaxAssist=FMath::Max(EpsilonMilli,FiniteOr(Eps.MaxAssistTorqueNm,DefaultEpsMaxAssistTorqueNm));
    return MaxAssist*FMath::Tanh((Alpha*Rack)/MaxAssist);
}

FSteerFeedback FeedbackFromFrontAxle(const FAxleSteerForces& Axle,
    const FSteerGeometry& Geom,double SpeedMps,const FEpsParams& Eps)
{
    using namespace SteeringConstants;
    FSteerFeedback Out;
    const double Ratio=FMath::Max(MinSteeringRatio,FiniteOr(Geom.SteeringRatio,DefaultSteeringRatio));
    const double TrailM=FiniteOr(Geom.MechanicalTrailM,Gt3MechanicalTrailM);
    const double ScrubM=FiniteOr(Geom.ScrubRadiusM,Gt3ScrubRadiusM);
    const double LeftFx=FiniteOr(Axle.LeftFxN,0.);
    const double LeftFy=FiniteOr(Axle.LeftFyN,0.);
    const double LeftMz=FiniteOr(Axle.LeftAlignTorqueNm,0.);
    const double RightFx=FiniteOr(Axle.RightFxN,0.);
    const double RightFy=FiniteOr(Axle.RightFyN,0.);
    const double RightMz=FiniteOr(Axle.RightAlignTorqueNm,0.);

    Out.TireAlignTorqueNm=LeftMz+RightMz;
    // UE (+X fwd, +Y right, +Z up) driver-resisting kingpin moment:
    //   M_kp = Fy_L*t_m + Mz_L + Fy_R*t_m + Mz_R - (Fx_L - Fx_R)*r_scrub
    // Pneumatic trail is already embedded in LeftMz/RightMz from TourTire.
    Out.KingpinMomentNm=(LeftFy+RightFy)*TrailM+Out.TireAlignTorqueNm-(LeftFx-RightFx)*ScrubM;

    const double RackTorqueNm=Out.KingpinMomentNm/Ratio;
    const double EpsTorqueNm=EvalEpsTorqueNm(RackTorqueNm,SpeedMps,Eps);
    const double FeltTorqueNm=RackTorqueNm-EpsTorqueNm;
    const double ServoLimit=FMath::Max(EpsilonMilli,FMath::Abs(FiniteOr(Eps.ServoTorqueLimitNm,DefaultServoTorqueLimitNm)));
    Out.SteeringWheelTorqueNm=FMath::Clamp(FeltTorqueNm,-ServoLimit,ServoLimit);
    const double Peak=FMath::Max(EpsilonSmall,FiniteOr(Eps.FfbPeakTorqueNm,DefaultFfbPeakTorqueNm));
    Out.FfbNormalized=FMath::Clamp(Out.SteeringWheelTorqueNm/Peak,-1.,1.);
    return Out;
}

double StepColumn(FColumnState& State,double DriverTorqueNm,double KingpinMomentNm,
    double SpeedMps,double Dt,const FSteerGeometry& Geom,
    const FColumnParams& Col,const FEpsParams& Eps)
{
    using namespace SteeringConstants;
    State.AngleRad=FiniteOr(State.AngleRad,0.);
    State.OmegaRadS=FiniteOr(State.OmegaRadS,0.);
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return State.AngleRad;

    const double Ratio=FMath::Max(MinSteeringRatio,FiniteOr(Geom.SteeringRatio,DefaultSteeringRatio));
    const double Inertia=FMath::Max(MinColumnInertiaKgM2,FiniteOr(Col.InertiaKgM2,DefaultColumnInertiaKgM2));
    const double ViscDamp=FMath::Max(0.,FiniteOr(Col.DampingNmsPerRad,DefaultColumnDampingNmsPerRad));
    const double Coulomb=FMath::Max(0.,FiniteOr(Col.CoulombFrictionNm,DefaultColumnCoulombFrictionNm));
    const double FricVel=FMath::Max(EpsilonMilli,FiniteOr(Col.FrictionVelRadS,DefaultColumnFrictionVelRadS));
    const double MaxWheel=FMath::Max(MinColumnMaxWheelRad,FiniteOr(Col.MaxWheelRad,DefaultColumnMaxWheelRad));
    const double StopK=FMath::Max(0.,FiniteOr(Col.StopStiffnessNmPerRad,DefaultColumnStopStiffnessNmPerRad));
    const double StopC=FMath::Max(0.,FiniteOr(Col.StopDampingNmsPerRad,DefaultColumnStopDampingNmsPerRad));
    const double HardClampRad=MaxWheel+DefaultColumnHardClampMarginRad;

    const double DriverT=FiniteOr(DriverTorqueNm,0.);
    const double RackTorqueNm=FiniteOr(KingpinMomentNm,0.)/Ratio;
    const double EpsTorqueNm=EvalEpsTorqueNm(RackTorqueNm,SpeedMps,Eps);
    const double ServoLimit=FMath::Max(EpsilonMilli,FMath::Abs(FiniteOr(Eps.ServoTorqueLimitNm,DefaultServoTorqueLimitNm)));

    // Substep to <= 1/960 s so 60/120/240/960 Hz callers stay frame-rate
    // invariant (< 1%) and unconditionally stable at mechanical end-stops.
    const int32 Substeps=FMath::Clamp(FMath::CeilToInt32(Dt/DefaultColumnMaxSubstepS),1,MaxColumnSubsteps);
    const double H=Dt/double(Substeps);
    const double HOverI=H/Inertia;

    for (int32 K=0; K<Substeps; ++K)
    {
        double StopSpringNm=0.;
        double StopDamp=0.;
        double ActiveStopK=0.;
        if (State.AngleRad>MaxWheel)
        {
            StopSpringNm=-StopK*(State.AngleRad-MaxWheel);
            StopDamp=StopC;
            ActiveStopK=StopK;
        }
        else if (State.AngleRad<-MaxWheel)
        {
            StopSpringNm=-StopK*(State.AngleRad+MaxWheel);
            StopDamp=StopC;
            ActiveStopK=StopK;
        }

        const double FricDamp=(FMath::Abs(State.OmegaRadS)>EpsilonSmall)
            ? (Coulomb*FMath::Tanh(State.OmegaRadS/FricVel)/State.OmegaRadS)
            : (Coulomb/FricVel);
        const double TotalDamp=ViscDamp+FricDamp+StopDamp;
        const double NetTorque=DriverT+EpsTorqueNm-RackTorqueNm+StopSpringNm;

        // Implicit damping + implicit end-stop stiffness guarantees spectral
        // radius < 1 for all positive H.
        State.OmegaRadS=(State.OmegaRadS+HOverI*NetTorque)
            /(1.+HOverI*(TotalDamp+H*ActiveStopK));
        State.AngleRad=FMath::Clamp(State.AngleRad+State.OmegaRadS*H,-HardClampRad,HardClampRad);
    }

    State.LastRoadTorqueNm=-RackTorqueNm;
    State.LastEpsTorqueNm=EpsTorqueNm;
    State.LastFeltTorqueNm=FMath::Clamp(RackTorqueNm-EpsTorqueNm,-ServoLimit,ServoLimit);
    return State.AngleRad;
}

double ApplyCurve(double Raw,const FInputFilter& F)
{
    using namespace SteeringConstants;
    const double X=Clamp(Raw,-1.,1.);
    const double Dead=Clamp(F.Deadzone,0.,MaxSteerDeadzone);
    const double Sign=X>=0. ? 1. : -1.;
    const double AbsX=FMath::Abs(X);
    if (AbsX<=Dead) return 0.;
    const double Normalized=(AbsX-Dead)/FMath::Max(EpsilonSmall,1.-Dead);
    const double Exp=Clamp(F.CurveExponent,MinCurveExponent,MaxCurveExponent);
    const double Curve=FMath::Pow(Normalized,Exp);
    const double Mix=Clamp(F.QuadraticMix,0.,1.);
    const double Mixed=FMath::Lerp(Curve,Curve*Curve,Mix);
    return Clamp(Sign*Mixed*FiniteOr(F.LinearScale,1.),-1.,1.);
}

double ApplyPedalCurve(double Raw,double Exponent,double Deadzone)
{
    using namespace SteeringConstants;
    const double X=Clamp(Raw,0.,1.);
    const double Dead=Clamp(Deadzone,0.,MaxPedalDeadzone);
    if (X<=Dead) return 0.;
    const double Exp=Clamp(Exponent,MinCurveExponent,MaxCurveExponent);
    // Strict 0-ULP identity when BrakeGamma == 1.0 and no deadzone.
    if (Dead<=0. && FMath::IsNearlyEqual(Exp,1.,1.e-12)) return X;
    const double Normalized=(X-Dead)/FMath::Max(EpsilonSmall,1.-Dead);
    return Clamp(FMath::Pow(Normalized,Exp),0.,1.);
}

double StepSteer(FSteerState& S,double TargetRad,double Dt,bool bDigital,const FInputFilter& F)
{
    using namespace SteeringConstants;
    if (!FMath::IsFinite(Dt) || !(Dt>0.) || !FMath::IsFinite(TargetRad)) return S.AngleRad;
    const double Target=FiniteOr(TargetRad,0.);
    const double Current=FiniteOr(S.AngleRad,0.);
    const double ReturnRate=FMath::Max(MinSteerRatePerS,FiniteOr(F.ReturnRatePerS,DefaultReturnRatePerS));
    const double ReverseRate=FMath::Max(MinSteerRatePerS,FiniteOr(F.ReverseRatePerS,DefaultReverseRatePerS));
    const double DigitalRate=FMath::Max(MinSteerRatePerS,FiniteOr(F.DigitalRatePerS,DefaultDigitalRatePerS));
    const double WheelRate=FMath::Max(MinSteerRatePerS,FiniteOr(F.WheelRatePerS,DefaultWheelRatePerS));
    if (Target==0.)
    {
        S.AngleRad=Current*FMath::Exp(-ReturnRate*Dt);
        return S.AngleRad;
    }
    if (Current*Target<0.)
    {
        const double ToZero=FMath::Loge(FMath::Max(EpsilonSmall,1.-Current/Target))/ReverseRate;
        if (Dt<=ToZero)
        {
            S.AngleRad=Target+(Current-Target)*FMath::Exp(-ReverseRate*Dt);
            return S.AngleRad;
        }
        const double Remaining=Dt-ToZero;
        const double Rate=bDigital ? DigitalRate : WheelRate;
        S.AngleRad=Target*(1.-FMath::Exp(-Rate*Remaining));
        return S.AngleRad;
    }
    const bool bUnwinding=FMath::Abs(Target)<FMath::Abs(Current);
    double Rate;
    if (bDigital)
        Rate=bUnwinding ? ReturnRate : DigitalRate;
    else
        Rate=bUnwinding ? FMath::Max(WheelRate,ReturnRate) : WheelRate;
    // Exact analytical exponential integration: unconditionally stable and
    // frame-rate invariant across 30/60/120 Hz with zero zero-crossing overshoot.
    const double ExpStep=Target+(Current-Target)*FMath::Exp(-Rate*Dt);
    return S.AngleRad=ExpStep;
}

const TCHAR* CountersteerAssistName(ECountersteerAssist Mode)
{
    switch (Mode)
    {
    case ECountersteerAssist::Weak: return TEXT("weak");
    case ECountersteerAssist::Strong: return TEXT("strong");
    default: return TEXT("off");
    }
}

const TCHAR* CountersteerAssistLabel(ECountersteerAssist Mode)
{
    switch (Mode)
    {
    case ECountersteerAssist::Weak: return TEXT("WEAK");
    case ECountersteerAssist::Strong: return TEXT("STRONG");
    default: return TEXT("OFF");
    }
}

ECountersteerAssist ParseCountersteerAssist(const FString& Text)
{
    const FString Lower = Text.TrimStartAndEnd().ToLower();
    if (Lower == TEXT("weak") || Lower == TEXT("low") || Lower == TEXT("1"))
        return ECountersteerAssist::Weak;
    if (Lower == TEXT("strong") || Lower == TEXT("high") || Lower == TEXT("2"))
        return ECountersteerAssist::Strong;
    return ECountersteerAssist::Off;
}

FCountersteerAssistOutput StepCountersteerAssist(FCountersteerAssistState& State,
    const FCountersteerAssistInput& In, const FCountersteerAssistParams& Params)
{
    using namespace SteeringConstants;
    FCountersteerAssistOutput Out;
    const double DriverRad = FiniteOr(In.DriverSteerRad, 0.);
    if (In.Mode == ECountersteerAssist::Off)
    {
        State.Reset();
        Out.OutputSteerRad = DriverRad;
        Out.IntoSpinDampFactor = 1.;
        return Out;
    }

    const double LimitRad = FMath::Max(EpsilonMilli, FMath::Abs(FiniteOr(In.PhysicalSteerLimitRad, DefaultCounterSteerLimitRad)));
    const double ClampedDriverRad = Clamp(DriverRad, -LimitRad, LimitRad);
    if (!FMath::IsFinite(In.Dt) || !(In.Dt > 0.))
    {
        Out.OutputSteerRad = ClampedDriverRad;
        Out.AssistOffsetRad = FiniteOr(State.FilteredAssistRad, 0.);
        Out.IntoSpinDampFactor = 1.;
        Out.bActive = State.bActive;
        return Out;
    }

    const double V = FMath::Max(0., FiniteOr(In.SpeedMps, 0.));
    const double Beta = Clamp(FiniteOr(In.SideslipRad, 0.), -UE_DOUBLE_PI * MaxBetaHalfPiFrac, UE_DOUBLE_PI * MaxBetaHalfPiFrac);
    const double YawRate = FiniteOr(In.YawRateRadS, 0.);
    const double Wb = FMath::Max(MinWheelbaseM, FiniteOr(In.WheelbaseM, DefaultGt3WheelbaseM));
    const double RearArm = FMath::Clamp(FiniteOr(In.RearAxleArmM, Wb * 0.5), MinRearArmM, Wb);

    // Kinematic rear-axle slip angle in UE frame (+X fwd, +Y right, +Z yaw right):
    //   V_y,rear = V_y,cg - r * L_r
    // During right oversteer (YawRate > 0, Beta < 0), both Beta and RearSlipRad are negative,
    // so corrective countersteer (steer left) has the same sign as EffSlipRad.
    const double Vx = FMath::Max(1., V * FMath::Cos(Beta));
    const double Vy = V * FMath::Sin(Beta);
    const double RearSlipRad = (V > MinCounterKinematicsSpeedMps) ? FMath::Atan2(Vy - YawRate * RearArm, Vx) : 0.;
    const double RearBlend = Clamp(Params.RearAxleSlipBlend, 0., 1.);
    const double EffSlipRad = FMath::Lerp(Beta, RearSlipRad, RearBlend);

    // Tire-limited bicycle steady-state reference yaw rate from driver's requested road-wheel angle.
    const double Kus = FMath::Clamp(FiniteOr(Params.RefUndersteerGradientS2PerM,
        CountersteerConstants::RefUndersteerGradientS2PerM), 0., MaxRefUndersteerGradient);
    const double MaxRefAy = FMath::Max(1., FiniteOr(Params.RefMaxLatAccelMps2,
        CountersteerConstants::RefMaxLatAccelMps2));
    const double RawRefYaw = (V > MinCounterKinematicsSpeedMps)
        ? (V * FMath::Tan(Clamp(ClampedDriverRad, -MaxRefSteerTanRad, MaxRefSteerTanRad)) / FMath::Max(MinWheelbaseM, Wb + Kus * V * V))
        : 0.;
    const double RefYawCap = (V > MinCounterKinematicsSpeedMps) ? (MaxRefAy / V) : 0.;
    const double RefYawRadS = Clamp(RawRefYaw, -RefYawCap, RefYawCap);

    const double MinSpeed = FMath::Max(1., FiniteOr(Params.MinSpeedMps, CountersteerConstants::MinSpeedMps));
    const double SpeedSpan = FMath::Max(MinCounterKinematicsSpeedMps, FiniteOr(Params.SpeedRampSpanMps, CountersteerConstants::SpeedRampSpanMps));
    const double SpeedGate = FMath::SmoothStep(MinSpeed, MinSpeed + SpeedSpan, V);

    const double SlipDeadband = FMath::Max(EpsilonTenK, FiniteOr(Params.SideslipDeadbandRad,
        CountersteerConstants::SideslipDeadbandRad));
    const double SlipFullDamp = FMath::Max(EpsilonMilli, FiniteOr(Params.SideslipFullDampRad,
        CountersteerConstants::SideslipFullDampRad));
    const double YawDeadband = FMath::Max(EpsilonTenK, FiniteOr(Params.YawRateDeadbandRadS,
        CountersteerConstants::YawRateDeadbandRadS));
    const double YawFullGate = FMath::Max(YawDeadband + EpsilonMilli, FiniteOr(Params.YawRateFullGateRadS,
        CountersteerConstants::YawRateFullGateRadS));

    const double CatchScale = (In.Mode == ECountersteerAssist::Strong)
        ? Clamp(Params.StrongCatchScale, 0., 1.)
        : Clamp(Params.WeakCatchScale, 0., 1.);
    const double MaxIntoSpinDamp = (In.Mode == ECountersteerAssist::Strong)
        ? Clamp(Params.StrongIntoSpinDamp, 0., MaxIntoSpinDampCap)
        : Clamp(Params.WeakIntoSpinDamp, 0., MaxIntoSpinDampCap);

    // Direction of corrective countersteer (+1 right, -1 left) matches EffSlipRad.
    const double CounterSign = (EffSlipRad >= 0.) ? 1. : -1.;
    // Positive SpinYawRadS confirms chassis yaw is diverging into the slide (Beta * YawRate < 0).
    const double SpinYawRadS = -CounterSign * YawRate;
    const double RefSpinYawRadS = -CounterSign * RefYawRadS;
    const double YawExcessRadS = FMath::Max(0., SpinYawRadS - FMath::Max(0., RefSpinYawRadS));
    const double YawGate = FMath::SmoothStep(YawDeadband, YawFullGate, SpinYawRadS);
    const double SlipExcessRad = FMath::Max(0., FMath::Abs(EffSlipRad) - SlipDeadband);

    double RawTargetRad = 0.;
    double OversteerActivity = 0.;
    if (SpeedGate > 0. && YawGate > 0. && SlipExcessRad > 0.)
    {
        const double SlipGain = FMath::Max(0., FiniteOr(Params.SlipCatchGain, CountersteerConstants::SlipCatchGain));
        const double YawGain = FMath::Max(0., FiniteOr(Params.YawErrorGainS, CountersteerConstants::YawErrorGainS));
        const double IdealCatchMag = SlipExcessRad * SlipGain + YawExcessRadS * YawGain;
        const double MaxAssistRad = LimitRad * Clamp(Params.MaxAssistLockFraction, MinAssistLockFrac, 1.0);
        const double TargetMag = FMath::Min(MaxAssistRad, IdealCatchMag * CatchScale * SpeedGate * YawGate);
        RawTargetRad = CounterSign * TargetMag;
        OversteerActivity = Clamp(SlipExcessRad / SlipFullDamp, 0., 1.) * SpeedGate * YawGate;
    }

    // First-order smoothing + hard slew-rate limit prevents sudden snaps or tank-slapper oscillation.
    const double PrevAssist = FiniteOr(State.FilteredAssistRad, 0.);
    const bool bIncreasing = FMath::Abs(RawTargetRad) > FMath::Abs(PrevAssist) &&
        (RawTargetRad * PrevAssist >= 0.);
    const double Tau = FMath::Max(EpsilonMilli, FiniteOr(bIncreasing ? Params.AttackTauS : Params.ReleaseTauS,
        bIncreasing ? CountersteerConstants::AttackTauS : CountersteerConstants::ReleaseTauS));
    const double Alpha = 1. - FMath::Exp(-In.Dt / Tau);
    const double ExpNext = PrevAssist + (RawTargetRad - PrevAssist) * Alpha;
    const double MaxDelta = FMath::Max(MinAssistSlewRateRadS, FiniteOr(Params.MaxSlewRateRadS,
        CountersteerConstants::MaxSlewRateRadS)) * In.Dt;
    const double MaxAssistRad = LimitRad * Clamp(Params.MaxAssistLockFraction, MinAssistLockFrac, 1.0);
    const double NextAssist = Clamp(PrevAssist + Clamp(ExpNext - PrevAssist, -MaxDelta, MaxDelta),
        -MaxAssistRad, MaxAssistRad);

    State.FilteredAssistRad = NextAssist;
    State.LastRearSlipRad = RearSlipRad;
    State.LastYawErrorRadS = YawExcessRadS;

    // Gentle damping of driver input further into the spin; full driver override authority
    // preserved whenever the driver actively countersteers (never fights or double-stacks).
    const double AssistSign = (NextAssist >= 0.) ? 1. : -1.;
    const double AbsAssist = FMath::Abs(NextAssist);
    const double IntoSpinDamp = (AbsAssist > EpsilonHundredK) ? (MaxIntoSpinDamp * OversteerActivity) : 0.;
    const double IntoSpinFactor = 1. - IntoSpinDamp;
    State.LastIntoSpinDamp = IntoSpinDamp;

    double FinalSteerRad = ClampedDriverRad;
    if (AbsAssist > EpsilonHundredK)
    {
        if (ClampedDriverRad * AssistSign > 0.)
        {
            // Driver is already countersteering: hand off seamlessly if driver asks for more lock.
            FinalSteerRad = AssistSign * FMath::Max(FMath::Abs(ClampedDriverRad), AbsAssist);
        }
        else
        {
            // Driver is neutral or steering into the spin: gently damp into-spin excess and blend assist.
            FinalSteerRad = ClampedDriverRad * IntoSpinFactor + NextAssist;
        }
    }
    FinalSteerRad = Clamp(FinalSteerRad, -LimitRad, LimitRad);

    State.bActive = AbsAssist > EpsilonTenK || IntoSpinDamp > EpsilonTenK;
    Out.OutputSteerRad = FinalSteerRad;
    Out.AssistOffsetRad = NextAssist;
    Out.IntoSpinDampFactor = IntoSpinFactor;
    Out.RearSlipRad = RearSlipRad;
    Out.YawRateRefRadS = RefYawRadS;
    Out.YawRateErrorRadS = YawExcessRadS;
    Out.bActive = State.bActive;
    return Out;
}
}
