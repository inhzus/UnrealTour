#include "TourAIPhysicsCalibrator.h"
#include "../Vehicle/Physics/TourTireMF62.h"

namespace TourAI
{
namespace PhysicsCalibratorConstants
{
    // [Physical] m/s^2, standard gravitational acceleration.
    inline constexpr double GravityMps2 = 9.81;
    // [Physical] kg/m^3, ISA sea-level dry air density.
    inline constexpr double AirDensityKgM3 = 1.225;
    // [Physical] m/s, reference race speed (216 km/h) for aero-to-weight ratio & heave squat estimate.
    inline constexpr double AeroRefSpeedMps = 60.0;
    // [Derived] N/m, reference GT3 aero-supporting heave spring rate (145 kN/m total 4-corner wheel rate)
    // yielding ~0.040 m aero CG drop at 60 m/s for high-downforce GT3 and ~0.008 m for road cars.
    inline constexpr double ReferenceHeaveStiffnessNPerM = 132000.0;
    // [Physical] m, physical aero-compression CG drop ceiling (ride-height bump-stop limit).
    inline constexpr double MaxAeroCgDropM = 0.042;
    // [Physical] m, absolute lower floor on dynamic CG height above road plane.
    inline constexpr double MinCgHeightM = 0.22;

    // [Dimensionless] Rigid-body chassis yaw radius-of-gyration factors in I_z = m*(k_L*L^2 + k_T*T^2).
    // Standard sports/GT/saloon mass distribution (k_L = 0.25, k_T = 0.22 -> ~1850 kg*m^2 GT3, ~4600 kg*m^2 EV).
    inline constexpr double YawGyrationWheelbaseCoeff = 0.25;
    inline constexpr double YawGyrationTrackCoeff = 0.22;

    // [Dimensionless] Initial-slope-to-secant ratio for generic tire models without explicit MF6.2 PKy1/PKy2.
    inline constexpr double GenericTireInitialSlopeFactor = 1.45;
    // [Dimensionless] Working-slip secant-to-initial cornering stiffness ratio at high lateral acceleration.
    inline constexpr double WorkingSlipSecantFactor = 0.60;
    // [Dimensionless] Pacejka MF6.2 longitudinal shape C_x & curvature E_x for analytical ABS slip-curve evaluation.
    inline constexpr double NominalPacejkaCx = 1.62;
    inline constexpr double NominalPacejkaEx = -0.25;
    // [Dimensionless] Solenoid cycling pressure-ripple loss coupling for ABS duty efficiency.
    inline constexpr double AbsCyclingRippleCoeff = 0.10;
    // [Physical] s, nominal AI/physics control tick period (60 Hz) for half-step latency compensation.
    inline constexpr double ControlTickPeriodS = 1.0 / 60.0;
    // [Physical] s, ABS/brake pedal rise & sensor pipeline transport latency added to hydraulic tau.
    inline constexpr double BrakeControlPipelineLagS = 0.050;

    // [Dimensionless] Analytical understeer feedforward coupling weights (bounded in [0, 1]).
    inline constexpr double UndersteerAeroCoupling = 0.42;
    inline constexpr double UndersteerSlipCompliance = 0.20;
    inline constexpr double MinUndersteerGradientRadPerMps2 = 0.0008;
    inline constexpr double MaxUndersteerGradientRadPerMps2 = 0.0045;

    // [Dimensionless] Preview horizon wheelbase multipliers (RFC Section 2.1.2: clamp(v*tau, 2.8*L, 11.0*L)).
    inline constexpr double MinLookaheadWheelbaseMult = 2.8;
    inline constexpr double MaxLookaheadWheelbaseMult = 11.0;

    // [Dimensionless] Orthogonal DNA push-vs-conservation weighting for clean-air GT3 Pro spread.
    // Centered on Balanced (Brake=0.68, Bold=0.70, Tire=0.75 -> exact 0.0000; zero solo Balanced impact).
    // Item 352 AI 4.2 Wave 3: pure style natural pace spread [-0.22%, +0.58%] (~0.80% = ~1.0 s/lap across
    // Silverstone/Spa/Suzuka, strictly zero rubber-banding): aggressive late-brakers stay strictly inside
    // physical tire friction ceilings while smooth/tire-care archetypes (PRC, WSP) preserve early-stint rubber.
    inline constexpr double DnaBalancedBrakeRef = 0.68;
    inline constexpr double DnaBalancedBoldRef = 0.70;
    inline constexpr double DnaBalancedTireRef = 0.75;
    inline constexpr double DnaPaceBrakeWeight = 0.50;
    inline constexpr double DnaPaceBoldWeight = 0.30;
    inline constexpr double DnaPaceTireWeight = -0.35;
    inline constexpr double DnaPaceFastSpanScale = 0.0062;
    inline constexpr double DnaPaceConserveSpanScale = 0.0285;
    inline constexpr double DnaPaceMaxFastFrac = 0.0022;
    inline constexpr double DnaPaceMaxConserveFrac = 0.0058;
}

double FTourAIPhysicsCalibrator::ResolveEffectiveAxleThermalGrip(
    double AxleGripScale, double AxleBlister, bool bValid)
{
    if (!bValid) return 1.0;
    const double SafeGrip = FMath::IsFinite(AxleGripScale) ? AxleGripScale : 1.0;
    const double SafeBlister = FMath::Clamp(FMath::IsFinite(AxleBlister) ? AxleBlister : 0.0, 0.0, 1.0);
    const double BlisterCap = 1.0 - TourTireMF62::Constants::DheMaxBlisterGripLoss * SafeBlister;
    return FMath::Clamp(FMath::Min(SafeGrip, BlisterCap),
        TourTireMF62::Constants::MinThermalGripScale,
        TourTireMF62::Constants::MaxThermalGripScale);
}

double FTourAIPhysicsCalibrator::ResolveThinnedFlashOnsetC(double BaseFlashOnsetC, double ZoneWearMax)
{
    const double SafeOnset = FMath::IsFinite(BaseFlashOnsetC) ? BaseFlashOnsetC : 132.0;
    const double Wear = FMath::Clamp(FMath::IsFinite(ZoneWearMax) ? ZoneWearMax : 0.0, 0.0, 1.0);
    if (Wear <= 1.e-6 || SafeOnset <= TourTireMF62::Constants::Gt3OptimalHighC)
    {
        return SafeOnset;
    }
    // Physics 1.3 Pillar 2A: thinned tread loses up to 30% bulk heat capacity (1 - 0.30 * ZoneWear),
    // reducing the flash-temperature headroom above the 100 C optimal bulk ceiling proportionally.
    const double ThinCapScale = FMath::Clamp(
        1.0 - TourTireMF62::Constants::TreadThinningMaxCapLoss * Wear,
        TourTireMF62::Constants::MinTreadThinningCapScale,
        1.0);
    return TourTireMF62::Constants::Gt3OptimalHighC
        + (SafeOnset - TourTireMF62::Constants::Gt3OptimalHighC) * ThinCapScale;
}

FDualAxleCornerResult FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(const FDualAxleCornerInput& In)
{
    namespace BpConst = TourBrakePlanner::Constants;

    FDualAxleCornerResult Out;
    const TourBrakePlanner::FBrakeEnvelope& Env = In.Env;
    const double V = FMath::Max(0.0, FMath::IsFinite(In.SpeedMps) ? In.SpeedMps : 0.0);
    const double Mass = FMath::Max(BpConst::MinMassKg, FMath::IsFinite(Env.MassKg) ? Env.MassKg : BpConst::FallbackGt3MassKg);
    const double G = FMath::Max(1.0, FMath::IsFinite(Env.Gravity) ? Env.Gravity : BpConst::DefaultGravityMps2);
    const double Rho = FMath::Max(BpConst::MinAirDensityKgM3, FMath::IsFinite(Env.AirDensity) ? Env.AirDensity : BpConst::DefaultAirDensityKgM3);
    const double FrontShare = FMath::Clamp(FMath::IsFinite(Env.StaticFrontShare) ? Env.StaticFrontShare : BpConst::FallbackFrontShare, 0.25, 0.75);
    const double RearShare = 1.0 - FrontShare;
    const double FrontAeroBal = FMath::Clamp(FMath::IsFinite(Env.FrontAeroBalance) ? Env.FrontAeroBalance : BpConst::DefaultFrontAeroBalance,
        BpConst::MinAeroShare, BpConst::MaxAeroShare);
    const double RearAeroBal = 1.0 - FrontAeroBal;
    const double DfUse = FMath::Clamp(FMath::IsFinite(Env.DownforceUse) ? Env.DownforceUse : BpConst::DefaultDownforceUse, 0.0, BpConst::MaxDownforceUse);
    const double LatUse = FMath::Clamp(FMath::IsFinite(Env.LateralUse) ? Env.LateralUse : BpConst::DefaultLateralUse, BpConst::MinUseFactor, 1.0);
    const double BaseMu = FMath::Max(BpConst::MinMuFloor, FMath::IsFinite(Env.Mu) ? Env.Mu : BpConst::DefaultMu);
    const double FrontRefN = (Env.FrontLoadRefN > 1.0) ? Env.FrontLoadRefN : FMath::Max(1.0, Env.LoadRefN);
    const double RearRefN  = (Env.RearLoadRefN > 1.0)  ? Env.RearLoadRefN  : FMath::Max(1.0, Env.LoadRefN);
    const double LoadSlope = FMath::Max(0.0, FMath::IsFinite(Env.LoadSlope) ? Env.LoadSlope : 0.0);
    const double HalfT = FMath::Max(BpConst::MinHalfTrackM, FMath::IsFinite(Env.HalfTrackM) ? Env.HalfTrackM : BpConst::DefaultHalfTrackM);
    const double CgH = FMath::Clamp(FMath::IsFinite(Env.CgHeightM) ? Env.CgHeightM : BpConst::DefaultCgHeightM,
        BpConst::MinCgHeightM, BpConst::MaxCgHeightM);
    const double RollStiffKPhi = FMath::Max(0.0, FMath::IsFinite(Env.RollStiffnessNmPerRad) ? Env.RollStiffnessNmPerRad : 0.0);
    const double StaticCamberRad = FMath::Clamp(FMath::IsFinite(Env.StaticCamberAvgRad) ? Env.StaticCamberAvgRad : 0.0,
        -BpConst::MaxStaticCamberRad, BpConst::MaxStaticCamberRad);

    const double SignedK = FMath::IsFinite(In.SignedCurvInvM) ? In.SignedCurvInvM : 0.0;
    const double AbsK = FMath::Abs(SignedK);
    const double SlopeRad = FMath::Clamp(FMath::IsFinite(In.GradeRad) ? In.GradeRad : 0.0, -BpConst::MaxGradeAngleRad, BpConst::MaxGradeAngleRad);
    const double PhiRoad = FMath::Clamp(FMath::IsFinite(In.CamberRad) ? In.CamberRad : 0.0, -BpConst::MaxRoadCamberRad, BpConst::MaxRoadCamberRad);
    const double VertK = FMath::Clamp(FMath::IsFinite(In.VerticalCurvInvM) ? In.VerticalCurvInvM : 0.0, -BpConst::MaxVertCurvInvM, BpConst::MaxVertCurvInvM);
    const double CosSlope = FMath::Cos(SlopeRad);
    const double PhiInward = (AbsK > BpConst::SignedCurvActiveEps)
        ? ((SignedK > 0.0) ? PhiRoad : -PhiRoad) : 0.0;
    const double SinPhiIn = FMath::Sin(PhiInward);
    const double CosPhiIn = FMath::Max(BpConst::MinCosPhiIn, FMath::Cos(PhiInward));

    const double GNorm = FMath::Clamp(
        CosSlope * FMath::Cos(PhiRoad) + (V * V * (VertK + AbsK * SinPhiIn)) / G,
        BpConst::MinNormalGScale, BpConst::MaxNormalGScale);
    Out.NormalGScale = GNorm;

    const double Q = 0.5 * Rho * V * V;
    const double BaseDownN = Q * FMath::Max(0.0, Env.BaseClA) * DfUse;
    const double FrontDownN = BaseDownN * FrontAeroBal * FMath::Clamp(In.FrontAeroDirtyScale, 0.25, 1.0);
    const double RearDownN  = BaseDownN * RearAeroBal  * FMath::Clamp(In.RearAeroDirtyScale,  0.25, 1.0);
    const double StaticNormW = Mass * G * GNorm;
    const double FzFrontAxle = FMath::Max(50.0, StaticNormW * FrontShare + FrontDownN);
    const double FzRearAxle  = FMath::Max(50.0, StaticNormW * RearShare  + RearDownN);
    Out.FrontAxleLoadN = FzFrontAxle;
    Out.RearAxleLoadN  = FzRearAxle;

    // Right turn (SignedK > 0) loads LEFT wheels as outer; left turn loads RIGHT wheels as outer.
    const double WetL = FMath::Clamp(FMath::IsFinite(In.WetMuScaleLeft) ? In.WetMuScaleLeft : 1.0, 0.14, 1.25);
    const double WetR = FMath::Clamp(FMath::IsFinite(In.WetMuScaleRight) ? In.WetMuScaleRight : 1.0, 0.14, 1.25);
    const double MuWetOut = (SignedK > BpConst::SignedCurvActiveEps) ? WetL
        : ((SignedK < -BpConst::SignedCurvActiveEps) ? WetR : 0.5 * (WetL + WetR));
    const double MuWetIn  = (SignedK > BpConst::SignedCurvActiveEps) ? WetR
        : ((SignedK < -BpConst::SignedCurvActiveEps) ? WetL : 0.5 * (WetL + WetR));

    const double ThFront = FMath::Clamp(FMath::IsFinite(In.FrontThermalGripScale) ? In.FrontThermalGripScale : 1.0, 0.50, 1.05);
    const double ThRear  = FMath::Clamp(FMath::IsFinite(In.RearThermalGripScale)  ? In.RearThermalGripScale  : 1.0, 0.50, 1.05);

    auto EvalLoadMu = [&](double FzWheel, double RefN) -> double
    {
        return FMath::Clamp(1.0 - LoadSlope * (FzWheel / RefN - 1.0), Env.LoadClampMin, Env.LoadClampMax);
    };

    const double FzFHalf = 0.5 * FzFrontAxle;
    const double FzRHalf = 0.5 * FzRearAxle;
    const double MuWetAvg = 0.5 * (MuWetOut + MuWetIn);
    double AyEst = FMath::Max(BpConst::MinLatAccelFloorMps2,
        BaseMu * MuWetAvg * LatUse * FMath::Min(ThFront, ThRear) * ((FzFrontAxle + FzRearAxle) / Mass));

    double AyFront = AyEst;
    double AyRear  = AyEst;
    for (int32 It = 0; It < 3; ++It)
    {
        double EtaRollCamber = 1.0;
        if (RollStiffKPhi > BpConst::RollStiffActiveFloorNmPerRad)
        {
            const double BodyRollRad = FMath::Clamp((Mass * AyEst * CgH) / RollStiffKPhi, 0.0, BpConst::MaxBodyRollRad);
            const double OutwardCamberRad = FMath::Max(0.0, StaticCamberRad + BodyRollRad);
            if (OutwardCamberRad > BpConst::OutwardCamberActiveEps)
            {
                constexpr double TireCamberThrustCoeff = 0.75; // matches TourTire::FParams::CamberStiffness
                constexpr double TireCamberLossCoeff = 0.18;   // matches TourTire::FParams::CamberGripLoss
                constexpr double TireCamberRefRad = 0.12;      // matches TourTire::FParams::CamberRefRad
                const double CamberRatio = FMath::Min(OutwardCamberRad / TireCamberRefRad, BpConst::MaxCamberRatio);
                const double RollLoss = TireCamberThrustCoeff * FMath::Sin(OutwardCamberRad)
                    + TireCamberLossCoeff * CamberRatio * CamberRatio;
                EtaRollCamber = FMath::Clamp(1.0 - RollLoss, BpConst::MinRollCamberScale, 1.0);
            }
        }

        const double LatTransferTotal = (Mass * AyEst * CgH) / (2.0 * HalfT);
        const double dFzF = FMath::Clamp(FrontShare * LatTransferTotal, 0.0, BpConst::MaxLatTransferFrac * FzFHalf);
        const double FzFOut = FzFHalf + dFzF;
        const double FzFIn  = FMath::Max(1.0, FzFHalf - dFzF);
        const double FyMaxF = (FzFOut * MuWetOut * EvalLoadMu(FzFOut, FrontRefN)
                             + FzFIn  * MuWetIn  * EvalLoadMu(FzFIn,  FrontRefN))
            * BaseMu * ThFront * EtaRollCamber * LatUse;

        const double dFzR = FMath::Clamp(RearShare * LatTransferTotal, 0.0, BpConst::MaxLatTransferFrac * FzRHalf);
        const double FzROut = FzRHalf + dFzR;
        const double FzRIn  = FMath::Max(1.0, FzRHalf - dFzR);
        const double FyMaxR = (FzROut * MuWetOut * EvalLoadMu(FzROut, RearRefN)
                             + FzRIn  * MuWetIn  * EvalLoadMu(FzRIn,  RearRefN))
            * BaseMu * ThRear * EtaRollCamber * LatUse;

        AyFront = FyMaxF / FMath::Max(1.0, Mass * FrontShare);
        AyRear  = FyMaxR / FMath::Max(1.0, Mass * RearShare);
        AyEst   = FMath::Max(BpConst::MinLatAccelFloorMps2, FMath::Min(AyFront, AyRear));
    }

    Out.FrontAxleLatMps2 = AyFront;
    Out.RearAxleLatMps2  = AyRear;
    Out.TireLimitingLatMps2 = FMath::Min(AyFront, AyRear);
    Out.CombinedLatMps2 = FMath::Max(BpConst::MinLatAccelFloorMps2,
        (Out.TireLimitingLatMps2 + G * CosSlope * SinPhiIn) / CosPhiIn);
    Out.bFrontLimited = (AyFront <= AyRear);
    return Out;
}

double FTourAIPhysicsCalibrator::SolveDualAxleCornerSpeedMps(
    FDualAxleCornerInput In,
    double MaxSpeedMps,
    FDualAxleCornerResult* OutDiag)
{
    const double CapV = FMath::Max(5.0, FMath::IsFinite(MaxSpeedMps) ? MaxSpeedMps : 120.0);
    const double AbsK = FMath::Abs(FMath::IsFinite(In.SignedCurvInvM) ? In.SignedCurvInvM : 0.0);
    if (AbsK <= TourBrakePlanner::Constants::StraightCurvEpsInvM)
    {
        if (OutDiag)
        {
            In.SpeedMps = FMath::Clamp(In.SpeedMps, 0.0, CapV);
            *OutDiag = EvaluateDualAxleLateralLimit(In);
        }
        return CapV;
    }

    double V = FMath::Clamp((In.SpeedMps > 5.0) ? In.SpeedMps : 35.0, 5.0, CapV);
    FDualAxleCornerResult LastRes;
    for (int32 It = 0; It < 5; ++It)
    {
        In.SpeedMps = V;
        LastRes = EvaluateDualAxleLateralLimit(In);
        V = FMath::Min(CapV, FMath::Sqrt(FMath::Max(0.5, LastRes.CombinedLatMps2) / AbsK));
    }
    if (OutDiag)
    {
        *OutDiag = LastRes;
    }
    return V;
}

double FTourAIPhysicsCalibrator::ComputeMf62AxleCorneringStiffNPerRad(
    double StaticWheelLoadN,
    double NominalLoadN,
    double PKy1,
    double PKy2,
    double PKy4)
{
    const double Fz = FMath::Max(100.0, FMath::IsFinite(StaticWheelLoadN) ? StaticWheelLoadN : 3000.0);
    const double Fz0 = FMath::Max(100.0, FMath::IsFinite(NominalLoadN) ? NominalLoadN : 3000.0);
    const double Ky1 = FMath::Max(5.0, FMath::IsFinite(PKy1) ? PKy1 : 75.0);
    const double Ky2 = FMath::Max(0.5, FMath::IsFinite(PKy2) ? PKy2 : 4.5);
    const double Ky4 = FMath::Clamp(FMath::IsFinite(PKy4) ? PKy4 : 2.0, 0.5, 3.0);
    const double OneWheelStiff = Ky1 * Fz0 * FMath::Sin(Ky4 * FMath::Atan(Fz / (Ky2 * Fz0)));
    return FMath::Max(2000.0, 2.0 * OneWheelStiff);
}

FVehicleCalibrationResult FTourAIPhysicsCalibrator::CalibrateVehicle(const FVehiclePhysicsInput& In)
{
    using namespace PhysicsCalibratorConstants;

    FVehicleCalibrationResult Out;

    const double Mass = FMath::Max(250.0, FMath::IsFinite(In.MassKg) ? In.MassKg : 1300.0);
    const double L = FMath::Max(1.2, FMath::IsFinite(In.WheelbaseM) ? In.WheelbaseM : 2.65);
    const double HalfTrack = FMath::Max(0.45, FMath::IsFinite(In.HalfTrackM) ? In.HalfTrackM : 0.85);
    const double Track = 2.0 * HalfTrack;
    const double StaticCgH = FMath::Clamp(FMath::IsFinite(In.StaticCgHeightM) ? In.StaticCgHeightM : 0.42, MinCgHeightM, 1.40);
    const double FrontShare = FMath::Clamp(FMath::IsFinite(In.StaticFrontShare) ? In.StaticFrontShare : 0.42, 0.25, 0.75);
    const double RearShare = 1.0 - FrontShare;
    const double ClA = FMath::Max(0.0, FMath::IsFinite(In.BaseClA) ? In.BaseClA : 0.0);
    const double Mu = FMath::Clamp(FMath::IsFinite(In.LateralMu) ? In.LateralMu : 1.40, 0.40, 3.00);
    const double PeakAlpha = FMath::Clamp(FMath::IsFinite(In.PeakSlipAngleRad) ? In.PeakSlipAngleRad : 0.122, 0.05, 0.30);
    const double PeakKappa = FMath::Clamp(FMath::IsFinite(In.PeakSlipRatio) ? In.PeakSlipRatio : 0.10, 0.04, 0.25);

    // 1. Dynamic aero-compressed CG height (zero VehicleId branches!).
    const double RefDownforceN = 0.5 * AirDensityKgM3 * ClA * AeroRefSpeedMps * AeroRefSpeedMps;
    const double AeroWeightRatio = RefDownforceN / (Mass * GravityMps2);
    const double AeroCgDropM = FMath::Clamp(RefDownforceN / ReferenceHeaveStiffnessNPerM, 0.0, MaxAeroCgDropM);
    Out.DynamicCgHeightM = FMath::Max(MinCgHeightM, StaticCgH - AeroCgDropM);

    // 2. Yaw moment of inertia I_z & axle cornering stiffnesses C_f, C_r.
    Out.YawInertiaKgM2 = Mass * (YawGyrationWheelbaseCoeff * L * L + YawGyrationTrackCoeff * Track * Track);
    const double FrontAxleWeightN = Mass * GravityMps2 * FrontShare;
    const double RearAxleWeightN = Mass * GravityMps2 * RearShare;

    const double DerivedCf = GenericTireInitialSlopeFactor * Mu * FrontAxleWeightN / PeakAlpha;
    const double DerivedCr = GenericTireInitialSlopeFactor * Mu * RearAxleWeightN / PeakAlpha;
    Out.FrontCorneringStiffNPerRad = (In.FrontCorneringStiffNPerRad > 1000.0) ? In.FrontCorneringStiffNPerRad : DerivedCf;
    Out.RearCorneringStiffNPerRad = (In.RearCorneringStiffNPerRad > 1000.0) ? In.RearCorneringStiffNPerRad : DerivedCr;

    // 3. Transient lateral yaw & sprung-roll load-transfer time constant tau_lat [s].
    //    a = CG-to-front-axle = (1 - FrontShare) * L, b = CG-to-rear-axle = FrontShare * L.
    const double A = RearShare * L;
    const double B = FrontShare * L;
    const double YawStiffNmPerRad = FMath::Max(10000.0,
        Out.FrontCorneringStiffNPerRad * A * A + Out.RearCorneringStiffNPerRad * B * B);
    Out.YawTimeConstantS = FMath::Sqrt(Out.YawInertiaKgM2 / YawStiffNmPerRad);

    // Sprung roll natural lag scales with CG aspect ratio (h_cg / T) * sqrt(h_cg / g)
    // and inversely with aero-supporting suspension stiffness sqrt(0.25 + AeroWeightRatio).
    Out.RollTimeConstantS = (Out.DynamicCgHeightM / Track)
        * FMath::Sqrt(Out.DynamicCgHeightM / GravityMps2)
        / FMath::Sqrt(0.25 + AeroWeightRatio);
    Out.TransientLatTauS = FMath::Sqrt(
        Out.YawTimeConstantS * Out.YawTimeConstantS + Out.RollTimeConstantS * Out.RollTimeConstantS);

    // 4. Sustained ABS braking modulation efficiency eta_ABS (from hardware slip targets & valve rates).
    if (In.bAbsEnabled)
    {
        const double TargetSlip = FMath::Clamp(In.AbsTargetSlip, 0.03, 0.20);
        const double LowSlip = FMath::Clamp(In.AbsLowSlip, 0.02, TargetSlip);
        const double HighSlip = FMath::Clamp(In.AbsHighSlip, TargetSlip, 0.25);
        const double ApplyRate = FMath::Max(1.0, In.AbsApplyRatePerS);
        const double ReleaseRate = FMath::Max(1.0, In.AbsReleaseRatePerS);

        // Evaluate Pacejka MF6.2 longitudinal curve utilization at TargetSlip vs PeakKappa
        // including curvature factor E_x (negative E_x broadens the near-peak plateau accurately).
        const double PeakBx = FMath::Tan(0.5 * UE_DOUBLE_PI / NominalPacejkaCx) / PeakKappa;
        auto EvalSlipUtil = [PeakBx](double SlipVal) -> double
        {
            const double S = FMath::Max(0.01, SlipVal);
            const double X = PeakBx * S;
            const double Phi = X - NominalPacejkaEx * (X - FMath::Atan(X));
            return FMath::Clamp(FMath::Sin(NominalPacejkaCx * FMath::Atan(Phi)), 0.75, 1.0);
        };

        const double SlipUtilBase = EvalSlipUtil(TargetSlip);
        const double HighSpeedSlip = FMath::Max(0.03, TargetSlip - FMath::Max(0.0, In.AbsHighSpeedSlipReduction));
        const double SlipUtilHighV = EvalSlipUtil(HighSpeedSlip);

        const double ValveAsym = ReleaseRate / (ApplyRate + ReleaseRate);
        const double HalfBandNorm = 0.5 * (HighSlip - LowSlip) / PeakKappa;
        const double CycleEfficiency = FMath::Clamp(1.0 - AbsCyclingRippleCoeff * ValveAsym * HalfBandNorm, 0.88, 0.995);

        Out.AbsEfficiency = FMath::Clamp(SlipUtilBase * CycleEfficiency, 0.84, 0.99);
        Out.AbsHighSpeedSlipLoss = FMath::Clamp(1.0 - (SlipUtilHighV / FMath::Max(0.5, SlipUtilBase)), 0.0, 0.08);
    }
    else
    {
        Out.AbsEfficiency = 1.0;
        Out.AbsHighSpeedSlipLoss = 0.0;
    }

    // 5. Hydraulic brake anticipation baseline (tau_hyd + control pipeline + 0.5 * dt).
    const double HydTauS = FMath::Clamp(FMath::IsFinite(In.BrakeAttackTauS) ? In.BrakeAttackTauS : 0.030, 0.010, 0.120);
    Out.BrakeAnticipationBaseS = HydTauS + BrakeControlPipelineLagS + 0.5 * ControlTickPeriodS;

    // 6. Analytical bicycle-model understeer gradient K_us [rad / (m/s^2)].
    const double CfSec = FMath::Max(5000.0, WorkingSlipSecantFactor * Out.FrontCorneringStiffNPerRad);
    const double CrSec = FMath::Max(5000.0, WorkingSlipSecantFactor * Out.RearCorneringStiffNPerRad);
    const double MassFront = Mass * FrontShare;
    const double MassRear = Mass * RearShare;
    const double KusMech = (MassFront / CfSec) - (MassRear / CrSec);
    const double KusAero = UndersteerAeroCoupling * AeroWeightRatio * (MassFront / CfSec);
    const double KusSlip = UndersteerSlipCompliance * (PeakAlpha / (Mu * GravityMps2));
    Out.UndersteerGradientRadPerMps2 = FMath::Clamp(
        KusMech + KusAero + KusSlip,
        MinUndersteerGradientRadPerMps2,
        MaxUndersteerGradientRadPerMps2);

    // 7. Dynamic pure-pursuit preview horizon derived from wheelbase L and chassis yaw/roll bandwidth.
    Out.LookaheadTimeS = FMath::Clamp(0.28 + 1.35 * Out.TransientLatTauS, 0.32, 0.52);
    Out.MinLookaheadM = MinLookaheadWheelbaseMult * L;
    Out.MaxLookaheadM = MaxLookaheadWheelbaseMult * L;

    return Out;
}

double FTourAIPhysicsCalibrator::ComputeDnaTargetPaceOffsetFrac(const FDriverDNA& DNA)
{
    using namespace PhysicsCalibratorConstants;
    const double Brake = FMath::Clamp(FMath::IsFinite(DNA.BrakeAggression) ? DNA.BrakeAggression : DnaBalancedBrakeRef, 0.0, 1.0);
    const double Bold = FMath::Clamp(FMath::IsFinite(DNA.RacecraftBoldness) ? DNA.RacecraftBoldness : DnaBalancedBoldRef, 0.0, 1.0);
    const double Tire = FMath::Clamp(FMath::IsFinite(DNA.TireManagement) ? DNA.TireManagement : DnaBalancedTireRef, 0.0, 1.0);

    const double AttackDrive = DnaPaceBrakeWeight * (Brake - DnaBalancedBrakeRef)
                             + DnaPaceBoldWeight * (Bold - DnaBalancedBoldRef)
                             + DnaPaceTireWeight * (Tire - DnaBalancedTireRef);
    if (AttackDrive >= 0.0)
    {
        return -FMath::Min(DnaPaceMaxFastFrac, DnaPaceFastSpanScale * AttackDrive);
    }
    return FMath::Min(DnaPaceMaxConserveFrac, DnaPaceConserveSpanScale * (-AttackDrive));
}

double FTourAIPhysicsCalibrator::IntegrateSpeedProfileLapTimeS(
    const TArray<FVector2D>& LinePointsM,
    const TArray<double>& SpeedMps)
{
    const int32 N = LinePointsM.Num();
    if (N < 3 || SpeedMps.Num() != N) return 0.0;
    double LapS = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const int32 Next = (I + 1) % N;
        const double SegM = (LinePointsM[Next] - LinePointsM[I]).Size();
        const double VAvg = FMath::Max(5.0, 0.5 * (SpeedMps[I] + SpeedMps[Next]));
        LapS += SegM / VAvg;
    }
    return LapS;
}

double FTourAIPhysicsCalibrator::IntegratePlanLapTimeS(const TourBrakePlanner::FRouteBrakePlan& Plan)
{
    const int32 N = Plan.Samples.Num();
    if (N < 3) return 0.0;
    double LapS = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const int32 Next = (I + 1) % N;
        const double SegM = (Plan.Samples[Next].PointM - Plan.Samples[I].PointM).Size();
        const double VAvg = FMath::Max(5.0, 0.5 * (Plan.Samples[I].TargetSpeedMps + Plan.Samples[Next].TargetSpeedMps));
        LapS += SegM / VAvg;
    }
    return LapS;
}

FIsoPaceSolveResult FTourAIPhysicsCalibrator::SolveIsoPaceTrimBrent(
    double TargetLapTimeS,
    TFunctionRef<double(double)> EvalLapTimeS,
    double MinTrim,
    double MaxTrim,
    double ToleranceS,
    int32 MaxIterations)
{
    FIsoPaceSolveResult Out;
    Out.TargetLapTimeS = TargetLapTimeS;

    const double LoBound = FMath::Min(MinTrim, MaxTrim);
    const double HiBound = FMath::Max(MinTrim, MaxTrim);
    const double TolS = FMath::Max(1.e-4, ToleranceS);
    const int32 MaxIters = FMath::Clamp(MaxIterations, 1, 24);

    // 1. Evaluate nominal trim = 1.0 first (common fast path when already within tolerance).
    const double InitTrim = FMath::Clamp(1.0, LoBound, HiBound);
    const double TInit = EvalLapTimeS(InitTrim);
    const double FInit = TInit - TargetLapTimeS;
    Out.UtilizationTrim = InitTrim;
    Out.SolvedLapTimeS = TInit;
    Out.ResidualS = FInit;
    Out.IterationsUsed = 1;
    if (!FMath::IsFinite(TInit) || FMath::Abs(FInit) <= TolS || (HiBound - LoBound) < 1.e-6)
    {
        Out.bConverged = FMath::IsFinite(TInit) && FMath::Abs(FInit) <= TolS;
        return Out;
    }

    // 2. Establish a tight monotone bracket [A, B]:
    //    For decreasing f(x) (utilization trim), FInit > 0 searches [InitTrim, HiBound] and FInit < 0 searches [LoBound, InitTrim].
    //    If that endpoint coincides with InitTrim (e.g. increasing f(x) starting at HiBound = 1.0), automatically
    //    bracket against the opposite endpoint so Brent handles both monotone directions cleanly!
    double A = InitTrim;
    double Fa = FInit;
    double B = (FInit > 0.0) ? HiBound : LoBound;
    if (FMath::Abs(B - A) < 1.e-6)
    {
        B = (FMath::Abs(A - HiBound) < 1.e-6) ? LoBound : HiBound;
    }
    double Fb = EvalLapTimeS(B) - TargetLapTimeS;
    ++Out.IterationsUsed;

    if (FMath::Abs(Fb) < FMath::Abs(Out.ResidualS))
    {
        Out.UtilizationTrim = B;
        Out.SolvedLapTimeS = TargetLapTimeS + Fb;
        Out.ResidualS = Fb;
    }

    // If root lies strictly outside [LoBound, HiBound] (physical grip floor/ceiling reached),
    // return the closest boundary cleanly without exceeding physical tire limits.
    if ((Fa > 0.0 && Fb > 0.0) || (Fa < 0.0 && Fb < 0.0))
    {
        Out.bConverged = FMath::Abs(Out.ResidualS) <= TolS;
        return Out;
    }

    // 3. Standard Brent's method (inverse quadratic interpolation + secant + bisection safeguard).
    double C = A;
    double Fc = Fa;
    double D = B - A;
    double E = D;
    constexpr double EpsX = 1.e-5;

    for (int32 Iter = Out.IterationsUsed; Iter < MaxIters; ++Iter)
    {
        if ((Fb > 0.0 && Fc > 0.0) || (Fb < 0.0 && Fc < 0.0))
        {
            C = A;
            Fc = Fa;
            D = B - A;
            E = D;
        }
        if (FMath::Abs(Fc) < FMath::Abs(Fb))
        {
            A = B; B = C; C = A;
            Fa = Fb; Fb = Fc; Fc = Fa;
        }

        const double TolX = 2.0 * EpsX * FMath::Abs(B) + 0.5 * EpsX;
        const double Mid = 0.5 * (C - B);

        Out.UtilizationTrim = B;
        Out.SolvedLapTimeS = TargetLapTimeS + Fb;
        Out.ResidualS = Fb;

        if (FMath::Abs(Fb) <= TolS || FMath::Abs(Mid) <= TolX)
        {
            Out.bConverged = true;
            return Out;
        }

        if (FMath::Abs(E) >= TolX && FMath::Abs(Fa) > FMath::Abs(Fb))
        {
            const double S = Fb / Fa;
            double P = 0.0;
            double Q = 1.0;
            if (FMath::IsNearlyEqual(A, C, 1.e-12))
            {
                // Secant interpolation
                P = 2.0 * Mid * S;
                Q = 1.0 - S;
            }
            else
            {
                // Inverse quadratic interpolation
                const double R1 = Fa / Fc;
                const double R2 = Fb / Fc;
                P = S * (2.0 * Mid * R1 * (R1 - R2) - (B - A) * (R2 - 1.0));
                Q = (R1 - 1.0) * (R2 - 1.0) * (S - 1.0);
            }
            if (P > 0.0) Q = -Q;
            P = FMath::Abs(P);
            const double Cond1 = 3.0 * Mid * Q - FMath::Abs(TolX * Q);
            const double Cond2 = FMath::Abs(E * Q);
            if (2.0 * P < FMath::Min(Cond1, Cond2))
            {
                E = D;
                D = P / Q;
            }
            else
            {
                D = Mid;
                E = D;
            }
        }
        else
        {
            D = Mid;
            E = D;
        }

        A = B;
        Fa = Fb;
        if (FMath::Abs(D) > TolX)
            B += D;
        else
            B += (Mid > 0.0) ? TolX : -TolX;

        B = FMath::Clamp(B, LoBound, HiBound);
        Fb = EvalLapTimeS(B) - TargetLapTimeS;
        ++Out.IterationsUsed;
    }

    if (FMath::Abs(Fb) < FMath::Abs(Out.ResidualS))
    {
        Out.UtilizationTrim = B;
        Out.SolvedLapTimeS = TargetLapTimeS + Fb;
        Out.ResidualS = Fb;
    }
    Out.bConverged = FMath::Abs(Out.ResidualS) <= TolS;
    return Out;
}
}
