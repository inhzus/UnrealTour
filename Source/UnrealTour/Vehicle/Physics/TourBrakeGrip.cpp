#include "TourBrakeGrip.h"

namespace TourBrakeGrip
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double Smooth01(double X)
{
    const double C = FMath::Clamp(X, 0., 1.);
    return C * C * (3. - 2. * C);
}
}

FCompoundSpec FCompoundSpec::RoadPS4S()
{
    FCompoundSpec C;
    C.DryMu = 1.22;
    C.WetMu = .92;
    C.KerbMu = 1.08;
    C.GrassMu = .50;
    C.GravelMu = .60;
    C.LoadRefN = 6000.;
    C.LoadSlope = .08;
    C.LoadClampMin = .72;
    C.LoadClampMax = 1.10;
    C.WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
    C.bFullWetCompound = false;
    return C;
}

FCompoundSpec FCompoundSpec::RaceSlickGT3()
{
    FCompoundSpec C;
    // Scale the whole surface table by 1.44/1.22 so relative wet/kerb/grass
    // behaviour is preserved while dry grip rises 18 %.
    const double S = 1.44 / 1.22;
    C.DryMu = 1.44;
    C.WetMu = .92 * S;
    C.KerbMu = 1.08 * S;
    C.GrassMu = .50 * S;
    C.GravelMu = .60 * S;
    C.LoadRefN = 6600.;
    C.LoadSlope = .06;
    C.LoadClampMin = .74;
    C.LoadClampMax = 1.08;
    C.PeakSlipRatio = .10;
    C.RelaxLongM = .03;
    C.RelaxLatM = .24;
    C.RollingCrr = .013;
    C.BrakeMuScale = 1.;
    C.CornerMuScale = 1.;
    // SU7 Ultra active-mode compound uses road-sport grooved drainage (PS4S / Trofeo RS).
    C.WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
    C.bFullWetCompound = false;
    return C;
}

FCompoundSpec FCompoundSpec::PirelliDheGT3()
{
    // [Real/Estimated] Pirelli P Zero DHE FIA GT3 dry racing slick (305/645-18 F,
    // 325/705-18 R) on rubbered-in Silverstone circuit asphalt.
    // Separate from RaceSlickGT3() (DryMu 1.44, retained exclusively for Xiaomi
    // SU7 Ultra active-mode calibration).
    // Estimated dry peak and load slope, co-fitted to the Step 10 braking
    // distances and aero-assisted sweeper targets. See Step10 for provenance.
    // - KerbMu (1.30): dry painted FIA circuit kerb (~82% of rubbered-in asphalt;
    //   softer slick rubber grips better than street PS4S 1.08 on dry kerbs, but
    //   painted/ribbed kerb surface remains well below rubbered-in asphalt).
    // - WetMu (0.78): un-grooved dry racing slick on wet asphalt — physically
    //   below grooved road PS4S (0.92) and WetIntermediate (1.20) because zero
    //   tread grooves cannot evacuate water film.
    // - GravelMu (0.58): loose FIA circuit gravel trap — governed by loose-stone
    //   bed shear rather than rubber adhesion, slightly below treaded road (0.60).
    // - GrassMu (0.46): circuit grass verge — treadless slick has no tread blocks
    //   to bite turf, slightly below treaded road (0.50).
    static constexpr double PirelliDheDryMu = 1.58;          // dimensionless, rubbered-in track slick peak mu
    static constexpr double PirelliDheWetMu = 0.78;          // dimensionless, un-grooved dry slick on wet asphalt
    static constexpr double PirelliDheKerbMu = 1.30;         // dimensionless, dry painted FIA kerb mu
    static constexpr double PirelliDheGrassMu = 0.46;        // dimensionless, treadless slick on grass verge
    static constexpr double PirelliDheGravelMu = 0.58;       // dimensionless, treadless slick on loose gravel
    static constexpr double PirelliDheLoadRefN = 3200.;      // N, avg static GT3 wheel load (1300 kg * 9.81 / 4 = 3188 N)
    static constexpr double PirelliDheLoadSlope = 0.104;     // dimensionless, race-slick load sensitivity (-pDy2 ~0.104)
    static constexpr double PirelliDheLoadClampMin = 0.74;   // dimensionless, heavy-load sensitivity floor
    static constexpr double PirelliDheLoadClampMax = 1.04;   // dimensionless, light-load sensitivity ceiling (unloaded slick)
    static constexpr double PirelliDhePeakSlipRatio = 0.10;  // dimensionless, longitudinal peak slip ratio
    static constexpr double PirelliDheRelaxLongM = 0.03;     // m, stiff race-slick longitudinal relaxation length
    static constexpr double PirelliDheRelaxLatM = 0.24;      // m, stiff race-slick lateral relaxation length
    static constexpr double PirelliDheRollingCrr = 0.013;    // dimensionless, slick rolling resistance coefficient

    FCompoundSpec C;
    C.DryMu = PirelliDheDryMu;
    C.WetMu = PirelliDheWetMu;
    C.KerbMu = PirelliDheKerbMu;
    C.GrassMu = PirelliDheGrassMu;
    C.GravelMu = PirelliDheGravelMu;
    C.LoadRefN = PirelliDheLoadRefN;
    C.LoadSlope = PirelliDheLoadSlope;
    C.LoadClampMin = PirelliDheLoadClampMin;
    C.LoadClampMax = PirelliDheLoadClampMax;
    C.PeakSlipRatio = PirelliDhePeakSlipRatio;
    C.RelaxLongM = PirelliDheRelaxLongM;
    C.RelaxLatM = PirelliDheRelaxLatM;
    C.RollingCrr = PirelliDheRollingCrr;
    C.BrakeMuScale = 1.;
    C.CornerMuScale = 1.;
    C.WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
    C.bFullWetCompound = false;
    return C;
}

FCompoundSpec FCompoundSpec::PirelliWhbGT3()
{
    // [Real] Pirelli P Zero WHB FIA GT3 Full-Wet tire (32% tread void ratio, 6.5 mm grooves,
    // 2.40 mm macro+groove drain threshold, +0.10 bar hot pressure 196 kPa, 45-75 C window):
    // - DryMu (1.26): ~20% lower dry peak than DHE slick (1.58) due to 32% void-ratio blocks.
    // - WetMu (1.14): soft high-silica wet rubber maintains 1.12-1.18 mu on 0.5 mm wet asphalt.
    // - RollingCrr (0.017): +31% tread-block compression hysteresis -> rapid overheating on dry line.
    static constexpr double PirelliWhbDryMu = 1.26;          // dimensionless [Real] Pirelli GTWC WHB dry peak mu
    static constexpr double PirelliWhbWetMu = 1.14;          // dimensionless [Real] Pirelli GTWC WHB 0.5 mm wet-film mu
    static constexpr double PirelliWhbKerbMu = 1.06;         // dimensionless [Real/Estimated] dry painted kerb mu
    static constexpr double PirelliWhbGrassMu = 0.54;        // dimensionless [Real/Estimated] 6.5 mm tread blocks on grass
    static constexpr double PirelliWhbGravelMu = 0.64;       // dimensionless [Real/Estimated] 6.5 mm tread blocks on gravel
    static constexpr double PirelliWhbLoadRefN = 3200.;      // N [Real] avg static GT3 corner load
    static constexpr double PirelliWhbLoadSlope = 0.095;     // dimensionless [Real/Estimated] wet-block load sensitivity
    static constexpr double PirelliWhbLoadClampMin = 0.74;   // dimensionless
    static constexpr double PirelliWhbLoadClampMax = 1.04;   // dimensionless
    static constexpr double PirelliWhbPeakSlipRatio = 0.115; // dimensionless [Real/Estimated] softer block longitudinal peak
    static constexpr double PirelliWhbRelaxLongM = 0.045;    // m [Real/Estimated] taller tread block longitudinal compliance
    static constexpr double PirelliWhbRelaxLatM = 0.34;      // m [Real/Estimated] taller tread block lateral compliance
    static constexpr double PirelliWhbRollingCrr = 0.017;    // dimensionless [Real] +31% hysteresis rolling resistance

    FCompoundSpec C;
    C.DryMu = PirelliWhbDryMu;
    C.WetMu = PirelliWhbWetMu;
    C.KerbMu = PirelliWhbKerbMu;
    C.GrassMu = PirelliWhbGrassMu;
    C.GravelMu = PirelliWhbGravelMu;
    C.LoadRefN = PirelliWhbLoadRefN;
    C.LoadSlope = PirelliWhbLoadSlope;
    C.LoadClampMin = PirelliWhbLoadClampMin;
    C.LoadClampMax = PirelliWhbLoadClampMax;
    C.PeakSlipRatio = PirelliWhbPeakSlipRatio;
    C.RelaxLongM = PirelliWhbRelaxLongM;
    C.RelaxLatM = PirelliWhbRelaxLatM;
    C.RollingCrr = PirelliWhbRollingCrr;
    C.BrakeMuScale = 1.;
    C.CornerMuScale = 1.;
    C.WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::Gt3FullWet();
    C.bFullWetCompound = true;
    return C;
}

FCompoundSpec FCompoundSpec::WetIntermediate()
{
    FCompoundSpec C = RaceSlickGT3();
    C.DryMu = 1.32;
    C.WetMu = 1.20;
    C.KerbMu = 1.18;
    C.GrassMu = .52;
    C.GravelMu = .62;
    C.LoadRefN = 6400.;
    C.LoadSlope = .07;
    C.WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::Gt3FullWet();
    C.bFullWetCompound = true;
    return C;
}

FCompoundSpec FCompoundSpec::EnduranceSlick()
{
    FCompoundSpec C = RaceSlickGT3();
    C.DryMu = 1.38;
    C.LoadRefN = 6500.;
    C.LoadSlope = .065;
    C.WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
    C.bFullWetCompound = false;
    return C;
}

FLaunchEnvelopeSpec FLaunchEnvelopeSpec::Default()
{
    FLaunchEnvelopeSpec S;
    S.bEnabled = true;
    S.RoadMu = 1.22;
    S.RoadLoadRefN = 6000.;
    S.RoadLoadSlope = .08;
    S.LowSpeedScale = .84;
    S.TractionGain = 1.02;
    S.BlendStartMps = 27.;
    S.BlendEndMps = 36.;
    return S;
}

void ApplyCompound(const FCompoundSpec& Compound, TourTire::FParams& Params)
{
    Params.SurfaceMu[0] = FMath::Max(.1, FiniteOr(Compound.DryMu, 1.22));
    Params.SurfaceMu[1] = FMath::Max(.1, FiniteOr(Compound.WetMu, .92));
    Params.SurfaceMu[2] = FMath::Max(.1, FiniteOr(Compound.KerbMu, 1.08));
    Params.SurfaceMu[3] = FMath::Max(.05, FiniteOr(Compound.GrassMu, .50));
    Params.SurfaceMu[4] = FMath::Max(.05, FiniteOr(Compound.GravelMu, .60));
    Params.SurfaceMu[5] = Params.SurfaceMu[0] * TourTire::PavedRunoffMuFraction;
    Params.SurfaceMu[6] = Params.SurfaceMu[0] * TourTire::PaintedLineMuFraction;
    Params.SurfaceRolling[0] = FMath::Max(.005, FiniteOr(Compound.RollingCrr, .013));
    Params.LoadRefN = FMath::Max(500., FiniteOr(Compound.LoadRefN, 6000.));
    Params.LoadSlope = FMath::Max(0., FiniteOr(Compound.LoadSlope, .08));
    Params.LoadClampMin = FMath::Clamp(FiniteOr(Compound.LoadClampMin, .72), .2, 1.);
    Params.LoadClampMax = FMath::Clamp(FiniteOr(Compound.LoadClampMax, 1.10), .5, 1.5);
    Params.PeakSlipRatio = FMath::Max(.02, FiniteOr(Compound.PeakSlipRatio, .10));
    Params.RelaxLongM = FMath::Max(0., FiniteOr(Compound.RelaxLongM, .03));
    Params.RelaxLatM = FMath::Max(0., FiniteOr(Compound.RelaxLatM, .26));
}

double GripAtLoad(double LoadN, double MuSurface, double LoadRefN, double LoadSlope,
    double ClampMin, double ClampMax)
{
    const double Load = FiniteOr(LoadN, 0.);
    const double Mu = FiniteOr(MuSurface, 0.);
    if (!(Load > 0.) || !(Mu > 0.)) return 0.;
    const double Ref = FMath::Max(1., FiniteOr(LoadRefN, 6000.));
    const double Scale = FMath::Clamp(1. - FMath::Max(0., FiniteOr(LoadSlope, .08)) * (Load / Ref - 1.),
        ClampMin, ClampMax);
    return Load * Mu * Scale;
}

double AxleCapacityN(const FCompoundSpec& Compound, double FrontLoadN, double RearLoadN,
    double& OutFrontN, double& OutRearN)
{
    OutFrontN = GripAtLoad(FrontLoadN, Compound.DryMu, Compound.LoadRefN, Compound.LoadSlope,
        Compound.LoadClampMin, Compound.LoadClampMax) * Compound.BrakeMuScale;
    OutRearN = GripAtLoad(RearLoadN, Compound.DryMu, Compound.LoadRefN, Compound.LoadSlope,
        Compound.LoadClampMin, Compound.LoadClampMax) * Compound.BrakeMuScale;
    return OutFrontN + OutRearN;
}

double WeightTransferN(double MassKg, double DecelG, double CgHeightM, double WheelbaseM)
{
    const double M = FMath::Max(0., FiniteOr(MassKg, 0.));
    const double Wb = FMath::Max(.5, FiniteOr(WheelbaseM, 3.));
    const double H = FMath::Clamp(FiniteOr(CgHeightM, .45), .05, 1.5);
    return M * 9.81 * FMath::Max(0., FiniteOr(DecelG, 0.)) * H / Wb;
}

double MaxDecelG(double Mu, double LoadRefN, double LoadSlope, double MassKg,
    double DownforceN, double DragN, double Crr)
{
    const double M = FMath::Max(1., FiniteOr(MassKg, 2435.));
    const double W = M * 9.81;
    const double Down = FMath::Max(0., FiniteOr(DownforceN, 0.));
    const double Drag = FMath::Max(0., FiniteOr(DragN, 0.));
    const double N = W + Down;
    const double MuEff = FMath::Max(.05, FiniteOr(Mu, 1.));
    // Symmetric front/rear load split approximation for a straight stop.
    const double GripFactor = FMath::Clamp(1. - FMath::Max(0., FiniteOr(LoadSlope, .08)) *
        ((N * .5) / FMath::Max(1., FiniteOr(LoadRefN, 6000.)) - 1.), .3, 1.2);
    const double Tire = N * MuEff * GripFactor;
    return (Tire + Drag + FMath::Max(0., FiniteOr(Crr, .013)) * N) / (M * 9.81);
}

double LaunchEnvelopeScale(double SpeedMps, const FLaunchEnvelopeSpec& Spec)
{
    if (!Spec.bEnabled) return 1.;
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Start = FMath::Max(1., FiniteOr(Spec.BlendStartMps, 42.));
    const double End = FMath::Max(Start + 1., FiniteOr(Spec.BlendEndMps, 64.));
    const double Blend = Smooth01((V - Start) / (End - Start));
    const double Low = FMath::Clamp(FiniteOr(Spec.LowSpeedScale, .84), .3, 1.);
    return FMath::Clamp(FMath::Lerp(Low, 1., Blend), .2, 1.);
}

double RequiredDecelG(double V0Mps, double V1Mps, double DistanceM)
{
    const double D = FMath::Max(1e-6, FiniteOr(DistanceM, 1.));
    const double V0 = FMath::Max(0., FiniteOr(V0Mps, 0.));
    const double V1 = FMath::Clamp(FiniteOr(V1Mps, 0.), 0., V0);
    return (V0 * V0 - V1 * V1) / (2. * D) / 9.81;
}

double ConstantDecelDistanceM(double V0Mps, double V1Mps, double DecelG)
{
    const double G = FMath::Max(.05, FiniteOr(DecelG, 1.));
    const double V0 = FMath::Max(0., FiniteOr(V0Mps, 0.));
    const double V1 = FMath::Clamp(FiniteOr(V1Mps, 0.), 0., V0);
    return (V0 * V0 - V1 * V1) / (2. * G * 9.81);
}

double EstimatedStopDistanceM(double V0Mps, double V1Mps, double Mu, double LoadRefN,
    double LoadSlope, double TotalClA, double TotalCdA, double MassKg,
    double DownforceFrontShare, double Crr, double CgHeightM)
{
    const double Mass = FMath::Max(100., FiniteOr(MassKg, 2435.));
    const double V1 = FMath::Max(0.01, FiniteOr(V1Mps, 0.));
    double V = FMath::Max(V1, FiniteOr(V0Mps, 0.));
    if (!(V > V1)) return 0.;
    const double Dt = 1. / 120.;
    double X = 0.;
    for (int32 Step = 0; Step < 120 * 30 && V > V1; ++Step)
    {
        const double Q = .5 * 1.225 * V * V;
        const double Down = Q * FMath::Max(0., FiniteOr(TotalClA, .48));
        const double Drag = Q * FMath::Max(0., FiniteOr(TotalCdA, .72));
        const double Share = FMath::Clamp(FiniteOr(DownforceFrontShare, .44), .2, .8);
        // Fixed-point acceleration iteration including load transfer.
        double A = 10.;
        for (int32 It = 0; It < 12; ++It)
        {
            const double Transfer = Mass * A * FMath::Clamp(FiniteOr(CgHeightM, .45), .05, 1.5) / 3.;
            const double Nf = FMath::Max(1., .40 * Mass * 9.81 + Share * Down + Transfer);
            const double Nr = FMath::Max(1., .60 * Mass * 9.81 + (1. - Share) * Down - Transfer);
            const double Ff = GripAtLoad(Nf * .5, Mu, LoadRefN, LoadSlope, .72, 1.10) * 2.;
            const double Fr = GripAtLoad(Nr * .5, Mu, LoadRefN, LoadSlope, .72, 1.10) * 2.;
            A = (Ff + Fr + Drag + FMath::Max(0., Crr) * (Nf + Nr)) / Mass;
        }
        const double NewV = FMath::Max(V1, V - A * Dt);
        X += .5 * (V + NewV) * Dt;
        V = NewV;
    }
    return X;
}
}
