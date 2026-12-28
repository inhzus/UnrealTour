#pragma once
#include "CoreMinimal.h"
#include "TourTire.h"
#include "TourWetPhysics.h"

// Tire compound and traction-envelope coordination for the braking overhaul.
//
// The GT3 race compound raises dry braking/cornering grip (mu 1.44, lower load
// sensitivity) while the launch envelope keeps forward drive on the calibrated
// 0-400 m road-tyre curve so straight-line calibration (0-100 2.388 s, 400 m
// 9.245 s, top speed 361.8 km/h) is preserved. All functions are pure SI.
namespace TourBrakeGrip
{
    struct FCompoundSpec
    {
        double DryMu = 1.22;
        double WetMu = .92;
        double KerbMu = 1.08;
        double GrassMu = .50;
        double GravelMu = .60;
        double LoadRefN = 6000.;
        double LoadSlope = .08;
        double LoadClampMin = .72;
        double LoadClampMax = 1.10;
        double PeakSlipRatio = .10;
        double RelaxLongM = .03;
        double RelaxLatM = .26;
        double RollingCrr = .013;
        double BrakeMuScale = 1.;
        double CornerMuScale = 1.;
        // Wave 1B: Physical tread drainage geometry & full-wet compound tag (pure SI, shared with TourWetPhysics).
        TourWetPhysics::FTireWetDrainSpec WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
        bool bFullWetCompound = false;

        static FCompoundSpec RoadPS4S();
        static FCompoundSpec RaceSlickGT3();
        static FCompoundSpec PirelliDheGT3();
        static FCompoundSpec PirelliWhbGT3();
        static FCompoundSpec WetIntermediate();
        static FCompoundSpec EnduranceSlick();
    };

    struct FLaunchEnvelopeSpec
    {
        bool bEnabled = true;
        double RoadMu = 1.22;
        double RoadLoadRefN = 6000.;
        double RoadLoadSlope = .08;
        double LowSpeedScale = .84;
        double TractionGain = 1.02; // fine calibration of the launch traction cap
        double BlendStartMps = 27.;
        double BlendEndMps = 36.;
        static FLaunchEnvelopeSpec Default();
    };

    void ApplyCompound(const FCompoundSpec& Compound, TourTire::FParams& Params);
    double GripAtLoad(double LoadN, double MuSurface, double LoadRefN, double LoadSlope,
        double ClampMin = .72, double ClampMax = 1.10);
    double AxleCapacityN(const FCompoundSpec& Compound, double FrontLoadN, double RearLoadN,
        double& OutFrontN, double& OutRearN);
    double WeightTransferN(double MassKg, double DecelG, double CgHeightM, double WheelbaseM);
    double MaxDecelG(double Mu, double LoadRefN, double LoadSlope, double MassKg,
        double DownforceN, double DragN, double Crr);
    double LaunchEnvelopeScale(double SpeedMps, const FLaunchEnvelopeSpec& Spec = FLaunchEnvelopeSpec::Default());
    double EstimatedStopDistanceM(double V0Mps, double V1Mps, double Mu, double LoadRefN,
        double LoadSlope, double TotalClA, double TotalCdA, double MassKg,
        double DownforceFrontShare = .44, double Crr = .013, double CgHeightM = .45);
    double RequiredDecelG(double V0Mps, double V1Mps, double DistanceM);
    double ConstantDecelDistanceM(double V0Mps, double V1Mps, double DecelG);
}
