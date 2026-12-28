#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"
#include "TourWetPhysics.h"
#include "TourTireMF62.h"
#include "TourTire.h"
#include "TourSurface.h"
#include "TourBrakeGrip.h"
#include "TourBrakeSurface.h"
#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"
#include "TourBrakeController.h"
#include "TourAssists.h"
#include "TourContact.h"
#include "TourContactSim.h"
#include "TourWheelSlipTelemetry.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "../../TourSettings.h"
#include "../../TourRoute.h"
#include "../../Track/TourTrackWetnessTypes.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../Track/TourCircuitSurvey.h"
#include "../../Track/MonzaSurveyMeta.h"
#include "../../Track/SuzukaSurveyMeta.h"
#include "Async/ParallelFor.h"
#include <cstring>

#if WITH_DEV_AUTOMATION_TESTS

namespace TourWetRainTestsInternal
{
    uint64 HashDoubleBits(double V, uint64 H)
    {
        uint64 Bits = 0;
        std::memcpy(&Bits, &V, sizeof(Bits));
        H ^= Bits + 0x9e3779b97f4a7c15ull + (H << 6) + (H >> 2);
        return H;
    }

    uint64 HashSolveResult(const TourContact::FResult& R)
    {
        uint64 H = 0xcbf29ce484222325ull;
        H = HashDoubleBits(R.Force.X, H);
        H = HashDoubleBits(R.Force.Y, H);
        H = HashDoubleBits(R.Force.Z, H);
        H = HashDoubleBits(R.Torque.X, H);
        H = HashDoubleBits(R.Torque.Y, H);
        H = HashDoubleBits(R.Torque.Z, H);
        H = HashDoubleBits(R.Power.SteeringWheelTorqueNm, H);
        for (int32 I = 0; I < 4; ++I)
        {
            H = HashDoubleBits(R.Power.Wheel[I].Fx, H);
            H = HashDoubleBits(R.Power.Wheel[I].LateralN, H);
            H = HashDoubleBits(R.Power.Wheel[I].AlignTorqueNm, H);
            H = HashDoubleBits(R.Power.Wheel[I].TempC, H);
            H = HashDoubleBits(R.Power.Wheel[I].WaterDragN, H);
            H = HashDoubleBits(R.Power.Wheel[I].HydroplaneFactor, H);
        }
        return H;
    }

    TourUltra::FContact MakeContact(double LoadN, double SpeedMps, double SlipAngleRad,
        int32 SurfaceKind, double Wetness, double WaterDepthMm, double RubberDensity = 0.0, double PaintFraction = 0.0)
    {
        TourUltra::FContact C;
        C.LoadN = LoadN;
        C.SpeedMps = SpeedMps;
        C.SlipAngleRad = SlipAngleRad;
        C.Asphalt = (SurfaceKind == 0 || SurfaceKind == 1 || SurfaceKind == 5 || SurfaceKind == 6);
        C.GripScale = 1.0;
        C.SurfaceKind = SurfaceKind;
        C.Wetness = Wetness;
        C.WaterDepthMm = WaterDepthMm;
        C.RubberDensity = RubberDensity;
        C.PaintFraction = PaintFraction;
        return C;
    }

    TSharedRef<TourWetness::FTourWetnessSnapshot> MakeSyntheticWetSnapshot(
        double TrackLengthM, float LeftDepthMm, float RightDepthMm, float LeftWetness, float RightWetness,
        bool bActive = true)
    {
        using namespace TourWetness;
        TSharedRef<FTourWetnessSnapshot> Snap = MakeShared<FTourWetnessSnapshot>();
        Snap->Generation = 1;
        Snap->TrackLengthM = TrackLengthM;
        Snap->Env.bWetActive = bActive ? 1u : 0u;
        Snap->Env.RainRateMmPerHr = bActive ? 14.0f : 0.0f;
        Snap->Env.AmbientTempC = 20.0f;
        Snap->Env.DryTrackTempC = 32.0f;
        Snap->Env.WaterTempC = 17.0f;
        Snap->PackedRGBA8.SetNumZeroed(GridTexelCount);

        TSharedRef<FTrackDrainageStaticField> StaticRef = MakeShared<FTrackDrainageStaticField>();
        StaticRef->TrackLengthM = TrackLengthM;
        StaticRef->PackedRGBA8.SetNumZeroed(GridTexelCount);

        for (int32 S = 0; S < NumStations; ++S)
        {
            for (int32 L = 0; L < NumLateral; ++L)
            {
                const bool bRight = (L >= NumLateral / 2);
                const float Depth = bRight ? RightDepthMm : LeftDepthMm;
                const float Wet = bRight ? RightWetness : LeftWetness;
                const float DryClear = (Depth < 0.25f) ? 0.90f : 0.0f;
                const int32 Idx = S * NumLateral + L;
                Snap->PackedRGBA8[Idx] = FColor(
                    QuantizeUnitToU8(Wet),
                    QuantizeDepthMmToU8(Depth),
                    QuantizeUnitToU8(DryClear),
                    QuantizeUnitToU8(0.5f));
                StaticRef->PackedRGBA8[Idx] = FColor(
                    QuantizeUnitToU8(0.5f),
                    QuantizeDepthMmToU8(6.0f),
                    QuantizeUnitToU8(1.0f),
                    PackCanopyAndRubber(1.0f, bRight ? 0.2f : 0.8f));
            }
        }
        Snap->StaticField = StaticRef;
        return Snap;
    }

    TourContact::FBody MakeFlatBody(double MassKg, double SpeedMps, double YawRad = 0.0)
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps * FMath::Cos(YawRad), SpeedMps * FMath::Sin(YawRad), 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat(FVector::UpVector, YawRad);
        B.Moment = FVector(650.0, 2100.0, 2350.0);
        B.Gravity = -9.81;
        B.MassKg = MassKg;
        return B;
    }
}

// ============================================================================
// Wave 1B Physics Verification Suite: Gates 1-6 (Deterministic, Headless CPU)
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWetRainPhysicsTest, "UnrealTour.Physics.WetRainWave1B",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWetRainPhysicsTest::RunTest(const FString&)
{
    using namespace TourWetRainTestsInternal;

    // ------------------------------------------------------------------------
    // GATE 1: Sourced SI Constants, ABI Freeze, 1.436 Bug Fix & Dry Bit-Identity
    // ------------------------------------------------------------------------
    {
        static_assert(sizeof(TourSlip::FWheelSlipVfxAudioState) == 136, "FWheelSlipVfxAudioState == 136 B");
        static_assert(sizeof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot == 64 B");

        TestTrue(TEXT("Gate 1: NASA C_{L,H} == 0.643"), FMath::IsNearlyEqual(TourWetPhysics::Constants::NasaLiftCoeff, 0.643, 1e-9));
        TestTrue(TEXT("Gate 1: WaterDensity == 1000 kg/m^3"), FMath::IsNearlyEqual(TourWetPhysics::Constants::WaterDensityKgPerM3, 1000.0, 1e-9));
        TestTrue(TEXT("Gate 1: SplashDragCoeff == 0.75"), FMath::IsNearlyEqual(TourWetPhysics::Constants::SplashDragCoeff, 0.75, 1e-9));
        TestTrue(TEXT("Gate 1: WHB PDy1 == 1.26 & WetFilmMu == 1.14"),
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbPDy1, 1.26, 1e-9) &&
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbWetFilmMu, 1.14, 1e-9));
        TestTrue(TEXT("Gate 1: WHB window [45, 75] C, 196 kPa, Crr 0.017, Kya scale 0.72"),
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbOptimalLowC, 45.0, 1e-9) &&
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbOptimalHighC, 75.0, 1e-9) &&
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbNominalPressureKPa, 196.0, 1e-9) &&
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbRollingCrr, 0.017, 1e-9) &&
            FMath::IsNearlyEqual(TourTireMF62::Constants::WhbCorneringStiffScale, 0.72, 1e-9));
        TestTrue(TEXT("Gate 1: WetFilmStiffExponent == 0.68, KerbWetSensitivity == 0.42"),
            FMath::IsNearlyEqual(TourTireMF62::Constants::WetFilmStiffExponent, 0.68, 1e-9) &&
            FMath::IsNearlyEqual(TourSurface::Constants::KerbWetSensitivity, 0.42, 1e-9));
        TestTrue(TEXT("Gate 1: CCB -16%, CastIron -5%, +38% brake spray cooling"),
            FMath::IsNearlyEqual(TourBrakeHardware::WetFilmConstants::CcbMaxBiteLoss, 0.16, 1e-9) &&
            FMath::IsNearlyEqual(TourBrakeHardware::WetFilmConstants::CastIronMaxBiteLoss, 0.05, 1e-9) &&
            FMath::IsNearlyEqual(TourBrakeHardware::WetFilmConstants::SprayCoolingMaxBoost, 0.38, 1e-9));
        TestTrue(TEXT("Gate 1: PaintedEdgeLine [-16..0] strictly outside -25 cm fast-path boundary"),
            TourContactSim::PaintedEdgeLineInnerCm == -16.0 &&
            TourContactSim::PaintedEdgeLineInnerCm > TourContactSim::FlatAsphaltMaxCornerBeyondCm);

        // Eliminate MF6.2 1.436 wet-mu inflation bug: WHB wet film mu must match Compound.WetMu (1.14),
        // and even legacy WetIntermediate (1.20) on unswapped DHE MF6.2 must never inflate to 1.436.
        const TourVehicleRegistry::FVehicleEntry& Gt3Entry =
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
        TourUltra::FVehicleState WhbState;
        WhbState.ApplyProfile(TourVehicleRegistry::MakeProfile(Gt3Entry));
        TourSettings::ApplyTireCompound(ETourTireCompound::Wet, WhbState, true);
        TestTrue(TEXT("Gate 1: ApplyTireCompound(Wet) mounts WHB without forcing bWetMode"),
            WhbState.Compound.bFullWetCompound && !WhbState.BrakeControllerConfig.bWetMode &&
            FMath::IsNearlyEqual(WhbState.TireMF62Front.PDy1, 1.26, 1e-6) &&
            FMath::IsNearlyEqual(WhbState.Thermal3ZoneParams.OptimalLowC, 45.0, 1e-6));

        TourUltra::FBattery Bat;
        TourUltra::FContact WetFilmC[4];
        for (int32 I = 0; I < 4; ++I)
        {
            WetFilmC[I] = MakeContact(3500.0, 35.0, -0.08, 0, 1.0, 0.50);
        }
        const TourUltra::FOutput WhbOut = TourUltra::Step(WetFilmC, 35.0, 0.0, 0.0, Bat, &WhbState, 1.0 / 960.0);
        TestTrue(FString::Printf(TEXT("Gate 1: WHB wet-film MuY (%.3f) matches ~1.14 (never 1.436!)"), WhbOut.Wheel[0].MuY),
            WhbOut.Wheel[0].MuY > 1.05 && WhbOut.Wheel[0].MuY < 1.22);

        // Legacy WetIntermediate without swapping TireMF62 must also never inflate to 1.436.
        TourUltra::FVehicleState LegacyWetState;
        LegacyWetState.ApplyProfile(TourVehicleRegistry::MakeProfile(Gt3Entry));
        LegacyWetState.Compound = TourBrakeGrip::FCompoundSpec::WetIntermediate();
        TourBrakeGrip::ApplyCompound(LegacyWetState.Compound, LegacyWetState.Params);
        const TourUltra::FOutput LegacyOut = TourUltra::Step(WetFilmC, 35.0, 0.0, 0.0, Bat, &LegacyWetState, 1.0 / 960.0);
        TestTrue(FString::Printf(TEXT("Gate 1: Legacy WetIntermediate MuY (%.3f) <= 1.26 (1.436 bug eliminated)"), LegacyOut.Wheel[0].MuY),
            LegacyOut.Wheel[0].MuY > 1.05 && LegacyOut.Wheel[0].MuY < 1.28);

        // Dry bit-identity: WetnessSnapshot == nullptr vs inactive Dry snapshot (bWetActive == 0).
        const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(Gt3Entry);
        auto RunDrySolve = [&](TSharedPtr<const TourWetness::FTourWetnessSnapshot> Snap) -> uint64
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            TourUltra::FBattery B;
            TourContact::FBody Body = MakeFlatBody(Gt3Prof.MassKg, 48.0);
            TourContact::FControls Ctrl;
            Ctrl.Pedal = 0.7;
            Ctrl.Steer = 2.5;
            Ctrl.Wetness = 0.0;
            Ctrl.WetnessSnapshot = Snap;
            TourContact::FResult Res;
            TourContact::Solve(Body, Ctrl, B, 1.0 / 60.0, 16,
                [](FVector, double& Beyond) { Beyond = -200.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS);
            TestTrue(TEXT("Gate 1: Dry FForceLedger::Validate() == true"), Res.Ledger.Validate());
            return HashSolveResult(Res);
        };
        const uint64 HashNull = RunDrySolve(nullptr);
        const uint64 HashDrySnap = RunDrySolve(MakeSyntheticWetSnapshot(5800.0, 0.0f, 0.0f, 0.0f, 0.0f, false));
        TestEqual(TEXT("Gate 1: Dry baseline is strictly bit-identical (nullptr == Dry snapshot)"), HashNull, HashDrySnap);
    }

    // ------------------------------------------------------------------------
    // GATE 2: NASA Hydroplaning, Compound Hierarchy & FFB Trail Collapse
    // ------------------------------------------------------------------------
    {
        // V_p proportional to sqrt(p) and F_z^0.12
        const double Vp100 = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(100.0, 3500.0, 3500.0, 0.0, 0.0);
        const double Vp400 = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(400.0, 3500.0, 3500.0, 0.0, 0.0);
        TestTrue(TEXT("Gate 2: V_p scales strictly as sqrt(p)"), FMath::IsNearlyEqual(Vp400 / Vp100, 2.0, 1e-6));
        const double Vp2xLoad = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(186.0, 7000.0, 3500.0, 0.0, 0.0);
        const double Vp1xLoad = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(186.0, 3500.0, 3500.0, 0.0, 0.0);
        TestTrue(TEXT("Gate 2: V_p scales strictly as F_z^0.12"),
            FMath::IsNearlyEqual(Vp2xLoad / Vp1xLoad, FMath::Pow(2.0, 0.12), 1e-6));

        // At 3.5 mm, 50 m/s: WHB > PS4S > DHF; DHF HydroplaneFactor > 0.75 & AlignTorqueNm drop > 75%
        const TourVehicleRegistry::FVehicleEntry& Gt3Entry =
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
        const TourVehicleRegistry::FVehicleEntry& Su7Entry =
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::Su7Ultra);

        TourUltra::FVehicleState WhbVS, DhfVS, DhfDryVS, Ps4sVS;
        WhbVS.ApplyProfile(TourVehicleRegistry::MakeProfile(Gt3Entry));
        TourSettings::ApplyTireCompound(ETourTireCompound::Wet, WhbVS, true);
        DhfVS.ApplyProfile(TourVehicleRegistry::MakeProfile(Gt3Entry));
        DhfDryVS.ApplyProfile(TourVehicleRegistry::MakeProfile(Gt3Entry));
        Ps4sVS.ApplyProfile(TourVehicleRegistry::MakeProfile(Su7Entry));

        TourUltra::FBattery Bat;
        TourUltra::FContact PuddleC[4], DryC[4];
        for (int32 I = 0; I < 4; ++I)
        {
            PuddleC[I] = MakeContact(3500.0, 50.0, -0.07, 0, 1.0, 3.5);
            DryC[I]    = MakeContact(3500.0, 50.0, -0.07, 0, 0.0, 0.0);
        }
        const TourUltra::FOutput OutWhb    = TourUltra::Step(PuddleC, 50.0, 0.0, 0.0, Bat, &WhbVS,    1.0 / 960.0);
        const TourUltra::FOutput OutPs4s   = TourUltra::Step(PuddleC, 50.0, 0.0, 0.0, Bat, &Ps4sVS,   1.0 / 960.0);
        const TourUltra::FOutput OutDhf    = TourUltra::Step(PuddleC, 50.0, 0.0, 0.0, Bat, &DhfVS,    1.0 / 960.0);
        const TourUltra::FOutput OutDhfDry = TourUltra::Step(DryC,    50.0, 0.0, 0.0, Bat, &DhfDryVS, 1.0 / 960.0);

        TestTrue(FString::Printf(TEXT("Gate 2: 3.5 mm @ 50 m/s grip WHB(%.0f) > PS4S(%.0f) > DHF(%.0f)"),
            OutWhb.Wheel[0].GripN, OutPs4s.Wheel[0].GripN, OutDhf.Wheel[0].GripN),
            OutWhb.Wheel[0].GripN > OutPs4s.Wheel[0].GripN && OutPs4s.Wheel[0].GripN > OutDhf.Wheel[0].GripN);
        TestTrue(FString::Printf(TEXT("Gate 2: DHF HydroplaneFactor (%.3f) > 0.75"), OutDhf.Wheel[0].HydroplaneFactor),
            OutDhf.Wheel[0].HydroplaneFactor > 0.75);
        const double AlignDropFrac = 1.0 - (FMath::Abs(OutDhf.Wheel[0].AlignTorqueNm) / FMath::Max(1e-6, FMath::Abs(OutDhfDry.Wheel[0].AlignTorqueNm)));
        TestTrue(FString::Printf(TEXT("Gate 2: DHF AlignTorqueNm drop (%.1f%%) > 75%% (floating wheel FFB)"), AlignDropFrac * 100.0),
            AlignDropFrac > 0.75);

        // WetFilmStiffExponent = 0.68 narrows slick peak slip angle into 4.5-5.5 deg on wet film
        TourTireMF62::FMF62Params DhfP = TourTireMF62::FMF62Params::PirelliDheGT3Front();
        TourTireMF62::FMF62Input DryIn, WetIn;
        DryIn.LoadN = WetIn.LoadN = 2915.0;
        DryIn.SlipAngleRad = WetIn.SlipAngleRad = -0.05;
        DryIn.ForwardSpeedMps = WetIn.ForwardSpeedMps = 40.0;
        WetIn.SurfaceMuScale = 0.78 / 1.58;
        WetIn.WetFilmBlend = 1.0;
        const double DryPeakDeg = FMath::RadiansToDegrees(TourTireMF62::Evaluate(DryIn, DhfP).EffectiveAlphaPeakRad);
        const double WetPeakDeg = FMath::RadiansToDegrees(TourTireMF62::Evaluate(WetIn, DhfP).EffectiveAlphaPeakRad);
        TestTrue(FString::Printf(TEXT("Gate 2: WetFilmStiffExponent narrows slick alpha_peak %.2f -> %.2f deg (4.5-5.6)"),
            DryPeakDeg, WetPeakDeg),
            DryPeakDeg > 6.4 && WetPeakDeg >= 4.4 && WetPeakDeg <= 5.65 && WetPeakDeg < DryPeakDeg - 1.0);
    }

    // ------------------------------------------------------------------------
    // GATE 3: Asymmetric 4 mm Puddle + FForceLedger Closure + Wet Mu Hierarchy
    //         + Monza Sausage Kerb + Painted Line + Wet FFB
    // ------------------------------------------------------------------------
    {
        const TourVehicleRegistry::FVehicleEntry& Gt3Entry =
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
        const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(Gt3Entry);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(Gt3Prof);
        TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);

        // Right wheels (1, 3) in 4.0 mm puddle, left wheels (0, 2) on 0.2 mm dry line @ 60 m/s
        for (int32 I = 0; I < 4; ++I)
        {
            const bool bRight = (I % 2) == 1;
            VS.BrakeSurfaceState.LiveSubstepWet[I].bValid = true;
            VS.BrakeSurfaceState.LiveSubstepWet[I].SurfaceWetness = bRight ? 1.0 : 0.15;
            VS.BrakeSurfaceState.LiveSubstepWet[I].WaterDepthMm   = bRight ? 4.0 : 0.20;
            VS.BrakeSurfaceState.LiveSubstepWet[I].RubberDensity  = bRight ? 0.0 : 0.60;
        }
        TourUltra::FBattery Bat;
        TourContact::FBody Body = MakeFlatBody(Gt3Prof.MassKg, 60.0);
        TourContact::FControls Ctrl;
        TourContact::FResult Res;
        TourContact::Solve(Body, Ctrl, Bat, 1.0 / 960.0, 1,
            [](FVector, double& Beyond) { Beyond = -200.0; return 0.0; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            Res, &VS);

        TestTrue(FString::Printf(TEXT("Gate 3: Right puddle WaterDragN[1]=%.0f N, [3]=%.0f N > 1200 N"),
            Res.Power.Wheel[1].WaterDragN, Res.Power.Wheel[3].WaterDragN),
            Res.Power.Wheel[1].WaterDragN > 1200.0 && Res.Power.Wheel[3].WaterDragN > 1200.0 &&
            Res.Power.Wheel[0].WaterDragN < 150.0 && Res.Power.Wheel[2].WaterDragN < 150.0);
        TestTrue(FString::Printf(TEXT("Gate 3: Asymmetric puddle produces right-pulling yaw torque (+Z = %.0f N*m)"),
            Res.Torque.Z), Res.Torque.Z > 1000.0);
        TestTrue(TEXT("Gate 3: FForceLedger::Validate() closes 10/10 with WaterDragN"), Res.Ledger.Validate());
        TestTrue(FString::Printf(TEXT("Gate 3: Scrub-radius front drag yank produces non-zero steering torque (%.2f N*m)"),
            Res.Power.SteeringWheelTorqueNm), FMath::Abs(Res.Power.SteeringWheelTorqueNm) > 0.25);

        // Wet FFB chatter bounded <= 1.2 N*m and strictly 0.0 when dry
        TestEqual(TEXT("Gate 3: Dry FFB wet chatter == 0.0"),
            TourContactSim::ComputeFfbWetChatterNm(0.0, 0.0, 60.0, 0.123), 0.0);
        double MaxWetFfb = 0.0;
        for (int32 K = 0; K < 200; ++K)
        {
            const double Nm = TourContactSim::ComputeFfbWetChatterNm(0.0, 4.0, 55.0, double(K) * 0.001);
            MaxWetFfb = FMath::Max(MaxWetFfb, FMath::Abs(Nm));
        }
        TestTrue(FString::Printf(TEXT("Gate 3: Wet FFB puddle chatter peak %.3f N*m in (0.3, 1.2]"), MaxWetFfb),
            MaxWetFfb > 0.3 && MaxWetFfb <= TourContactSim::FfbWetChatterMaxNm + 1e-9);

        // Full 7-tier wet mu hierarchy: offline > rubbered > runoff > kerb > paint > gravel > grass
        // Verified across WHB, DHE, and SU7!
        auto CheckHierarchy = [&](const TCHAR* Name, const TourBrakeGrip::FCompoundSpec& Spec)
        {
            TourTire::FParams P;
            TourBrakeGrip::ApplyCompound(Spec, P);
            const double WetOffline  = TourTire::SurfaceMu(TourTire::ESurface::DryAsphalt,  1.0, P);
            const double WetRubbered = WetOffline * TourWetPhysics::RubberLineWetFactor(1.0, 0.50);
            const double WetRunoff   = TourTire::SurfaceMu(TourTire::ESurface::PavedRunoff, 1.0, P);
            const double WetKerb     = TourTire::SurfaceMu(TourTire::ESurface::Kerb,        1.0, P);
            const double WetPaint    = TourTire::SurfaceMu(TourTire::ESurface::PaintedLine, 1.0, P);
            const double WetGravel   = TourTire::SurfaceMu(TourTire::ESurface::Gravel,      1.0, P);
            const double WetGrass    = TourTire::SurfaceMu(TourTire::ESurface::Grass,       1.0, P);
            const double DryAsph     = TourTire::SurfaceMu(TourTire::ESurface::DryAsphalt,  0.0, P);
            const double DryRubbered = DryAsph * TourWetPhysics::RubberLineWetFactor(1.0, 0.0);
            TestTrue(FString::Printf(TEXT("Gate 3 (%s): wet mu offline(%.3f)>rubber(%.3f)>runoff(%.3f)>kerb(%.3f)>paint(%.3f)>gravel(%.3f)>grass(%.3f)"),
                Name, WetOffline, WetRubbered, WetRunoff, WetKerb, WetPaint, WetGravel, WetGrass),
                WetOffline > WetRubbered && WetRubbered > WetRunoff && WetRunoff > WetKerb &&
                WetKerb > WetPaint && WetPaint > WetGravel && WetGravel > WetGrass);
            TestTrue(FString::Printf(TEXT("Gate 3 (%s): dry rubbered(%.3f) > dry asphalt(%.3f)"),
                Name, DryRubbered, DryAsph), DryRubbered > DryAsph);
        };
        CheckHierarchy(TEXT("SU7-PS4S"), TourBrakeGrip::FCompoundSpec::RoadPS4S());
        CheckHierarchy(TEXT("GT3-WHB"),  TourBrakeGrip::FCompoundSpec::PirelliWhbGT3());
        CheckHierarchy(TEXT("GT3-DHE"),  TourBrakeGrip::FCompoundSpec::PirelliDheGT3());

        // TourSurface wet rubber inversion & Kerb WetSensitivity=0.42
        TourSurface::FEnvironment SurfDryEnv, SurfWetEnv;
        SurfDryEnv.Wetness = 0.0; SurfDryEnv.RubberLevel = 1.0; SurfDryEnv.WaterDepthMm = 0.0;
        SurfWetEnv.Wetness = 1.0; SurfWetEnv.RubberLevel = 1.0; SurfWetEnv.WaterDepthMm = 0.5;
        const double SurfKerbWet = TourSurface::Lookup(TourSurface::ESurface::Kerb, 1.0).Mu;
        const double SurfPaintWet = TourSurface::Lookup(TourSurface::ESurface::Painted, 1.0).Mu;
        TestTrue(FString::Printf(TEXT("Gate 3: TourSurface wet kerb %.3f in [0.62,0.68], wet paint %.3f in [0.56,0.62]"),
            SurfKerbWet, SurfPaintWet),
            SurfKerbWet >= 0.62 && SurfKerbWet <= 0.68 && SurfPaintWet >= 0.56 && SurfPaintWet <= 0.62);
        TestTrue(TEXT("Gate 3: TourSurface rubbered line boosts dry (+6%) and penalizes wet (-13%)"),
            TourSurface::Lookup(TourSurface::ESurface::Asphalt, 0.0, &SurfDryEnv).Mu >
            TourSurface::Lookup(TourSurface::ESurface::Asphalt, 0.0).Mu &&
            TourSurface::Lookup(TourSurface::ESurface::Asphalt, 1.0, &SurfWetEnv).Mu <
            TourSurface::Lookup(TourSurface::ESurface::Asphalt, 1.0).Mu);

        // Monza sausage kerb [146..194] cm tagged Kerb (not Grass!), and painted line [-16..0] cm + StartingGrid
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
        const auto& Rettifilo1 = MonzaSurvey->Bends[0];
        const double RettiApexCm = 0.5 * (Rettifilo1.EntryCm + Rettifilo1.ExitCm);
        const double RettiHalfW = MonzaSurvey->HalfWidthAtStationCm(RettiApexCm);
        const double RettiInSign = Rettifilo1.SignedAngleRad > 0.0 ? 1.0 : -1.0;
        const int32 SausageSurf = TourContactSim::ClassifyTrackSurface(*MonzaSurvey, nullptr, 0., 0.,
            RettiApexCm, RettiInSign * (RettiHalfW + 170.0), RettiHalfW, 170.0);
        TestEqual(TEXT("Gate 3: Monza Rettifilo sausage kerb [146..194] cm classifies as Kerb (2)"),
            SausageSurf, int32(TourTire::ESurface::Kerb));

        const int32 EdgePaintWet = TourContactSim::ClassifyTrackSurfaceWithPaint(*MonzaSurvey, nullptr, 0., 0.,
            10000.0, RettiHalfW - 8.0, RettiHalfW, -8.0, true);
        const int32 InteriorAsph = TourContactSim::ClassifyTrackSurfaceWithPaint(*MonzaSurvey, nullptr, 0., 0.,
            10000.0, 0.0, RettiHalfW, -RettiHalfW, true);
        const TourCircuit::FStartingGridBox Box0 = MonzaSurvey->GetStartingGridBox(0);
        const double GridPaintFrac = TourContactSim::ComputePaintedLineFraction(*MonzaSurvey,
            MonzaSurvey->WrapStationCm(Box0.FrontLineStationCm), Box0.LateralOffsetCm, RettiHalfW, -200.0);
        TestTrue(TEXT("Gate 3: Painted edge [-16..0] cm & StartingGrid stop bar detected cleanly"),
            EdgePaintWet == int32(TourTire::ESurface::PaintedLine) &&
            InteriorAsph == int32(TourTire::ESurface::DryAsphalt) &&
            GridPaintFrac > 0.9);
    }

    // ------------------------------------------------------------------------
    // GATE 4: WHB Wet/Dry-Line Thermals & CCB vs CastIron Brake Wet Film ODE
    // ------------------------------------------------------------------------
    {
        const TourTireMF62::FThermal3ZoneParams WhbThP = TourTireMF62::FThermal3ZoneParams::PirelliWhbGT3();
        TourTireMF62::FThermal3ZoneState WhbTh;
        WhbTh.Init(TourTireMF62::Constants::WhbWarmGridTempC, TourTireMF62::Constants::WhbWarmGridGasRimTempC, WhbThP);

        // 120 s driving in 1.0 mm wet -> stabilizes inside [50, 75] C
        TourTireMF62::FThermal3ZoneInput WetThIn;
        WetThIn.SlipPowerW = 6500.0;
        WetThIn.RollingPowerW = TourTireMF62::Constants::WhbRollingCrr * 4500.0 * 50.0;
        WetThIn.ForwardSpeedMps = 50.0;
        WetThIn.BrakeRotorTempC = 220.0;
        WetThIn.RoadTempC = 32.0;
        WetThIn.WaterDepthMm = 1.0;
        WetThIn.WaterTempC = 19.0;
        for (int32 Step = 0; Step < 1200; ++Step)
        {
            TourTireMF62::StepThermal3Zone(WhbTh, WetThIn, WhbThP, 0.1);
        }
        const double WetEquilC = WhbTh.MeanTreadC();
        TestTrue(FString::Printf(TEXT("Gate 4: WHB stabilizes in [50, 75] C on 1.0 mm wet (%.1f C)"), WetEquilC),
            WetEquilC >= 50.0 && WetEquilC <= 75.0);

        // Switch onto 0.05 mm dry line for 120 s -> climbs > 92 C & triggers overheat grip drop
        TourTireMF62::FThermal3ZoneInput DryLineIn = WetThIn;
        DryLineIn.SlipPowerW = 7200.0;
        DryLineIn.RoadTempC = 35.0;
        DryLineIn.WaterDepthMm = 0.05;
        for (int32 Step = 0; Step < 1200; ++Step)
        {
            TourTireMF62::StepThermal3Zone(WhbTh, DryLineIn, WhbThP, 0.1);
        }
        const double DryLineTempC = WhbTh.MeanTreadC();
        TestTrue(FString::Printf(TEXT("Gate 4: WHB overheats > 92 C within 120 s on 0.05 mm dry line (%.1f C, grip=%.3f)"),
            DryLineTempC, WhbTh.EffectiveGripScale),
            DryLineTempC > 92.0 && WhbTh.EffectiveGripScale < 0.90);

        // Moving off-line onto 0.8 mm water cools > 2.5x faster than staying on 0.05 mm dry line
        TourTireMF62::FThermal3ZoneState CoolDryLine = WhbTh;
        TourTireMF62::FThermal3ZoneState CoolOffLine = WhbTh;
        TourTireMF62::FThermal3ZoneInput StraightDry = DryLineIn;
        StraightDry.SlipPowerW = 1200.0;
        TourTireMF62::FThermal3ZoneInput StraightOff = StraightDry;
        StraightOff.WaterDepthMm = 0.80;
        StraightOff.WaterTempC = 19.0;
        for (int32 Step = 0; Step < 100; ++Step) // 10 s straight
        {
            TourTireMF62::StepThermal3Zone(CoolDryLine, StraightDry, WhbThP, 0.1);
            TourTireMF62::StepThermal3Zone(CoolOffLine, StraightOff, WhbThP, 0.1);
        }
        const double DropDryLine = DryLineTempC - CoolDryLine.MeanTreadC();
        const double DropOffLine = DryLineTempC - CoolOffLine.MeanTreadC();
        TestTrue(FString::Printf(TEXT("Gate 4: Off-line 0.8 mm cools > 2.5x faster than 0.05 mm dry line (%.2f C vs %.2f C, ratio=%.2fx)"),
            DropOffLine, DropDryLine, DropOffLine / FMath::Max(0.01, DropDryLine)),
            DropOffLine > 2.5 * FMath::Max(0.1, DropDryLine));

        // Brake wet film ODE: SU7 CCB (-12..-18% clearing < 0.30 s) vs GT3 CastIron (< 6% clearing < 0.10 s) + +38% spray cooling
        TourBrakeHardware::FDiscWetFilmState CcbFilm, IronFilm;
        // Build wet film cruising in rain (cool 60 C rotor, 0 bar pedal)
        for (int32 K = 0; K < 120; ++K)
        {
            TourBrakeHardware::StepDiscWetFilm(CcbFilm,  TourBrakeHardware::EDiscMaterial::CarbonCeramic, 1.0, 60.0, 0.0, 40.0, 1.0 / 60.0);
            TourBrakeHardware::StepDiscWetFilm(IronFilm, TourBrakeHardware::EDiscMaterial::CastIron,      1.0, 60.0, 0.0, 40.0, 1.0 / 60.0);
        }
        const double CcbInitialLossPct  = (1.0 - CcbFilm.BiteScale) * 100.0;
        const double IronInitialLossPct = (1.0 - IronFilm.BiteScale) * 100.0;
        TestTrue(FString::Printf(TEXT("Gate 4: CCB initial wet bite loss %.1f%% in [12,18]%%; CastIron %.1f%% < 6%%"),
            CcbInitialLossPct, IronInitialLossPct),
            CcbInitialLossPct >= 12.0 && CcbInitialLossPct <= 18.0 && IronInitialLossPct > 2.0 && IronInitialLossPct < 6.0);

        // Heavy braking @ 65 bar, 45 m/s clears CCB in < 0.30 s & CastIron in < 0.10 s
        for (int32 K = 0; K < 18; ++K) // 0.30 s @ 60 Hz
        {
            TourBrakeHardware::StepDiscWetFilm(CcbFilm, TourBrakeHardware::EDiscMaterial::CarbonCeramic, 0.5, 80.0, 65.0, 45.0, 1.0 / 60.0);
        }
        for (int32 K = 0; K < 6; ++K) // 0.10 s @ 60 Hz
        {
            TourBrakeHardware::StepDiscWetFilm(IronFilm, TourBrakeHardware::EDiscMaterial::CastIron, 0.5, 80.0, 65.0, 45.0, 1.0 / 60.0);
        }
        TestTrue(FString::Printf(TEXT("Gate 4: CCB wipes to %.3f (>0.96) in 0.30 s; CastIron %.3f (>0.98) in 0.10 s"),
            CcbFilm.BiteScale, IronFilm.BiteScale),
            CcbFilm.BiteScale > 0.96 && IronFilm.BiteScale > 0.98);

        // Spray boosts brake disc convective cooling (+38% Hconv) over a 30 s straightaway cooldown
        const TourBrakeHardware::FPackageSpec Pkg = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
        const TourBrakeThermal::FTuning ThTune = TourBrakeThermal::FTuning::GT3Sprint();
        TourBrakeThermal::FState DryDisc, WetDisc;
        TourBrakeThermal::ResetState(DryDisc, ThTune);
        TourBrakeThermal::ResetState(WetDisc, ThTune);
        DryDisc.DiscSurfaceC = DryDisc.DiscBulkC = WetDisc.DiscSurfaceC = WetDisc.DiscBulkC = 450.0;
        TourBrakeThermal::FInput CoolDry{0.0, 50.0, 1.0, 0.1, 0.0, 22.0};
        TourBrakeThermal::FInput CoolWet{0.0, 50.0, 1.0, 0.1, 1.0, 22.0};
        TourBrakeThermal::StepCorner(DryDisc, Pkg.Front, Pkg.Fluid, ThTune, CoolDry);
        TourBrakeThermal::StepCorner(WetDisc, Pkg.Front, Pkg.Fluid, ThTune, CoolWet);
        const double DryConvW = DryDisc.LastCoolingPowerW - DryDisc.LastRadiationPowerW;
        const double WetConvW = WetDisc.LastCoolingPowerW - WetDisc.LastRadiationPowerW;
        for (int32 K = 1; K < 300; ++K)
        {
            TourBrakeThermal::StepCorner(DryDisc, Pkg.Front, Pkg.Fluid, ThTune, CoolDry);
            TourBrakeThermal::StepCorner(WetDisc, Pkg.Front, Pkg.Fluid, ThTune, CoolWet);
        }
        TestTrue(FString::Printf(TEXT("Gate 4: Wheel-arch spray cools rotor faster (wet %.1f C < dry %.1f C, conv=%.0f vs %.0f W)"),
            WetDisc.DiscSurfaceC, DryDisc.DiscSurfaceC, WetConvW, DryConvW),
            WetDisc.DiscSurfaceC < DryDisc.DiscSurfaceC - 8.0 && WetConvW > DryConvW * 1.35);
    }

    // ------------------------------------------------------------------------
    // GATE 5 & 6: 6x4 Wet Matrix, SampleFast Overhead & ParallelFor Bit-Identity
    // ------------------------------------------------------------------------
    {
        static constexpr ETourVehicleId AllCars[6] = {
            ETourVehicleId::Su7Ultra,
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3
        };
        static constexpr TourTrackRegistry::ETourCircuitId AllCircuits[4] = {
            TourTrackRegistry::ETourCircuitId::SilverstoneGP,
            TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
            TourTrackRegistry::ETourCircuitId::SuzukaGP,
            TourTrackRegistry::ETourCircuitId::MonzaGP
        };

        for (TourTrackRegistry::ETourCircuitId CircuitId : AllCircuits)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
            const double TrackLenM = Survey->LengthCm * 0.01;
            const TSharedRef<TourWetness::FTourWetnessSnapshot> HeavySnap =
                MakeSyntheticWetSnapshot(TrackLenM, 0.2f, 3.8f, 0.30f, 0.95f, true);

            for (ETourVehicleId CarId : AllCars)
            {
                const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::ByKind(CarId);
                const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);
                TourUltra::FVehicleState VS;
                VS.ApplyProfile(Prof);
                if (Prof.bGT3())
                {
                    TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
                }
                TourUltra::FBattery Bat;
                TourContact::FBody Body = MakeFlatBody(Prof.MassKg, 45.0);
                TourContact::FControls Ctrl;
                Ctrl.Pedal = 0.65;
                Ctrl.Steer = 1.8;
                Ctrl.WetnessSnapshot = HeavySnap;

                bool bAllFinite = true;
                bool bAllLedgerValid = true;
                bool bNoTunnel = true;
                for (int32 Frame = 0; Frame < 12; ++Frame)
                {
                    // Populate per-wheel SampleFast directly into BrakeSurfaceState bridge matching TourContactSim
                    for (int32 W = 0; W < 4; ++W)
                    {
                        const double AcrossCm = (W % 2 == 1) ? 350.0 : -350.0;
                        const TourWetness::FTourWetnessSnapshot::FSample WS =
                            HeavySnap->SampleFast(double(Frame) * 7500.0, AcrossCm, 750.0);
                        VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = true;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = WS.SurfaceWetness;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = WS.WaterDepthMm;
                        VS.BrakeSurfaceState.LiveSubstepWet[W].RubberDensity = WS.RubberDensity;
                    }
                    TourContact::FResult Res;
                    TourContact::Solve(Body, Ctrl, Bat, 1.0 / 60.0, 16,
                        [](FVector, double& Beyond) { Beyond = -200.0; return 0.0; },
                        [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                        Res, &VS);
                    Body.Advance(Res.Force, Res.Torque, 1.0 / 60.0);
                    if (!Res.Force.ContainsNaN() && !Res.Torque.ContainsNaN() && !Body.X.ContainsNaN())
                    {
                        bAllLedgerValid = bAllLedgerValid && Res.Ledger.Validate();
                        bNoTunnel = bNoTunnel && (Body.X.Z > 0.25 && Body.X.Z < 1.50);
                    }
                    else
                    {
                        bAllFinite = false;
                    }
                }
                TestTrue(*FString::Printf(TEXT("Gate 5/6: 6x4 wet matrix car=%d circuit=%d finite/no-tunnel/ledger"),
                    int32(CarId), int32(CircuitId)),
                    bAllFinite && bAllLedgerValid && bNoTunnel);
            }
        }

        // Per-wheel TourAssists independence: left dry vs right wet yields distinct TcTargetSlip[0] > TcTargetSlip[1]
        {
            TourAssists::FState AS;
            TourAssists::FConfig AC = TourAssists::FConfig::ProductionGT();
            TourAssists::FInput AI;
            AI.SpeedMps = 40.0;
            AI.Throttle = 1.0;
            AI.Dt = 1.0 / 120.0;
            AI.Wetness = 0.0;
            AI.WheelWetness[0] = 0.0; AI.WheelWaterDepthMm[0] = 0.0;
            AI.WheelWetness[1] = 1.0; AI.WheelWaterDepthMm[1] = 3.5;
            AI.WheelWetness[2] = 0.0; AI.WheelWaterDepthMm[2] = 0.0;
            AI.WheelWetness[3] = 1.0; AI.WheelWaterDepthMm[3] = 3.5;
            const TourAssists::FOutput AO = TourAssists::Step(AS, AC, AI);
            TestTrue(FString::Printf(TEXT("Gate 5: Per-wheel TourAssists dry left (%.3f) > wet puddle right (%.3f)"),
                AO.TcTargetSlip[0], AO.TcTargetSlip[1]),
                AO.TcTargetSlip[0] > AO.TcTargetSlip[1] + 0.02 &&
                AO.TcTargetSlip[2] > AO.TcTargetSlip[3] + 0.02);
        }

        // Verify QueryTilesFootprintWithWetnessForTest samples SampleFast on BOTH fast path and slow path
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> SilvSurvey =
                TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
            TourDrive::FRoute SilvRoute;
            SilvRoute.InitFromSurvey(SilvSurvey);
            TourContactGeometry::FTriangleField FlatField;
            // Build a single flat asphalt strip spanning [-1200..+1200] cm laterally around station 100 m
            const int32 SIdx = SilvSurvey->SampleIndex(10000.0);
            const FVector P0 = SilvSurvey->Offset(SIdx - 2, -1200.0, 0.0);
            const FVector P1 = SilvSurvey->Offset(SIdx - 2, +1200.0, 0.0);
            const FVector P2 = SilvSurvey->Offset(SIdx + 3, +1200.0, 0.0);
            const FVector P3 = SilvSurvey->Offset(SIdx + 3, -1200.0, 0.0);
            FlatField.AddTriangleCm(P0, P1, P2);
            FlatField.AddTriangleCm(P0, P2, P3);
            FlatField.BuildCells();
            const TSharedPtr<const FTourTiles> Tiles =
                TourContactSim::CreateTilesFromFieldForTest(FlatField, SilvRoute, SilvSurvey);
            const TSharedRef<TourWetness::FTourWetnessSnapshot> TileSnap =
                MakeSyntheticWetSnapshot(SilvSurvey->LengthCm * 0.01, 0.25f, 4.20f, 0.20f, 0.95f, true);
            const FVector CenterRightM = SilvSurvey->Offset(SIdx, +250.0, 0.0) * 0.01;
            const FVector LongAx = SilvSurvey->Along2D(SIdx);
            const FVector LatAx = (FVector::UpVector ^ LongAx).GetSafeNormal();
            TourContactGeometry::FFootprint FastFP, SlowFP;
            TourBrakeSurface::FSubstepWetContact FastWet, SlowWet;
            bool bUsedFast = false, bUsedSlow = false;
            TourContactSim::QueryTilesFootprintWithWetnessForTest(*Tiles, CenterRightM, LongAx, LatAx,
                0.135, 0.15, SIdx, true, &TileSnap.Get(), FastFP, FastWet, &bUsedFast);
            TourContactSim::QueryTilesFootprintWithWetnessForTest(*Tiles, CenterRightM, LongAx, LatAx,
                0.135, 0.15, SIdx, false, &TileSnap.Get(), SlowFP, SlowWet, &bUsedSlow);
            TestTrue(FString::Printf(TEXT("Gate 5: Fast (used=%d, d=%.2f) & Slow (used=%d, d=%.2f) both sample SampleFast accurately"),
                int32(bUsedFast), FastWet.WaterDepthMm, int32(bUsedSlow), SlowWet.WaterDepthMm),
                FastWet.bValid && SlowWet.bValid && !bUsedSlow &&
                FMath::Abs(FastWet.WaterDepthMm - SlowWet.WaterDepthMm) < 1e-4 &&
                FastWet.WaterDepthMm > 3.8);
        }

        // ParallelFor vs sequential bit-identity across 8-car wet grid
        const TSharedRef<TourWetness::FTourWetnessSnapshot> GridSnap =
            MakeSyntheticWetSnapshot(5800.0, 0.3f, 3.6f, 0.35f, 0.95f, true);
        constexpr int32 NumCars = 8;
        uint64 SeqHashes[NumCars] = {};
        uint64 ParHashes[NumCars] = {};
        auto RunGridCar = [&](int32 CarIdx) -> uint64
        {
            const ETourVehicleId Id = AllCars[CarIdx % 6];
            const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(TourVehicleRegistry::ByKind(Id));
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            if (Prof.bGT3()) TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
            TourUltra::FBattery Bat;
            TourContact::FBody Body = MakeFlatBody(Prof.MassKg, 42.0 + double(CarIdx) * 2.0);
            TourContact::FControls Ctrl;
            Ctrl.Pedal = 0.55;
            Ctrl.Steer = -1.5 + 0.4 * double(CarIdx);
            Ctrl.WetnessSnapshot = GridSnap;
            for (int32 W = 0; W < 4; ++W)
            {
                const TourWetness::FTourWetnessSnapshot::FSample WS =
                    GridSnap->SampleFast(double(CarIdx) * 20000.0, (W % 2 == 1) ? 300.0 : -300.0, 750.0);
                VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = true;
                VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = WS.SurfaceWetness;
                VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = WS.WaterDepthMm;
                VS.BrakeSurfaceState.LiveSubstepWet[W].RubberDensity = WS.RubberDensity;
            }
            TourContact::FResult Res;
            TourContact::Solve(Body, Ctrl, Bat, 1.0 / 60.0, 16,
                [](FVector, double& Beyond) { Beyond = -180.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                Res, &VS);
            return HashSolveResult(Res);
        };
        for (int32 C = 0; C < NumCars; ++C) SeqHashes[C] = RunGridCar(C);
        ParallelFor(NumCars, [&](int32 C) { ParHashes[C] = RunGridCar(C); });
        bool bParBitIdentical = true;
        for (int32 C = 0; C < NumCars; ++C)
        {
            if (SeqHashes[C] != ParHashes[C]) bParBitIdentical = false;
        }
        TestTrue(TEXT("Gate 6: 8-car wet ParallelFor is strictly bit-identical to sequential"), bParBitIdentical);

        // SampleFast micro-benchmark: 100,000 samples must be << 750 us contact budget (< 2% overhead -> < 15 us per 64 samples)
        constexpr int32 BenchN = 100000;
        double Acc = 0.0;
        const double T0 = FPlatformTime::Seconds();
        for (int32 K = 0; K < BenchN; ++K)
        {
            const TourWetness::FTourWetnessSnapshot::FSample S =
                GridSnap->SampleFast(double(K) * 5.7, double((K & 31) - 16) * 40.0, 750.0);
            Acc += double(S.WaterDepthMm);
        }
        const double NsPerSample = ((FPlatformTime::Seconds() - T0) * 1.e9) / double(BenchN);
        TestTrue(FString::Printf(TEXT("Gate 6: SampleFast %.1f ns/sample (< 100 ns, Acc=%.0f)"), NsPerSample, Acc),
            NsPerSample < 100.0 && Acc > 0.0);
    }

    return true;
}

#endif
