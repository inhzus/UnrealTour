#include "TourDisplayPhysicsDebug.h"
#include "TourDisplayInternal.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "Components/BoxComponent.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <cstring>
#endif

namespace TourPhysicsDebug
{
namespace
{
inline double SafeFinite(double V, double Fallback = 0.0)
{
    return FMath::IsFinite(V) ? V : Fallback;
}
} // namespace

FPanelRect ComputePanelRect(
    float VirtualW, float VirtualH,
    bool bOpen, bool bCompact,
    bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FPanelRect Out;
    if (!bOpen || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    if (VirtualW < TourHudLayout::SafeFrameW || VirtualH < TourHudLayout::SafeFrameH)
    {
        VirtualW = FMath::Max(VirtualW, TourHudLayout::SafeFrameW);
        VirtualH = FMath::Max(VirtualH, TourHudLayout::SafeFrameH);
    }

    constexpr float K = TourHudLayout::DesignToSlate;
    Out.bCompact = bCompact;
    if (bCompact)
    {
        Out.X = CompactDesignX * K;
        Out.Y = CompactDesignY * K;
        Out.W = CompactDesignW * K;
        Out.H = CompactDesignH * K;
    }
    else
    {
        Out.X = FullDesignX * K;
        Out.Y = FullDesignY * K;
        Out.W = FullDesignW * K;
        Out.H = FullDesignH * K;
    }
    Out.bVisible = true;
    return Out;
}

const TCHAR* SurfaceShortTag(int32 SurfaceKind)
{
    switch (SurfaceKind)
    {
    case int32(TourTire::ESurface::WetAsphalt):  return TEXT("WET");
    case int32(TourTire::ESurface::Kerb):        return TEXT("KERB");
    case int32(TourTire::ESurface::Grass):       return TEXT("GRAS");
    case int32(TourTire::ESurface::Gravel):      return TEXT("GRVL");
    case int32(TourTire::ESurface::PavedRunoff): return TEXT("RNOF");
    case int32(TourTire::ESurface::DryAsphalt):
    default:                                     return TEXT("ASPH");
    }
}

const TCHAR* AbsValveShortTag(int32 ValveState)
{
    switch (ValveState)
    {
    case 1:  return TEXT("HLD");
    case 2:  return TEXT("DMP");
    case 0:
    default: return TEXT("APP");
    }
}

FSnapshot ExtractSnapshotFromRaw(
    const TourUltra::FOutput& Powertrain,
    const TourUltra::FVehicleState& TireState,
    const TourUltra::FBattery& Battery,
    const TourUltra::FContact (&Patches)[4],
    const TourContact::FForceLedger* Ledger,
    const TourSlip::FWheelSlipVfxAudioState* SlipStates,
    const FQuat& CarRot,
    const FVector& VelMps,
    const FVector& AngVelRad,
    double SteerInput,
    double RoadWheelDeg,
    double RackRatio,
    double ThrottleIn,
    double BrakeIn,
    double GripScale,
    double FfbNmFallback,
    double FfbNormFallback,
    double HudLongGFallback,
    double HudLatGFallback,
    int32 Contacts,
    int32 SolverSubsteps,
    double InnerStepMs,
    const FString& VehicleName,
    const FString& VehicleTag,
    const FString& DriverCode,
    bool bIsSpectate,
    int32 FocusCarIndex,
    int32 FocusRank,
    int32 TotalCars)
{
    (void)ThrottleIn;
    FSnapshot S;
    S.bValid = true;
    const TourUltra::FVehicleProfile& Prof = TireState.Profile;
    const bool bIsGT3 = Prof.bGT3();
    const bool bUseMF62 = bIsGT3 && TireState.bUseTireMF62 && !TireState.bPhysicsCompat;
    const bool bThermalOn = TireState.bThermal;
    const double MassKg = FMath::Max(200.0, SafeFinite(Prof.MassKg, TourUltra::FSpec::Mass));

    S.bIsGT3 = bIsGT3;
    S.bIsSpectate = bIsSpectate;
    S.bTurbocharged = bIsGT3 && Prof.bTurbocharged;
    S.FocusCarIndex = FocusCarIndex;
    S.FocusRank = FMath::Max(1, FocusRank);
    S.TotalCars = FMath::Max(1, TotalCars);
    S.VehicleName = VehicleName;
    S.VehicleTag = VehicleTag;
    S.DriverCode = DriverCode;
    S.Contacts = FMath::Clamp(Contacts, 0, 4);
    S.SolverSubsteps = FMath::Max(1, SolverSubsteps);
    S.InnerStepMs = SafeFinite(InnerStepMs, 1000.0 / 960.0);

    // --- 1. Per-corner Tires, Friction, Slip, Thermal, Suspension, Brakes ---
    double MaxWet = 0.0;
    double SumFrontDriveN = 0.0, SumRearDriveN = 0.0;
    double SumRegenTorqueNm = 0.0;
    double SumWheelReqTorqueNm = 0.0, SumWheelDelivTorqueNm = 0.0;
    int32 DerivedContacts = 0;

    for (int32 I = 0; I < 4; ++I)
    {
        FCornerSnapshot& C = S.Corner[I];
        const TourUltra::FWheel& W = Powertrain.Wheel[I];
        const TourUltra::FContact& P = Patches[I];
        const double CornerR = bIsGT3 ? Prof.WheelRadiusForCorner(I) : Prof.WheelRadiusM;

        const double PatchLoadN = FMath::Max(0.0, SafeFinite(P.LoadN));
        const double UnsprungN = FMath::Max(0.0, SafeFinite(TireState.UnsprungTireLoadN[I]));
        C.LoadN = (PatchLoadN > 0.0) ? PatchLoadN : UnsprungN;
        C.UnsprungLoadN = (UnsprungN > 0.0) ? UnsprungN : C.LoadN;
        C.bSupported = SlipStates
            ? (SlipStates[I].bSupported != 0 || C.LoadN > 1.0)
            : (C.LoadN > 1.0);
        if (C.bSupported) ++DerivedContacts;

        C.FxN = SafeFinite(W.LongitudinalN());
        C.FyN = SafeFinite(W.LateralN);
        C.FMagN = FMath::Sqrt(C.FxN * C.FxN + C.FyN * C.FyN);

        const double GripN = FMath::Max(0.0, SafeFinite(W.GripN));
        const double FallbackMu = (C.LoadN > 1.0 && GripN > 0.0)
            ? (GripN / C.LoadN)
            : FMath::Max(0.0, SafeFinite(TireState.Params.SurfaceMu[0]) * SafeFinite(W.MuScale, 1.0) * SafeFinite(W.SurfaceMuScale, 1.0));
        C.MuX = (SafeFinite(W.MuX) > 1.e-4) ? SafeFinite(W.MuX) : FallbackMu;
        C.MuY = (SafeFinite(W.MuY) > 1.e-4) ? SafeFinite(W.MuY) : FallbackMu;
        C.ThermalMuScale = SafeFinite(W.ThermalMuScale,
            bUseMF62 ? SafeFinite(TireState.Thermal3Zone[I].EffectiveGripScale, 1.0)
                     : SafeFinite(TireState.Tire[I].LastThermalScale, 1.0));
        C.SurfaceMuScale = FMath::Max(0.0, SafeFinite(W.SurfaceMuScale, 1.0));
        C.SurfaceMu = FMath::Max(0.0, SafeFinite(TireState.Params.SurfaceMu[0], TourUltra::FSpec::DryMu)) * C.SurfaceMuScale;
        if (P.SurfaceKind >= 0 && P.SurfaceKind < TourTire::SurfaceCount)
        {
            C.SurfaceKind = P.SurfaceKind;
        }
        else if (SlipStates)
        {
            C.SurfaceKind = int32(SlipStates[I].SurfaceKind);
        }
        else
        {
            C.SurfaceKind = P.Asphalt
                ? ((P.Wetness >= 0.15) ? int32(TourTire::ESurface::WetAsphalt) : int32(TourTire::ESurface::DryAsphalt))
                : int32(TourTire::ESurface::Grass);
        }
        const double DenGripN = (GripN > 1.0) ? GripN : (FMath::Max(C.MuX, C.MuY) * C.LoadN);
        C.GripUtilPct = (DenGripN > 1.0) ? FMath::Clamp(100.0 * C.FMagN / DenGripN, 0.0, 200.0) : 0.0;

        C.SlipRatio = TireState.bWheelDynamics
            ? SafeFinite(W.WheelSlipMeasured, SafeFinite(W.RelaxKappa))
            : SafeFinite(W.RelaxKappa, SafeFinite(W.SlipRatio));
        const double SlipAlphaRad = (FMath::Abs(SafeFinite(W.SlipAngleEffRad)) > 1.e-9)
            ? SafeFinite(W.SlipAngleEffRad)
            : SafeFinite(P.SlipAngleRad);
        C.SlipAngleDeg = FMath::RadiansToDegrees(SlipAlphaRad);
        C.AlphaPeakDeg = FMath::Max(1.0, SafeFinite(W.EffectiveAlphaPeakDeg, 7.16));

        C.bThreeZone = bUseMF62;
        if (bUseMF62)
        {
            C.TempInnerC = SafeFinite(W.TireTempInnerC, SafeFinite(TireState.Thermal3Zone[I].TreadC[0], 78.0));
            C.TempMidC = SafeFinite(W.TireTempMidC, SafeFinite(TireState.Thermal3Zone[I].TreadC[1], 78.0));
            C.TempOuterC = SafeFinite(W.TireTempOuterC, SafeFinite(TireState.Thermal3Zone[I].TreadC[2], 78.0));
            C.FlashTempC = SafeFinite(W.TireFlashTempC, SafeFinite(TireState.Thermal3Zone[I].MeanFlashC(), C.TempMidC));
            C.CarcassC = SafeFinite(W.CarcassC, SafeFinite(TireState.Thermal3Zone[I].CarcassC, C.TempMidC));
            C.OptLowC = SafeFinite(TireState.Thermal3ZoneParams.OptimalLowC, 75.0);
            C.OptHighC = SafeFinite(TireState.Thermal3ZoneParams.OptimalHighC, 105.0);
        }
        else
        {
            const double BulkC = SafeFinite(W.TempC, SafeFinite(TireState.Tire[I].TreadC, 75.0));
            C.TempInnerC = C.TempMidC = C.TempOuterC = BulkC;
            C.FlashTempC = BulkC;
            C.CarcassC = SafeFinite(W.CarcassC, SafeFinite(TireState.Tire[I].CarcassC, BulkC));
            C.OptLowC = SafeFinite(TireState.Params.WindowLowC, 75.0);
            C.OptHighC = SafeFinite(TireState.Params.WindowHighC, 105.0);
        }
        const double PressKPa = bThermalOn
            ? (SafeFinite(W.TirePressureKPa) > 1.0 ? SafeFinite(W.TirePressureKPa) : SafeFinite(TireState.Tire[I].PressureKPa, 186.0))
            : SafeFinite(TireState.Params.ColdPressureKPa, 210.0);
        C.PressureBar = PressKPa * 0.01;
        const double StiffNPerRad = (SafeFinite(W.CorneringStiffnessNPerRad) > 1.0)
            ? SafeFinite(W.CorneringStiffnessNPerRad)
            : ((GripN > 1.0) ? (GripN / FMath::DegreesToRadians(C.AlphaPeakDeg)) : 0.0);
        C.CorneringStiffnessKNPerRad = StiffNPerRad * 0.001;
        C.GrainPct = FMath::Clamp(SafeFinite(W.Grain) * 100.0, 0.0, 100.0);
        C.WearPct = FMath::Clamp(SafeFinite(W.Wear) * 100.0, 0.0, 100.0);
        C.DebrisPct = FMath::Clamp(SafeFinite(W.TireDebris) * 100.0, 0.0, 100.0);

        C.TravelMm = SafeFinite(P.TravelM) * 1000.0;
        C.DamperVelMps = SafeFinite(P.VcompMps);
        C.SpringN = SafeFinite(P.SpringN);
        C.DamperN = SafeFinite(P.DamperN);
        C.ArbN = SafeFinite(P.ArbN);
        C.BumpStopN = SafeFinite(P.BumpStopN);
        C.CamberDeg = FMath::RadiansToDegrees(SafeFinite(P.CamberRad));
        C.ToeDeg = FMath::RadiansToDegrees(SafeFinite(P.ToeRad));

        C.DriveTorqueReqNm = SafeFinite(W.WheelDriveTorqueRequestNm);
        C.DriveTorqueDelivNm = SafeFinite(W.DriveN) * CornerR;
        SumWheelReqTorqueNm += C.DriveTorqueReqNm;
        SumWheelDelivTorqueNm += C.DriveTorqueDelivNm;
        if (I < 2) SumFrontDriveN += FMath::Abs(SafeFinite(W.DriveN));
        else SumRearDriveN += FMath::Abs(SafeFinite(W.DriveN));

        C.BrakePressureBar = SafeFinite(W.BrakePressureBar);
        C.BrakeTorqueNm = SafeFinite(W.BrakeTotalTorqueNm);
        C.BrakeFrictionTorqueNm = SafeFinite(W.BrakeFrictionTorqueNm);
        C.BrakeRegenTorqueNm = SafeFinite(W.BrakeRegenTorqueNm);
        SumRegenTorqueNm += C.BrakeRegenTorqueNm;
        C.RotorSurfaceC = SafeFinite(W.BrakeDiscSurfaceC, SafeFinite(W.DiscTempC, 40.0));
        C.RotorCoreC = SafeFinite(W.DiscTempC, C.RotorSurfaceC);
        C.PadC = SafeFinite(W.BrakePadC, C.RotorCoreC);
        C.FluidC = SafeFinite(W.BrakeFluidC, 40.0);
        C.BrakeFade = FMath::Clamp(SafeFinite(W.BrakeFade, 1.0), 0.0, 2.0);
        C.AbsScale = FMath::Clamp(SafeFinite(W.AbsScale, 1.0), 0.0, 1.0);
        C.AbsValveState = FMath::Clamp(TireState.BrakeControllerState.Abs[I].ValveState, 0, 2);
        C.bAbsActive = W.bAbsActive;
        C.bLocked = W.bWheelLocked || W.bBrakeLocked;
        C.bSpinning = W.bWheelSpinning;
        C.AlignTorqueNm = SafeFinite(W.AlignTorqueNm);

        MaxWet = FMath::Max(MaxWet, FMath::Clamp(SafeFinite(P.Wetness), 0.0, 1.0));
    }
    if (Contacts <= 0 && DerivedContacts > 0) S.Contacts = DerivedContacts;

    // --- 2. Powertrain, Drivetrain & Torque ---
    S.Gear = Powertrain.Gear;
    S.PendingGear = bIsGT3 ? TireState.PendingGear : Powertrain.Gear;
    S.bManualShift = TireState.bManualShiftMode;
    S.bLimiterActive = Powertrain.bLimiterActive;
    S.bOverRevProtected = Powertrain.bOverRevProtected;
    S.ShiftCut = FMath::Clamp(SafeFinite(Powertrain.ShiftCut, 1.0), 0.0, 1.0);
    S.ShiftBlip = FMath::Clamp(SafeFinite(Powertrain.ShiftBlip), 0.0, 1.0);
    S.ClutchEngagement = FMath::Clamp(SafeFinite(Powertrain.ClutchEngagement, 1.0), 0.0, 1.0);

    if (bIsGT3)
    {
        S.Rpm = SafeFinite(Powertrain.EngineRpm > 0.0 ? Powertrain.EngineRpm : TireState.EngineRpm);
        S.RedlineRpm = FMath::Max(1000.0, SafeFinite(Prof.RedlineRpm, 8600.0));
        S.TorqueDelivNm = SafeFinite(Powertrain.TorqueNm[0], SafeFinite(TireState.EngineTorqueNm));
        S.TorqueReqNm = (SafeFinite(Powertrain.EngineRequestedTorqueNm) > 0.0)
            ? SafeFinite(Powertrain.EngineRequestedTorqueNm)
            : S.TorqueDelivNm;
        S.TurboBoostNorm = FMath::Clamp(SafeFinite(Powertrain.TurboBoostNorm), 0.0, 1.0);
        S.TurboBoostBar = FMath::Max(0.0, SafeFinite(Powertrain.TurboBoostBar));
        S.LsdLockNm = SafeFinite(Powertrain.LsdLockTorqueNm);
    }
    else
    {
        S.EvFrontRpm = SafeFinite(Powertrain.Rpm[0]);
        S.EvRearLeftRpm = SafeFinite(Powertrain.Rpm[1]);
        S.EvRearRightRpm = SafeFinite(Powertrain.Rpm[2]);
        S.Rpm = FMath::Max(S.EvFrontRpm, 0.5 * (S.EvRearLeftRpm + S.EvRearRightRpm));
        S.RedlineRpm = TourUltra::RearMotor.MaxRpm;
        S.TorqueReqNm = SumWheelReqTorqueNm;
        S.TorqueDelivNm = SumWheelDelivTorqueNm;
        const double TotDriveN = SumFrontDriveN + SumRearDriveN;
        if (TotDriveN > 1.0)
        {
            S.EvFrontSplitPct = 100.0 * SumFrontDriveN / TotDriveN;
            S.EvRearSplitPct = 100.0 * SumRearDriveN / TotDriveN;
        }
        else
        {
            S.EvFrontSplitPct = 0.0;
            S.EvRearSplitPct = 0.0;
        }
        S.EvRegenTorqueNm = (SumRegenTorqueNm > 0.1)
            ? SumRegenTorqueNm
            : (FMath::Max(0.0, SafeFinite(Powertrain.RegenN)) * Prof.WheelRadiusM);
        S.EvBatterySocPct = FMath::Clamp(SafeFinite(Battery.Soc, 0.0) * 100.0, 0.0, 100.0);
        S.EvBatteryTempC = SafeFinite(TireState.RegenState.BatteryTempC, 25.0);
        S.EvThermalDerate = FMath::Clamp(1.0 - FMath::Max(0.0, S.EvBatteryTempC - 55.0) * 0.015, 0.5, 1.0);
    }
    S.PowerKW = SafeFinite(Powertrain.DriveW) * 0.001;
    S.PowerHP = S.PowerKW * 1.34102209;
    S.DcKW = SafeFinite(Powertrain.DCWatts) * 0.001;
    S.RegenKW = SafeFinite(Powertrain.RegenW) * 0.001;

    // --- 3. Aerodynamics & Chassis Kinematics ---
    const FVector SafeVel(SafeFinite(VelMps.X), SafeFinite(VelMps.Y), SafeFinite(VelMps.Z));
    S.AirspeedMps = SafeVel.Size();
    S.SpeedKph = SafeVel.Size2D() * 3.6;

    const FVector Fwd = CarRot.GetForwardVector();
    const FVector Right = CarRot.GetRightVector();
    const FVector Up = CarRot.GetUpVector();
    if (Ledger && FMath::IsFinite(Ledger->GravityN) && FMath::Abs(Ledger->GravityN) > 10.0)
    {
        const double InvWeightN = 1.0 / (MassKg * 9.81);
        S.AxG = SafeFinite((Ledger->Total | Fwd) * InvWeightN);
        S.AyG = SafeFinite((Ledger->Total | Right) * InvWeightN);
        S.AzG = SafeFinite((Ledger->Total | Up) * InvWeightN);
    }
    else
    {
        S.AxG = SafeFinite(HudLongGFallback);
        S.AyG = SafeFinite(HudLatGFallback);
        S.AzG = 0.0;
    }

    S.DownforceTotalN = FMath::Max(0.0, SafeFinite(Powertrain.DownN));
    S.DownforceFrontN = FMath::Max(0.0, SafeFinite(Powertrain.AeroWheelDownN[0]) + SafeFinite(Powertrain.AeroWheelDownN[1]));
    S.DownforceRearN = FMath::Max(0.0, SafeFinite(Powertrain.AeroWheelDownN[2]) + SafeFinite(Powertrain.AeroWheelDownN[3]));
    if (S.DownforceFrontN + S.DownforceRearN <= 1.e-3 && S.DownforceTotalN > 1.e-3)
    {
        const double FrShare = FMath::Clamp(SafeFinite(Prof.FrontAeroBalance, 0.40), 0.0, 1.0);
        S.DownforceFrontN = S.DownforceTotalN * FrShare;
        S.DownforceRearN = S.DownforceTotalN * (1.0 - FrShare);
    }
    const double SumAxleDownN = S.DownforceFrontN + S.DownforceRearN;
    S.AeroFrontBalPct = (SumAxleDownN > 1.0)
        ? FMath::Clamp(100.0 * S.DownforceFrontN / SumAxleDownN, 0.0, 100.0)
        : (FMath::Clamp(SafeFinite(Prof.FrontAeroBalance, 0.40), 0.0, 1.0) * 100.0);
    S.DragN = FMath::Max(0.0, SafeFinite(Powertrain.DragN));
    S.SideForceN = SafeFinite(Powertrain.AeroSideN);
    S.YawMomentNm = SafeFinite(Powertrain.AeroYawMomentNm);
    S.AeroDraftPct = FMath::Clamp(SafeFinite(TireState.AeroDraft) * 100.0, 0.0, 100.0);

    const double DynPressPa = 0.5 * TourUltra::FSpec::AirDensity * S.AirspeedMps * S.AirspeedMps;
    if (DynPressPa > 5.0)
    {
        S.LiveCdA = S.DragN / DynPressPa;
        S.LiveClA = S.DownforceTotalN / DynPressPa;
    }
    else
    {
        S.LiveCdA = bIsGT3 ? SafeFinite(Prof.BaseCdA, 0.95) : TourUltra::FSpec::CdA;
        S.LiveClA = bIsGT3 ? SafeFinite(Prof.BaseClA, 2.40) : TourUltra::FSpec::DownArea;
    }

    S.RideHeightFrontMm = SafeFinite(TireState.AeroRideHeightFrontM, 0.10) * 1000.0;
    S.RideHeightRearMm = SafeFinite(TireState.AeroRideHeightRearM, 0.10) * 1000.0;
    S.PitchDeg = FMath::RadiansToDegrees(SafeFinite(TireState.AeroPitchRad));
    S.RollDeg = FMath::RadiansToDegrees(SafeFinite(TireState.AeroRollRad));
    const double YawRadS = (FMath::Abs(SafeFinite(TireState.AssistYawRateRad)) > 1.e-6)
        ? SafeFinite(TireState.AssistYawRateRad)
        : SafeFinite(AngVelRad.Z);
    S.YawRateDegS = FMath::RadiansToDegrees(YawRadS);
    S.SideSlipBetaDeg = FMath::RadiansToDegrees(SafeFinite(TireState.AssistSideslipRad));
    S.AirbrakeDeployPct = FMath::Clamp(SafeFinite(Powertrain.AeroBrakeDeploy) * 100.0, 0.0, 100.0);
    S.AirbrakeExtraDownN = FMath::Max(0.0, SafeFinite(Powertrain.AeroBrakeExtraDownN));
    S.AirbrakeExtraDragN = FMath::Max(0.0, SafeFinite(Powertrain.AeroBrakeExtraDragN));

    // --- 4. Brakes, Steering/FFB & Electronic Assists ---
    S.BrakePedalPct = FMath::Clamp(SafeFinite(BrakeIn) * 100.0, 0.0, 100.0);
    S.BrakeEffectivePedalPct = FMath::Clamp(SafeFinite(Powertrain.BrakeEffectivePedal) * 100.0, 0.0, 100.0);
    S.BrakeMasterFrontBar = FMath::Max(0.0, SafeFinite(Powertrain.BrakePressureFront));
    S.BrakeMasterRearBar = FMath::Max(0.0, SafeFinite(Powertrain.BrakePressureRear));
    S.BrakeBiasFrontPct = FMath::Clamp(SafeFinite(Powertrain.BrakeEbdFrontShare, 0.60) * 100.0, 0.0, 100.0);
    S.BrakeFadeMin = FMath::Clamp(SafeFinite(Powertrain.BrakePadFadeMin, 1.0), 0.0, 2.0);
    S.bBrakeWarning = Powertrain.bBrakeWarning;

    S.SteerInputNorm = FMath::Clamp(SafeFinite(SteerInput), -1.0, 1.0);
    S.RoadWheelDeg = SafeFinite(RoadWheelDeg);
    S.RackRatio = FMath::Max(1.0, SafeFinite(RackRatio, 13.5));
    S.FrontAlignMzLeftNm = S.Corner[0].AlignTorqueNm;
    S.FrontAlignMzRightNm = S.Corner[1].AlignTorqueNm;
    S.FrontAlignMzSumNm = S.FrontAlignMzLeftNm + S.FrontAlignMzRightNm;
    const double LiveFfbNm = SafeFinite(Powertrain.SteeringWheelTorqueNm);
    const double LiveFfbNorm = SafeFinite(Powertrain.FfbNormalized);
    S.FfbRimTorqueNm = (FMath::Abs(LiveFfbNm) > 1.e-6) ? LiveFfbNm : SafeFinite(FfbNmFallback);
    S.FfbNormalizedPct = FMath::Clamp(((FMath::Abs(LiveFfbNorm) > 1.e-6) ? LiveFfbNorm : SafeFinite(FfbNormFallback)) * 100.0, -100.0, 100.0);

    S.Tc1Level = FMath::Clamp(SafeFinite(Powertrain.AssistTc1Level), 0.0, 1.0);
    S.Tc2Level = FMath::Clamp(SafeFinite(Powertrain.AssistTc2Level), 0.0, 1.0);
    S.EtcsLevel = FMath::Clamp(SafeFinite(Powertrain.AssistEtcsLevel), 0.0, 1.0);
    S.TcCutPct = FMath::Clamp(FMath::Max(SafeFinite(Powertrain.AssistTcCut), SafeFinite(Powertrain.AssistDriveCut)) * 100.0, 0.0, 100.0);
    S.bTcActive = Powertrain.bAssistTcActive;
    S.bTcIgnitionCut = Powertrain.bAssistTcIgnitionCutPulse;
    const TourBrakeController::EAbsMode ActiveAbsMode = Powertrain.AbsMode
        ? static_cast<TourBrakeController::EAbsMode>(FMath::Clamp(Powertrain.AbsLevel, 0, int32(TourBrakeController::EAbsMode::Strong)))
        : TourBrakeController::EAbsMode::Off;
    S.AbsLabel = TourBrakeController::AbsModeLabel(ActiveAbsMode);
    S.bAbsActive = Powertrain.bBrakeAbsActive;
    S.AbsIntensityPct = FMath::Clamp(SafeFinite(Powertrain.BrakeAbsIntensity) * 100.0, 0.0, 100.0);
    S.EscLevel = FMath::Clamp(SafeFinite(Powertrain.AssistEscLevel), 0.0, 1.0);
    S.EscYawMomentNm = SafeFinite(Powertrain.AssistEscYawMomentNm);
    S.bEscActive = Powertrain.bAssistEscActive;
    S.GripScale = FMath::Max(0.0, SafeFinite(GripScale, 1.0));
    const double WetFlag = (TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode) ? 1.0 : 0.0;
    S.WetnessPct = FMath::Clamp(FMath::Max(MaxWet, WetFlag) * 100.0, 0.0, 100.0);
    S.MaxDebrisPct = FMath::Clamp(SafeFinite(Powertrain.MaxTireDebris) * 100.0, 0.0, 100.0);

    return S;
}

FSnapshot ExtractSnapshot(const ATourDriver& FocusCar, const ATourDriver* SessionOwner)
{
    const ATourDriver* Owner = SessionOwner ? SessionOwner : &FocusCar;
    const FTourContactSim* Sim = FocusCar.GetContactSimReadOnly();
    const UBoxComponent* Chassis = FocusCar.GetChassisComponent();

    TourUltra::FContact Patches[4] = {};
    int32 Contacts = 4;
    double InnerStepMs = 1000.0 / 960.0;
    const TourContact::FForceLedger* Ledger = nullptr;
    if (Sim)
    {
        for (int32 I = 0; I < 4; ++I) Patches[I] = Sim->Patches[I];
        Contacts = Sim->Contacts;
        InnerStepMs = (Sim->InnerStepMs > 1.e-4) ? Sim->InnerStepMs : (1000.0 / FMath::Max(1, Sim->SolverInnerHz));
        Ledger = &Sim->Ledger;
    }

    const FQuat CarRot = FocusCar.GetActorQuat();
    const FVector VelMps = Chassis ? (Chassis->GetPhysicsLinearVelocity() * 0.01) : FVector(FocusCar.Speed / 3.6, 0.0, 0.0);
    const FVector AngVelRad = Chassis ? Chassis->GetPhysicsAngularVelocityInRadians() : FVector::ZeroVector;
    const auto& Veh = FocusCar.Vehicle();
    const FString VehName = (Veh.DisplayName && *Veh.DisplayName) ? FString(Veh.DisplayName) : FString(Veh.Id);
    const FString VehTag = (Veh.HudShortTag && *Veh.HudShortTag) ? FString(Veh.HudShortTag) : FString(Veh.Id);
    const FString DriverCode = FocusCar.GetDriverIdentity().ShortCode;
    const bool bIsSpectate = Owner->IsSpectatorSession() || (&FocusCar != Owner);
    const int32 FocusIdx = Owner->GetFocusCarIndex();
    const int32 FocusRank = Owner->IsMultiCarSession() ? Owner->GetCarRank(FocusIdx) : 1;
    const int32 TotalCars = FMath::Max(1, Owner->GetRaceCarCount());

    return ExtractSnapshotFromRaw(
        FocusCar.Powertrain,
        FocusCar.TireState,
        FocusCar.Battery,
        Patches,
        Ledger,
        FocusCar.GetWheelSlipStates(),
        CarRot,
        VelMps,
        AngVelRad,
        double(FocusCar.SteeringInput),
        FocusCar.Instruments.SteerDeg,
        Veh.SteeringRatio,
        double(FocusCar.ThrottleInput),
        double(FocusCar.BrakeInput),
        FocusCar.GripScale,
        FocusCar.GetSteeringWheelTorqueNm(),
        FocusCar.GetFfbNormalized(),
        FocusCar.Instruments.bHudAccelInit ? FocusCar.Instruments.HudLongG : FocusCar.Instruments.LongitudinalG,
        FocusCar.Instruments.bHudAccelInit ? FocusCar.Instruments.HudLatG : FocusCar.Instruments.LateralG,
        Contacts,
        FocusCar.GetSolverSubsteps(),
        InnerStepMs,
        VehName,
        VehTag,
        DriverCode,
        bIsSpectate,
        FocusIdx,
        FocusRank,
        TotalCars);
}

void UpdateOverlayState(FOverlayState& State, double Dt, const ATourDriver& OwnerCar, bool bForceRefresh)
{
    if (!State.bOpen)
    {
        return; // Strictly zero overhead when hidden.
    }
    const ATourDriver* Focus = OwnerCar.GetFocusedCar();
    if (!Focus) Focus = &OwnerCar;

    // Lightweight instantaneous status latches every tick while open so 20 ms TC/ABS spikes are visible.
    State.bLatchedAbsActive |= Focus->Powertrain.bBrakeAbsActive;
    State.bLatchedTcActive |= Focus->Powertrain.bAssistTcActive;
    State.bLatchedEscActive |= Focus->Powertrain.bAssistEscActive;
    State.bLatchedLimiter |= Focus->Powertrain.bLimiterActive;
    for (int32 I = 0; I < 4; ++I)
    {
        const double G = Focus->Powertrain.Wheel[I].CombinedG;
        if (FMath::IsFinite(G))
        {
            State.LatchedMaxUtilPct = FMath::Max(State.LatchedMaxUtilPct, G * 100.0);
        }
    }

    const int32 CurFocusIdx = OwnerCar.GetFocusCarIndex();
    const bool bFocusChanged = (CurFocusIdx != State.LastFocusCarIndex);
    const double SafeDt = (FMath::IsFinite(Dt) && Dt > 0.0) ? FMath::Min(Dt, 0.25) : 0.0;
    State.RefreshAccumS += SafeDt;

    if (!bForceRefresh && State.Snapshot.bValid && !bFocusChanged && State.RefreshAccumS < RefreshIntervalS)
    {
        return;
    }

    State.RefreshAccumS = bFocusChanged ? 0.0 : FMath::Fmod(State.RefreshAccumS, RefreshIntervalS);
    State.LastFocusCarIndex = CurFocusIdx;
    State.Snapshot = ExtractSnapshot(*Focus, &OwnerCar);
    State.Snapshot.bAbsActive |= State.bLatchedAbsActive;
    State.Snapshot.bTcActive |= State.bLatchedTcActive;
    State.Snapshot.bEscActive |= State.bLatchedEscActive;
    State.Snapshot.bLimiterActive |= State.bLatchedLimiter;
    State.bLatchedAbsActive = false;
    State.bLatchedTcActive = false;
    State.bLatchedEscActive = false;
    State.bLatchedLimiter = false;
    State.LatchedMaxUtilPct = 0.0;
    ++State.ExtractCount;
}

bool ToggleOpen(FOverlayState& State)
{
    State.bOpen = !State.bOpen;
    State.RefreshAccumS = 0.0;
    if (!State.bOpen)
    {
        State.bLatchedAbsActive = false;
        State.bLatchedTcActive = false;
        State.bLatchedEscActive = false;
        State.bLatchedLimiter = false;
        State.LatchedMaxUtilPct = 0.0;
    }
    return State.bOpen;
}

bool ToggleCompact(FOverlayState& State)
{
    State.bCompact = !State.bCompact;
    return State.bCompact;
}

bool ValidateSnapshotFinite(const FSnapshot& S, FString* OutError)
{
    auto Check = [&](double V, const TCHAR* Name) -> bool
    {
        if (!FMath::IsFinite(V))
        {
            if (OutError) *OutError = FString::Printf(TEXT("Non-finite field: %s"), Name);
            return false;
        }
        return true;
    };

    if (!Check(S.InnerStepMs, TEXT("InnerStepMs"))) return false;
    if (!Check(S.ShiftCut, TEXT("ShiftCut")) || !Check(S.ShiftBlip, TEXT("ShiftBlip")) || !Check(S.ClutchEngagement, TEXT("ClutchEngagement"))) return false;
    if (!Check(S.Rpm, TEXT("Rpm")) || !Check(S.RedlineRpm, TEXT("RedlineRpm"))) return false;
    if (!Check(S.TorqueReqNm, TEXT("TorqueReqNm")) || !Check(S.TorqueDelivNm, TEXT("TorqueDelivNm"))) return false;
    if (!Check(S.PowerKW, TEXT("PowerKW")) || !Check(S.PowerHP, TEXT("PowerHP")) || !Check(S.DcKW, TEXT("DcKW")) || !Check(S.RegenKW, TEXT("RegenKW"))) return false;
    if (!Check(S.TurboBoostNorm, TEXT("TurboBoostNorm")) || !Check(S.TurboBoostBar, TEXT("TurboBoostBar")) || !Check(S.LsdLockNm, TEXT("LsdLockNm"))) return false;
    if (!Check(S.EvFrontSplitPct, TEXT("EvFrontSplitPct")) || !Check(S.EvRearSplitPct, TEXT("EvRearSplitPct")) || !Check(S.EvRegenTorqueNm, TEXT("EvRegenTorqueNm"))) return false;
    if (!Check(S.EvBatterySocPct, TEXT("EvBatterySocPct")) || !Check(S.EvBatteryTempC, TEXT("EvBatteryTempC")) || !Check(S.EvThermalDerate, TEXT("EvThermalDerate"))) return false;
    if (!Check(S.SpeedKph, TEXT("SpeedKph")) || !Check(S.AirspeedMps, TEXT("AirspeedMps"))) return false;
    if (!Check(S.AxG, TEXT("AxG")) || !Check(S.AyG, TEXT("AyG")) || !Check(S.AzG, TEXT("AzG"))) return false;
    if (!Check(S.DownforceTotalN, TEXT("DownforceTotalN")) || !Check(S.DownforceFrontN, TEXT("DownforceFrontN")) || !Check(S.DownforceRearN, TEXT("DownforceRearN"))) return false;
    if (!Check(S.AeroFrontBalPct, TEXT("AeroFrontBalPct")) || !Check(S.DragN, TEXT("DragN")) || !Check(S.SideForceN, TEXT("SideForceN")) || !Check(S.YawMomentNm, TEXT("YawMomentNm"))) return false;
    if (!Check(S.LiveCdA, TEXT("LiveCdA")) || !Check(S.LiveClA, TEXT("LiveClA"))) return false;
    if (!Check(S.RideHeightFrontMm, TEXT("RideHeightFrontMm")) || !Check(S.RideHeightRearMm, TEXT("RideHeightRearMm"))) return false;
    if (!Check(S.PitchDeg, TEXT("PitchDeg")) || !Check(S.RollDeg, TEXT("RollDeg")) || !Check(S.YawRateDegS, TEXT("YawRateDegS")) || !Check(S.SideSlipBetaDeg, TEXT("SideSlipBetaDeg"))) return false;
    if (!Check(S.AirbrakeDeployPct, TEXT("AirbrakeDeployPct")) || !Check(S.AirbrakeExtraDownN, TEXT("AirbrakeExtraDownN")) || !Check(S.AirbrakeExtraDragN, TEXT("AirbrakeExtraDragN"))) return false;
    if (!Check(S.BrakePedalPct, TEXT("BrakePedalPct")) || !Check(S.BrakeEffectivePedalPct, TEXT("BrakeEffectivePedalPct"))) return false;
    if (!Check(S.BrakeMasterFrontBar, TEXT("BrakeMasterFrontBar")) || !Check(S.BrakeMasterRearBar, TEXT("BrakeMasterRearBar")) || !Check(S.BrakeBiasFrontPct, TEXT("BrakeBiasFrontPct")) || !Check(S.BrakeFadeMin, TEXT("BrakeFadeMin"))) return false;
    if (!Check(S.SteerInputNorm, TEXT("SteerInputNorm")) || !Check(S.RoadWheelDeg, TEXT("RoadWheelDeg")) || !Check(S.RackRatio, TEXT("RackRatio"))) return false;
    if (!Check(S.FrontAlignMzLeftNm, TEXT("FrontAlignMzLeftNm")) || !Check(S.FrontAlignMzRightNm, TEXT("FrontAlignMzRightNm")) || !Check(S.FrontAlignMzSumNm, TEXT("FrontAlignMzSumNm"))) return false;
    if (!Check(S.FfbRimTorqueNm, TEXT("FfbRimTorqueNm")) || !Check(S.FfbNormalizedPct, TEXT("FfbNormalizedPct"))) return false;
    if (!Check(S.Tc1Level, TEXT("Tc1Level")) || !Check(S.Tc2Level, TEXT("Tc2Level")) || !Check(S.EtcsLevel, TEXT("EtcsLevel")) || !Check(S.TcCutPct, TEXT("TcCutPct"))) return false;
    if (!Check(S.AbsIntensityPct, TEXT("AbsIntensityPct")) || !Check(S.EscLevel, TEXT("EscLevel")) || !Check(S.EscYawMomentNm, TEXT("EscYawMomentNm"))) return false;
    if (!Check(S.GripScale, TEXT("GripScale")) || !Check(S.WetnessPct, TEXT("WetnessPct")) || !Check(S.MaxDebrisPct, TEXT("MaxDebrisPct"))) return false;

    for (int32 I = 0; I < 4; ++I)
    {
        const FCornerSnapshot& C = S.Corner[I];
        const double Vals[] = {
            C.LoadN, C.UnsprungLoadN, C.FxN, C.FyN, C.FMagN,
            C.MuX, C.MuY, C.ThermalMuScale, C.SurfaceMu, C.SurfaceMuScale, C.GripUtilPct,
            C.SlipRatio, C.SlipAngleDeg, C.AlphaPeakDeg,
            C.TempInnerC, C.TempMidC, C.TempOuterC, C.FlashTempC, C.CarcassC, C.PressureBar, C.CorneringStiffnessKNPerRad,
            C.GrainPct, C.WearPct, C.DebrisPct,
            C.TravelMm, C.DamperVelMps, C.SpringN, C.DamperN, C.ArbN, C.BumpStopN, C.CamberDeg, C.ToeDeg,
            C.DriveTorqueReqNm, C.DriveTorqueDelivNm,
            C.BrakePressureBar, C.BrakeTorqueNm, C.BrakeFrictionTorqueNm, C.BrakeRegenTorqueNm,
            C.RotorSurfaceC, C.RotorCoreC, C.PadC, C.FluidC, C.BrakeFade, C.AbsScale, C.AlignTorqueNm
        };
        for (int32 K = 0; K < UE_ARRAY_COUNT(Vals); ++K)
        {
            if (!FMath::IsFinite(Vals[K]))
            {
                if (OutError) *OutError = FString::Printf(TEXT("Non-finite Corner[%d] field index %d"), I, K);
                return false;
            }
        }
    }
    return true;
}
} // namespace TourPhysicsDebug

namespace TourUI
{
namespace PhysicsDebugPalette
{
    // Semi-transparent dark engineering panel: rgba(10, 12, 16, 0.82).
    inline const C PanelBg     = RGB(0x0a0c10, 0.82f);
    inline const C TitleBg     = RGB(0x10141c, 0.94f);
    inline const C SubCardBg   = RGB(0x141820, 0.72f);
    inline const C SubHeaderBg = RGB(0x1b212c, 0.88f);
    inline const C ZebraBg     = RGB(0xffffff, 0.032f);
    inline const C OuterBorder = RGB(0xffffff, 0.22f);
    inline const C Hairline    = RGB(0xffffff, 0.11f);
    inline const C AccentAmber = RGB(0xffbd43, 1.0f);
    inline const C AccentCyan  = RGB(0x66d9ff, 1.0f);
    inline const C TextPri     = RGB(0xf5f7fa, 1.0f);
    inline const C TextSec     = RGB(0xa9b3c1, 1.0f);
    inline const C TextDim     = RGB(0x7c8796, 1.0f);
    inline const C OkGreen     = RGB(0x6fe39c, 1.0f);
    inline const C WarnAmber   = RGB(0xffb84d, 1.0f);
    inline const C CritRed     = RGB(0xff5a5f, 1.0f);
    inline const C PillBgWarn  = RGB(0x6e4614, 0.92f);
    inline const C PillBgCrit  = RGB(0x751a22, 0.92f);
    inline const C PillBgOk    = RGB(0x164a32, 0.85f);
    inline const C PillBgOff   = RGB(0x232934, 0.85f);
}

namespace
{
FString FormatGearToken(int32 Gear, bool bIsGT3, double SignedSpeedKph)
{
    if (!bIsGT3)
    {
        if (SignedSpeedKph < -0.8) return TEXT("R");
        return (FMath::Abs(SignedSpeedKph) < 0.5 && Gear == 0) ? TEXT("N") : TEXT("D");
    }
    if (Gear < 0) return TEXT("R");
    if (Gear == 0) return TEXT("N");
    return FString::FromInt(Gear);
}

C UtilizationColor(double UtilPct)
{
    if (UtilPct >= 97.0) return PhysicsDebugPalette::CritRed;
    if (UtilPct >= 86.0) return PhysicsDebugPalette::WarnAmber;
    if (UtilPct >= 70.0) return PhysicsDebugPalette::OkGreen;
    return PhysicsDebugPalette::TextPri;
}

C FlashTempColor(double FlashC)
{
    if (FlashC >= 125.0) return PhysicsDebugPalette::CritRed;
    if (FlashC >= 112.0) return PhysicsDebugPalette::WarnAmber;
    return PhysicsDebugPalette::TextPri;
}

C RotorTempColor(double TempC)
{
    if (TempC >= 750.0) return PhysicsDebugPalette::CritRed;
    if (TempC >= 550.0) return PhysicsDebugPalette::WarnAmber;
    if (TempC >= 200.0) return PhysicsDebugPalette::TextPri;
    return PhysicsDebugPalette::TextSec;
}

C FadeColor(double Fade)
{
    if (Fade < 0.85) return PhysicsDebugPalette::CritRed;
    if (Fade < 0.95) return PhysicsDebugPalette::WarnAmber;
    return PhysicsDebugPalette::OkGreen;
}

C SurfaceColor(int32 SurfaceKind)
{
    switch (SurfaceKind)
    {
    case int32(TourTire::ESurface::WetAsphalt):  return PhysicsDebugPalette::AccentCyan;
    case int32(TourTire::ESurface::Kerb):        return PhysicsDebugPalette::WarnAmber;
    case int32(TourTire::ESurface::Grass):
    case int32(TourTire::ESurface::Gravel):      return PhysicsDebugPalette::CritRed;
    case int32(TourTire::ESurface::PavedRunoff): return PhysicsDebugPalette::TextSec;
    default:                                     return PhysicsDebugPalette::OkGreen;
    }
}

void DrawPanelFrame(const FPanel& P, float X, float Y, float W, float H, C Fill, C Border, int Depth = 0)
{
    P.HudBox(X, Y, W, H, Fill, Depth);
    P.HudRuleH(X, Y, W, Border, Depth + 1);
    P.HudRuleH(X, Y + H - 1.f, W, Border, Depth + 1);
    P.HudRuleV(X, Y, H, Border, Depth + 1);
    P.HudRuleV(X + W - 1.f, Y, H, Border, Depth + 1);
}

void DrawSectionHeader(const FPanel& P, float X, float Y, float W, const FString& Title, const FString& RightMeta, C Accent)
{
    P.HudBox(X, Y, W, 20.f, PhysicsDebugPalette::SubHeaderBg, 1);
    P.HudBox(X, Y, 3.f, 20.f, Accent, 2);
    P.HudRuleH(X, Y + 19.f, W, PhysicsDebugPalette::Hairline, 2);
    P.HudText(X + 9.f, Y + 14.5f, Title, 11.5f, Accent, -1, "Bold", false, 3, W * 0.65f, 9.f);
    if (!RightMeta.IsEmpty())
    {
        P.HudText(X + W - 8.f, Y + 14.5f, RightMeta, 10.5f, PhysicsDebugPalette::TextSec, 1, "Bold", false, 3, W * 0.35f, 8.5f);
    }
}

void DrawStatusPill(const FPanel& P, float X, float Y, float W, float H, const FString& Text, C Bg, C Fg)
{
    P.HudBox(X, Y, W, H, Bg, 2);
    P.HudText(X + W * 0.5f, Y + H - 3.5f, Text, 10.5f, Fg, 0, "Bold", false, 3, W - 4.f, 8.f);
}

void DrawKVRow(const FPanel& P, float X, float Y, float W, const FString& Label, const FString& Value, C ValueCol, bool bZebra = false)
{
    if (bZebra)
    {
        P.HudBox(X + 1.f, Y - 13.5f, W - 2.f, 18.f, PhysicsDebugPalette::ZebraBg, 1);
    }
    P.HudText(X + 8.f, Y, Label, 11.f, PhysicsDebugPalette::TextSec, -1, "Bold", false, 3, W * 0.40f, 8.5f);
    P.HudText(X + W - 8.f, Y, Value, 11.5f, ValueCol, 1, "Bold", false, 3, W * 0.58f, 8.5f);
}

void DrawFullPhysicsDebug(const FPanel& P, const TourPhysicsDebug::FSnapshot& S)
{
    using namespace PhysicsDebugPalette;
    constexpr float PX = TourPhysicsDebug::FullDesignX; // 316
    constexpr float PY = TourPhysicsDebug::FullDesignY; // 148
    constexpr float PW = TourPhysicsDebug::FullDesignW; // 1196
    constexpr float PH = TourPhysicsDebug::FullDesignH; // 702

    FPanel::FScopedClip Clip(P, PX, PY, PW, PH);
    DrawPanelFrame(P, PX, PY, PW, PH, PanelBg, OuterBorder, 0);

    // --- TITLE BAR (H = 34) ---
    P.HudBox(PX + 1.f, PY + 1.f, PW - 2.f, 33.f, TitleBg, 1);
    P.HudBox(PX, PY, PW, 2.f, AccentAmber, 2);
    P.HudRuleH(PX, PY + 34.f, PW, OuterBorder, 2);

    const FString TitleLeft = TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u7269\u7406\u8C03\u8BD5 [%s]  \u00B7  %s"), TourPhysicsDebug::ToggleKeyLabel, *S.VehicleName.ToUpper())
        : FString::Printf(TEXT("PHYSICS DEBUG [%s]  \u00B7  %s"), TourPhysicsDebug::ToggleKeyLabel, *S.VehicleName.ToUpper());
    P.HudText(PX + 12.f, PY + 22.f, TitleLeft, 13.5f, TextPri, -1, "Bold", false, 3, 520.f, 10.f);

    const FString FocusBadge = S.bIsSpectate
        ? FString::Printf(TEXT("SPEC P%d %s"), S.FocusRank, *S.DriverCode)
        : FString(TEXT("PLAYER"));
    DrawStatusPill(P, PX + 544.f, PY + 8.f, 114.f, 18.f, FocusBadge, S.bIsSpectate ? PillBgWarn : PillBgOk, S.bIsSpectate ? AccentAmber : OkGreen);

    const C ContactCol = (S.Contacts == 4) ? OkGreen : ((S.Contacts >= 2) ? WarnAmber : CritRed);
    const FString SolverMeta = FString::Printf(TEXT("%.0f Hz (%d sub \u00B7 %.2f ms)  \u00B7  %d/4 GND"),
        S.InnerStepMs > 1.e-3 ? (1000.0 / S.InnerStepMs) : 960.0,
        S.SolverSubsteps, S.InnerStepMs, S.Contacts);
    P.HudText(PX + 670.f, PY + 22.f, SolverMeta, 11.5f, ContactCol, -1, "Bold", false, 3, 290.f, 9.f);

    const FString ModeHint = TourLoc::IsChinese()
        ? FString::Printf(TEXT("[%s] \u7CBE\u7B80\u6A21\u5F0F  \u00B7  17 Hz"), TourPhysicsDebug::ModeKeyLabel)
        : FString::Printf(TEXT("[%s] COMPACT  \u00B7  17 Hz"), TourPhysicsDebug::ModeKeyLabel);
    P.HudText(PX + PW - 12.f, PY + 22.f, ModeHint, 11.5f, AccentAmber, 1, "Bold", false, 3, 210.f, 9.f);

    // --- SECTION 1: TIRES & SUSPENSION 4-CORNER MATRIX (H = 304) ---
    const float S1X = PX + 10.f;
    const float S1Y = PY + 42.f;
    const float S1W = PW - 20.f; // 1176
    const float S1H = 302.f;
    DrawPanelFrame(P, S1X, S1Y, S1W, S1H, SubCardBg, Hairline, 1);

    const FString S1Title = TourLoc::Pick(
        TEXT("TIRES & SUSPENSION  (4-CORNER LIVE MATRIX)"),
        TEXT("\u8F6E\u80CE\u4E0E\u60AC\u6302  (\u56DB\u8F6E\u5B9E\u65F6\u77E9\u9635)"));
    const FString S1Meta = S.Corner[0].bThreeZone
        ? TEXT("PACEJKA MF6.2 + 3-ZONE THERMAL")
        : TEXT("FRICTION ELLIPSE + BULK THERMAL");
    DrawSectionHeader(P, S1X, S1Y, S1W, S1Title, S1Meta, AccentCyan);

    const float LabelColW = 196.f;
    const float CornerColW = (S1W - LabelColW) * 0.25f; // 245.f
    const float ColHeaderY = S1Y + 20.f;
    P.HudBox(S1X + 1.f, ColHeaderY, S1W - 2.f, 20.f, RGB(0x0e121a, 0.78f), 1);
    P.HudRuleH(S1X, ColHeaderY + 20.f, S1W, Hairline, 2);
    P.HudText(S1X + 8.f, ColHeaderY + 14.5f, TourLoc::Pick(TEXT("PARAMETER"), TEXT("\u53C2\u6570")), 10.5f, TextDim, -1, "Bold", false, 3, LabelColW - 12.f, 8.5f);

    static const TCHAR* CornerNames[4] = {
        TEXT("FL  FRONT LEFT"),
        TEXT("FR  FRONT RIGHT"),
        TEXT("RL  REAR LEFT"),
        TEXT("RR  REAR RIGHT")
    };
    for (int32 I = 0; I < 4; ++I)
    {
        const float CX = S1X + LabelColW + float(I) * CornerColW;
        P.HudRuleV(CX, ColHeaderY, S1H - 20.f, Hairline, 2);
        const C CornerHdrCol = S.Corner[I].bSupported ? AccentAmber : CritRed;
        P.HudText(CX + 8.f, ColHeaderY + 14.5f, CornerNames[I], 11.f, CornerHdrCol, -1, "Bold", false, 3, CornerColW - 60.f, 8.5f);
        const FString ContactStr = S.Corner[I].bSupported ? TEXT("GND") : TEXT("AIR");
        P.HudText(CX + CornerColW - 8.f, ColHeaderY + 14.5f, ContactStr, 10.5f, S.Corner[I].bSupported ? OkGreen : CritRed, 1, "Bold", false, 3, 46.f, 8.5f);
    }

    const float RowStartY = ColHeaderY + 20.f;
    const float RowH = 20.f; // 13 rows * 20 = 260 px (exact fit inside 302 - 40 = 262 px!)
    const FString RowLabels[13] = {
        TourLoc::Pick(TEXT("Load Fz / Unsprung"), TEXT("\u5782\u5411\u8F7D\u8377 Fz / \u7C27\u4E0B")),
        TourLoc::Pick(TEXT("Force Fx / Fy"),      TEXT("\u7EB5/\u6A2A\u5411\u529B Fx / Fy")),
        TourLoc::Pick(TEXT("Resultant |F| / Util"), TEXT("\u5408\u529B |F| / \u6293\u5730\u5229\u7528\u7387")),
        TourLoc::Pick(TEXT("Eff Mu  MuX / MuY"),  TEXT("\u6709\u6548\u6469\u64E6\u7CFB\u6570 \u03BCx/\u03BCy")),
        TourLoc::Pick(TEXT("ThermMu / SurfMu"),   TEXT("\u70ED\u8870\u7CFB\u6570 / \u8DEF\u9762 \u03BC")),
        TourLoc::Pick(TEXT("Slip \u03BA / \u03B1 vs \u03B1_pk"), TEXT("\u6ED1\u79FB\u7387 \u03BA / \u4FA7\u504F\u89D2 \u03B1")),
        S.Corner[0].bThreeZone
            ? TourLoc::Pick(TEXT("Tread I / M / O (\u00B0C)"), TEXT("\u80CE\u9762\u4E09\u533A \u5185/\u4E2D/\u5916"))
            : TourLoc::Pick(TEXT("Tread Bulk (\u00B0C)"),      TEXT("\u80CE\u9762\u6E29\u5EA6 (\u00B0C)")),
        TourLoc::Pick(TEXT("Flash / Carcass (\u00B0C)"), TEXT("\u8868\u5C42\u95EA\u6E29 / \u80CE\u4F53")),
        TourLoc::Pick(TEXT("Press / LatStiff K"), TEXT("\u80CE\u538B / \u4FA7\u504F\u521A\u5EA6 K")),
        TourLoc::Pick(TEXT("Grain / Wear / Debr"), TEXT("\u9897\u7C92 / \u78E8\u635F / \u788E\u5C51")),
        TourLoc::Pick(TEXT("Susp Trav / DampV"),  TEXT("\u60AC\u6302\u884C\u7A0B / \u963B\u5C3C\u901F\u5EA6")),
        TourLoc::Pick(TEXT("Spr / Dmp / ARB / Bmp"), TEXT("\u5F39\u7C27/\u963B\u5C3C/\u9632\u503E/\u9650\u4F4D")),
        TourLoc::Pick(TEXT("Dyn Camber / Toe"),   TEXT("\u52A8\u6001\u5916\u503E / \u524D\u675F"))
    };

    for (int32 R = 0; R < 13; ++R)
    {
        const float RY = RowStartY + float(R) * RowH;
        if ((R % 2) == 1)
        {
            P.HudBox(S1X + 1.f, RY, S1W - 2.f, RowH, ZebraBg, 1);
        }
        const float BaseY = RY + 14.5f;
        P.HudText(S1X + 8.f, BaseY, RowLabels[R], 10.8f, TextSec, -1, "Bold", false, 3, LabelColW - 14.f, 8.5f);

        for (int32 I = 0; I < 4; ++I)
        {
            const TourPhysicsDebug::FCornerSnapshot& Cr = S.Corner[I];
            const float CX = S1X + LabelColW + float(I) * CornerColW;
            const float ValX = CX + CornerColW - 8.f;
            const float CellW = CornerColW - 14.f;

            FString CellText;
            C CellCol = TextPri;

            switch (R)
            {
            case 0:
                CellText = FString::Printf(TEXT("%.0f N  (%.0f)"), Cr.LoadN, Cr.UnsprungLoadN);
                CellCol = Cr.bSupported ? TextPri : CritRed;
                break;
            case 1:
                CellText = FString::Printf(TEXT("%+.0f / %+.0f N"), Cr.FxN, Cr.FyN);
                CellCol = TextPri;
                break;
            case 2:
                CellText = FString::Printf(TEXT("%.0f N  (%.1f%%)"), Cr.FMagN, Cr.GripUtilPct);
                CellCol = UtilizationColor(Cr.GripUtilPct);
                break;
            case 3:
                CellText = Cr.bThreeZone
                    ? FString::Printf(TEXT("%.2f / %.2f"), Cr.MuX, Cr.MuY)
                    : FString::Printf(TEXT("Peak %.2f"), Cr.MuY);
                CellCol = (FMath::Max(Cr.MuX, Cr.MuY) < 0.80) ? WarnAmber : TextPri;
                break;
            case 4:
                CellText = FString::Printf(TEXT("%.2fx \u00B7 %.2f %s"),
                    Cr.ThermalMuScale, Cr.SurfaceMu, TourPhysicsDebug::SurfaceShortTag(Cr.SurfaceKind));
                CellCol = SurfaceColor(Cr.SurfaceKind);
                break;
            case 5:
            {
                const bool bOverSlip = (FMath::Abs(Cr.SlipAngleDeg) > Cr.AlphaPeakDeg) || (FMath::Abs(Cr.SlipRatio) > 0.14);
                CellText = FString::Printf(TEXT("%+.3f \u00B7 %+.1f\u00B0/%.1f\u00B0"),
                    Cr.SlipRatio, Cr.SlipAngleDeg, Cr.AlphaPeakDeg);
                CellCol = Cr.bLocked ? CritRed : (bOverSlip ? WarnAmber : TextPri);
                break;
            }
            case 6:
            {
                const double AvgT = (Cr.TempInnerC + Cr.TempMidC + Cr.TempOuterC) / 3.0;
                CellText = Cr.bThreeZone
                    ? FString::Printf(TEXT("%.0f / %.0f / %.0f \u00B0C"), Cr.TempInnerC, Cr.TempMidC, Cr.TempOuterC)
                    : FString::Printf(TEXT("%.1f \u00B0C"), Cr.TempMidC);
                CellCol = HudThermalColor(AvgT, Cr.OptLowC, Cr.OptHighC);
                break;
            }
            case 7:
                CellText = FString::Printf(TEXT("%.0f / %.0f \u00B0C"), Cr.FlashTempC, Cr.CarcassC);
                CellCol = FlashTempColor(Cr.FlashTempC);
                break;
            case 8:
                CellText = FString::Printf(TEXT("%.2f Bar \u00B7 %.0f kN/r"), Cr.PressureBar, Cr.CorneringStiffnessKNPerRad);
                CellCol = TextPri;
                break;
            case 9:
                CellText = FString::Printf(TEXT("%.1f%% \u00B7 %.1f%% \u00B7 %.0f%%"), Cr.GrainPct, Cr.WearPct, Cr.DebrisPct);
                CellCol = (Cr.DebrisPct > 15.0 || Cr.GrainPct > 25.0) ? WarnAmber : TextSec;
                break;
            case 10:
                CellText = FString::Printf(TEXT("%+.1f mm \u00B7 %+.2f m/s"), Cr.TravelMm, Cr.DamperVelMps);
                CellCol = (FMath::Abs(Cr.TravelMm) > 95.0) ? WarnAmber : TextPri;
                break;
            case 11:
                CellText = FString::Printf(TEXT("%.0f / %+.0f / %+.0f / %.0f"), Cr.SpringN, Cr.DamperN, Cr.ArbN, Cr.BumpStopN);
                CellCol = (Cr.BumpStopN > 100.0) ? WarnAmber : TextSec;
                break;
            case 12:
                CellText = FString::Printf(TEXT("%+.2f\u00B0 / %+.2f\u00B0"), Cr.CamberDeg, Cr.ToeDeg);
                CellCol = TextPri;
                break;
            default:
                break;
            }
            P.HudText(ValX, BaseY, CellText, 11.2f, CellCol, 1, "Bold", false, 3, CellW, 8.5f);
        }
    }

    // --- LOWER HALF: 2 COLUMNS (Y = S1Y + S1H + 10 = 502, H = 338 -> bottom = 840 < 850) ---
    const float LowY = S1Y + S1H + 10.f;
    const float ColGap = 12.f;
    const float LeftX = S1X;
    const float ColW = (S1W - ColGap) * 0.5f; // 582.f
    const float RightX = LeftX + ColW + ColGap;

    // --- SECTION 2 (LEFT TOP): POWERTRAIN & DRIVETRAIN (H = 160) ---
    const float S2H = 160.f;
    DrawPanelFrame(P, LeftX, LowY, ColW, S2H, SubCardBg, Hairline, 1);
    DrawSectionHeader(P, LeftX, LowY, ColW,
        TourLoc::Pick(TEXT("POWERTRAIN & DRIVETRAIN"), TEXT("\u52A8\u529B\u4E0E\u4F20\u52A8")),
        S.bIsGT3 ? (S.bTurbocharged ? TEXT("GT3 TWIN-TURBO RWD") : TEXT("GT3 NA RWD")) : TEXT("TRI-MOTOR AWD EV"),
        AccentAmber);

    const float S2Y0 = LowY + 34.f;
    const float KVStep = 20.5f;
    const FString GearStr = FormatGearToken(S.Gear, S.bIsGT3, S.SpeedKph);
    const FString PendStr = FormatGearToken(S.PendingGear, S.bIsGT3, S.SpeedKph);
    const FString ModeStr = S.bManualShift ? TEXT("MAN") : TEXT("AUTO");
    const FString GearRowVal = S.bIsGT3
        ? FString::Printf(TEXT("G%s -> %s \u00B7 %s \u00B7 CL %.0f%% \u00B7 CUT %.2f \u00B7 BLP %.2f"),
            *GearStr, *PendStr, *ModeStr, S.ClutchEngagement * 100.0, S.ShiftCut, S.ShiftBlip)
        : FString::Printf(TEXT("%s \u00B7 %s \u00B7 DIRECT DRIVE"), *GearStr, *ModeStr);
    const C GearRowCol = (S.bLimiterActive || S.bOverRevProtected) ? CritRed : ((S.ShiftCut < 0.95 || S.ShiftBlip > 0.05) ? WarnAmber : TextPri);
    DrawKVRow(P, LeftX, S2Y0 + 0.f * KVStep, ColW,
        TourLoc::Pick(TEXT("Gear / Shift / Clutch"), TEXT("\u6863\u4F4D / \u6362\u6863 / \u79BB\u5408")), GearRowVal, GearRowCol, false);

    const double RpmPct = (S.RedlineRpm > 1.0) ? (100.0 * S.Rpm / S.RedlineRpm) : 0.0;
    const FString RpmVal = S.bIsGT3
        ? FString::Printf(TEXT("%.0f / %.0f RPM  (%.1f%%)%s"),
            S.Rpm, S.RedlineRpm, RpmPct, S.bLimiterActive ? TEXT(" [LIM]") : TEXT(""))
        : FString::Printf(TEXT("F %.0f \u00B7 RL %.0f \u00B7 RR %.0f RPM"), S.EvFrontRpm, S.EvRearLeftRpm, S.EvRearRightRpm);
    DrawKVRow(P, LeftX, S2Y0 + 1.f * KVStep, ColW,
        TourLoc::Pick(TEXT("RPM / Redline"), TEXT("\u8F6C\u901F / \u7EA2\u7EBF")), RpmVal,
        (S.bLimiterActive || RpmPct > 95.0) ? CritRed : (RpmPct > 88.0 ? WarnAmber : TextPri), true);

    const FString TrqVal = S.bIsGT3
        ? FString::Printf(TEXT("Req %.0f / Deliv %.0f N\u00B7m"), S.TorqueReqNm, S.TorqueDelivNm)
        : FString::Printf(TEXT("Req %.0f / Deliv %.0f N\u00B7m (Wheel)"), S.TorqueReqNm, S.TorqueDelivNm);
    DrawKVRow(P, LeftX, S2Y0 + 2.f * KVStep, ColW,
        TourLoc::Pick(TEXT("Torque Req / Deliv"), TEXT("\u8BF7\u6C42/\u8F93\u51FA\u626D\u77E9")), TrqVal, TextPri, false);

    const FString PwrVal = S.bIsGT3
        ? FString::Printf(TEXT("%.1f kW  (%.1f HP)"), S.PowerKW, S.PowerHP)
        : FString::Printf(TEXT("%.1f kW (%.0f HP) \u00B7 DC %+.0f \u00B7 REG %.0f kW"), S.PowerKW, S.PowerHP, S.DcKW, S.RegenKW);
    DrawKVRow(P, LeftX, S2Y0 + 3.f * KVStep, ColW,
        TourLoc::Pick(TEXT("Instant Power"), TEXT("\u77AC\u65F6\u529F\u7387")), PwrVal, S.RegenKW > 5.0 ? OkGreen : TextPri, true);

    const FString WhlTrqVal = FString::Printf(TEXT("%.0f / %.0f / %.0f / %.0f N\u00B7m"),
        S.Corner[0].DriveTorqueDelivNm, S.Corner[1].DriveTorqueDelivNm,
        S.Corner[2].DriveTorqueDelivNm, S.Corner[3].DriveTorqueDelivNm);
    DrawKVRow(P, LeftX, S2Y0 + 4.f * KVStep, ColW,
        TourLoc::Pick(TEXT("Wheel Drive FL/FR/RL/RR"), TEXT("\u56DB\u8F6E\u9A71\u52A8\u626D\u77E9")), WhlTrqVal, TextPri, false);

    if (S.bIsGT3)
    {
        const FString BoostLsdVal = S.bTurbocharged
            ? FString::Printf(TEXT("Boost %.2f Bar (%.0f%%) \u00B7 LSD Lock %.0f N\u00B7m"),
                S.TurboBoostBar, S.TurboBoostNorm * 100.0, S.LsdLockNm)
            : FString::Printf(TEXT("NA (0.00 Bar) \u00B7 LSD Lock %.0f N\u00B7m"), S.LsdLockNm);
        DrawKVRow(P, LeftX, S2Y0 + 5.f * KVStep, ColW,
            TourLoc::Pick(TEXT("Turbo Boost / LSD"), TEXT("\u6DA1\u8F6E\u589E\u538B / LSD")), BoostLsdVal,
            S.bTurbocharged && S.TurboBoostNorm > 0.7 ? AccentCyan : TextPri, true);
    }
    else
    {
        const FString EvVal = FString::Printf(TEXT("%.0fF/%.0fR \u00B7 Reg %.0f N\u00B7m \u00B7 SoC %.1f%% \u00B7 Der %.2fx (%.0f\u00B0C)"),
            S.EvFrontSplitPct, S.EvRearSplitPct, S.EvRegenTorqueNm, S.EvBatterySocPct, S.EvThermalDerate, S.EvBatteryTempC);
        DrawKVRow(P, LeftX, S2Y0 + 5.f * KVStep, ColW,
            TourLoc::Pick(TEXT("EV Split / Regen / Batt"), TEXT("\u7535\u9A71\u5206\u914D / \u56DE\u6536 / \u7535\u6C60")), EvVal,
            S.EvThermalDerate < 0.95 ? WarnAmber : OkGreen, true);
    }

    // --- SECTION 3 (LEFT BOTTOM): AERODYNAMICS & CHASSIS KINEMATICS (H = 170) ---
    const float S3Y = LowY + S2H + 8.f;
    const float S3H = 170.f;
    DrawPanelFrame(P, LeftX, S3Y, ColW, S3H, SubCardBg, Hairline, 1);
    DrawSectionHeader(P, LeftX, S3Y, ColW,
        TourLoc::Pick(TEXT("AERODYNAMICS & CHASSIS"), TEXT("\u7A7A\u6C14\u52A8\u529B\u5B66\u4E0E\u5E95\u76D8")),
        FString::Printf(TEXT("L/D %.2f"), S.LiveCdA > 1.e-4 ? (S.LiveClA / S.LiveCdA) : 0.0),
        AccentCyan);

    const float S3Y0 = S3Y + 34.f;
    const float S3Step = 20.5f;
    DrawKVRow(P, LeftX, S3Y0 + 0.f * S3Step, ColW,
        TourLoc::Pick(TEXT("Speed / 3D Airspeed"), TEXT("\u8F66\u901F / 3D \u7A7A\u901F")),
        FString::Printf(TEXT("%.1f km/h  \u00B7  %.2f m/s"), S.SpeedKph, S.AirspeedMps), TextPri, false);
    DrawKVRow(P, LeftX, S3Y0 + 1.f * S3Step, ColW,
        TourLoc::Pick(TEXT("Accel Ax / Ay / Az"), TEXT("\u4E09\u8F74\u52A0\u901F\u5EA6 (g)")),
        FString::Printf(TEXT("%+.2f / %+.2f / %+.2f g"), S.AxG, S.AyG, S.AzG),
        (FMath::Abs(S.AyG) > 1.8 || FMath::Abs(S.AxG) > 1.8) ? AccentAmber : TextPri, true);
    DrawKVRow(P, LeftX, S3Y0 + 2.f * S3Step, ColW,
        TourLoc::Pick(TEXT("Downforce Tot (F / R)"), TEXT("\u603B\u4E0B\u538B\u529B (\u524D/\u540E\u5E73\u8861)")),
        FString::Printf(TEXT("%.0f N  (%.0f F / %.0f R \u00B7 %.1f%% F)"),
            S.DownforceTotalN, S.DownforceFrontN, S.DownforceRearN, S.AeroFrontBalPct), TextPri, false);
    DrawKVRow(P, LeftX, S3Y0 + 3.f * S3Step, ColW,
        TourLoc::Pick(TEXT("Drag / Side / Draft"), TEXT("\u98CE\u963B / \u4FA7\u529B / \u5C3E\u6D41")),
        FString::Printf(TEXT("%.0f N \u00B7 Side %+.0f N \u00B7 Draft %.0f%%"),
            S.DragN, S.SideForceN, S.AeroDraftPct), S.AeroDraftPct > 5.0 ? AccentCyan : TextPri, true);
    DrawKVRow(P, LeftX, S3Y0 + 4.f * S3Step, ColW,
        TourLoc::Pick(TEXT("Live Coeffs CdA / ClA"), TEXT("\u5B9E\u65F6\u7CFB\u6570 CdA / ClA")),
        FString::Printf(TEXT("CdA %.3f m\u00B2  \u00B7  ClA %.3f m\u00B2"), S.LiveCdA, S.LiveClA), AccentCyan, false);
    DrawKVRow(P, LeftX, S3Y0 + 5.f * S3Step, ColW,
        TourLoc::Pick(TEXT("RideH F/R \u00B7 Pitch/Roll"), TEXT("\u79BB\u5730\u95F4\u9699 \u00B7 \u4FEF\u4EF0/\u4FA7\u503E")),
        FString::Printf(TEXT("%.1f / %.1f mm \u00B7 P %+.2f\u00B0 R %+.2f\u00B0"),
            S.RideHeightFrontMm, S.RideHeightRearMm, S.PitchDeg, S.RollDeg),
        (S.RideHeightFrontMm < 25.0) ? WarnAmber : TextPri, true);
    const FString YawAirVal = S.bIsGT3
        ? FString::Printf(TEXT("Yaw %+.1f \u00B0/s \u00B7 \u03B2 %+.2f\u00B0 \u00B7 Mz %+.0f N\u00B7m"), S.YawRateDegS, S.SideSlipBetaDeg, S.YawMomentNm)
        : FString::Printf(TEXT("Yaw %+.1f\u00B0/s \u00B7 \u03B2 %+.2f\u00B0 \u00B7 AirBrk %.0f%% (+%.0fN)"),
            S.YawRateDegS, S.SideSlipBetaDeg, S.AirbrakeDeployPct, S.AirbrakeExtraDownN);
    DrawKVRow(P, LeftX, S3Y0 + 6.f * S3Step, ColW,
        S.bIsGT3
            ? TourLoc::Pick(TEXT("YawRate / Beta / AeroMz"), TEXT("\u6A2A\u6446\u89D2\u901F / \u8D28\u5FC3\u4FA7\u504F"))
            : TourLoc::Pick(TEXT("Yaw / Beta / Airbrake"), TEXT("\u6A2A\u6446 / \u4FA7\u504F / \u7A7A\u6C14\u5239\u8F66")),
        YawAirVal, (!S.bIsGT3 && S.AirbrakeDeployPct > 5.0) ? AccentAmber : TextPri, false);

    // --- SECTION 4 (RIGHT TOP): BRAKES 4-CORNER (H = 194) ---
    const float S4H = 194.f;
    DrawPanelFrame(P, RightX, LowY, ColW, S4H, SubCardBg, Hairline, 1);
    DrawSectionHeader(P, RightX, LowY, ColW,
        TourLoc::Pick(TEXT("BRAKES  (FL / FR / RL / RR)"), TEXT("\u5236\u52A8\u7CFB\u7EDF  (\u56DB\u8F6E\u76D1\u63A7)")),
        FString::Printf(TEXT("BIAS %.1f%% F \u00B7 FADE %.2fx"), S.BrakeBiasFrontPct, S.BrakeFadeMin),
        S.bBrakeWarning ? CritRed : AccentAmber);

    DrawKVRow(P, RightX, LowY + 34.f, ColW,
        TourLoc::Pick(TEXT("Pedal / Master Press"), TEXT("\u8E0F\u677F / \u4E3B\u7F38\u6CB9\u538B")),
        FString::Printf(TEXT("In %.0f%% (Eff %.0f%%) \u00B7 F %.1f / R %.1f Bar"),
            S.BrakePedalPct, S.BrakeEffectivePedalPct, S.BrakeMasterFrontBar, S.BrakeMasterRearBar),
        S.BrakePedalPct > 5.0 ? AccentAmber : TextPri, false);

    // 4-Corner Brake Mini-Table
    const float BTblY = LowY + 42.f;
    const float BLblW = 122.f;
    const float BColW = (ColW - BLblW) * 0.25f; // 115.f
    P.HudBox(RightX + 1.f, BTblY, ColW - 2.f, 18.f, RGB(0x0e121a, 0.78f), 1);
    P.HudRuleH(RightX, BTblY, ColW, Hairline, 2);
    P.HudRuleH(RightX, BTblY + 18.f, ColW, Hairline, 2);
    static const TCHAR* ShortCorners[4] = { TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR") };
    for (int32 I = 0; I < 4; ++I)
    {
        const float CX = RightX + BLblW + float(I) * BColW;
        P.HudRuleV(CX, BTblY, S4H - 42.f, Hairline, 2);
        P.HudText(CX + BColW * 0.5f, BTblY + 13.f, ShortCorners[I], 10.5f, AccentAmber, 0, "Bold", false, 3, BColW - 6.f, 8.5f);
    }

    const FString BRows[6] = {
        TourLoc::Pick(TEXT("Torque (N\u00B7m)"),  TEXT("\u5236\u52A8\u626D\u77E9")),
        TourLoc::Pick(TEXT("Pressure (Bar)"),     TEXT("\u5206\u6CF5\u6CB9\u538B")),
        TourLoc::Pick(TEXT("Rotor S/C (\u00B0C)"), TEXT("\u76D8\u8868/\u82AF\u6E29")),
        TourLoc::Pick(TEXT("Pad/Fluid (\u00B0C)"), TEXT("\u76D8\u7247/\u6CB9\u6E29")),
        TourLoc::Pick(TEXT("Fade Mult"),          TEXT("\u70ED\u8870\u7CFB\u6570")),
        TourLoc::Pick(TEXT("ABS / Valve"),        TEXT("ABS / \u9600\u4F53"))
    };
    const float BRowStartY = BTblY + 18.f;
    const float BRowH = 22.f; // 6 * 22 = 132 px -> 42 + 18 + 132 = 192 <= 194 px
    for (int32 R = 0; R < 6; ++R)
    {
        const float RY = BRowStartY + float(R) * BRowH;
        if ((R % 2) == 1) P.HudBox(RightX + 1.f, RY, ColW - 2.f, BRowH, ZebraBg, 1);
        const float BaseY = RY + 15.f;
        P.HudText(RightX + 8.f, BaseY, BRows[R], 10.5f, TextSec, -1, "Bold", false, 3, BLblW - 12.f, 8.f);

        for (int32 I = 0; I < 4; ++I)
        {
            const TourPhysicsDebug::FCornerSnapshot& Cr = S.Corner[I];
            const float CX = RightX + BLblW + float(I) * BColW;
            FString Txt;
            C Col = TextPri;
            switch (R)
            {
            case 0:
                Txt = FString::Printf(TEXT("%.0f"), Cr.BrakeTorqueNm);
                Col = (Cr.BrakeTorqueNm > 50.0) ? AccentAmber : TextSec;
                break;
            case 1:
                Txt = FString::Printf(TEXT("%.1f"), Cr.BrakePressureBar);
                Col = (Cr.BrakePressureBar > 5.0) ? TextPri : TextSec;
                break;
            case 2:
                Txt = FString::Printf(TEXT("%.0f / %.0f"), Cr.RotorSurfaceC, Cr.RotorCoreC);
                Col = RotorTempColor(Cr.RotorSurfaceC);
                break;
            case 3:
                Txt = FString::Printf(TEXT("%.0f / %.0f"), Cr.PadC, Cr.FluidC);
                Col = (Cr.FluidC > 220.0) ? CritRed : ((Cr.PadC > 550.0) ? WarnAmber : TextSec);
                break;
            case 4:
                Txt = FString::Printf(TEXT("%.2fx"), Cr.BrakeFade);
                Col = FadeColor(Cr.BrakeFade);
                break;
            case 5:
                Txt = Cr.bLocked
                    ? FString(TEXT("LOCK!"))
                    : FString::Printf(TEXT("%.2f %s"), Cr.AbsScale, TourPhysicsDebug::AbsValveShortTag(Cr.AbsValveState));
                Col = Cr.bLocked ? CritRed : (Cr.bAbsActive || Cr.AbsValveState == 2 ? WarnAmber : TextSec);
                break;
            default:
                break;
            }
            P.HudText(CX + BColW - 6.f, BaseY, Txt, 11.f, Col, 1, "Bold", false, 3, BColW - 10.f, 8.f);
        }
    }

    // --- SECTION 5 (RIGHT BOTTOM): STEERING, FFB & ELECTRONIC ASSISTS (H = 136) ---
    const float S5Y = LowY + S4H + 8.f;
    const float S5H = 136.f;
    DrawPanelFrame(P, RightX, S5Y, ColW, S5H, SubCardBg, Hairline, 1);
    DrawSectionHeader(P, RightX, S5Y, ColW,
        TourLoc::Pick(TEXT("STEERING, FFB & ASSISTS"), TEXT("\u8F6C\u5411 / \u529B\u53CD\u9988 / \u7535\u63A7")),
        FString::Printf(TEXT("RACK %.1f:1"), S.RackRatio),
        AccentAmber);

    const float S5Y0 = S5Y + 34.f;
    const float S5Step = 21.f;
    DrawKVRow(P, RightX, S5Y0 + 0.f * S5Step, ColW,
        TourLoc::Pick(TEXT("Steer In / Road Angle"), TEXT("\u8F6C\u5411\u8F93\u5165 / \u524D\u8F6E\u8F6C\u89D2")),
        FString::Printf(TEXT("In %+.0f%%  \u00B7  Wheel %+.2f\u00B0  \u00B7  Rack %.1f:1"),
            S.SteerInputNorm * 100.0, S.RoadWheelDeg, S.RackRatio), TextPri, false);

    DrawKVRow(P, RightX, S5Y0 + 1.f * S5Step, ColW,
        TourLoc::Pick(TEXT("Align Torque Mz (FL/FR)"), TEXT("\u56DE\u6B63\u529B\u77E9 Mz (FL/FR)")),
        FString::Printf(TEXT("%+.1f / %+.1f N\u00B7m  (\u03A3 %+.1f)"),
            S.FrontAlignMzLeftNm, S.FrontAlignMzRightNm, S.FrontAlignMzSumNm), TextPri, true);

    // Row 3: 960 Hz FFB Rim Torque + compact bidirectional bar
    const float FfbY = S5Y0 + 2.f * S5Step;
    P.HudText(RightX + 8.f, FfbY, TourLoc::Pick(TEXT("960Hz FFB Rim Torque"), TEXT("960Hz \u65B9\u5411\u76D8\u529B\u53CD\u9988")),
        11.f, TextSec, -1, "Bold", false, 3, 195.f, 8.5f);
    const float BarX = RightX + 216.f;
    const float BarW = 148.f;
    const float BarY = FfbY - 9.f;
    P.HudBox(BarX, BarY, BarW, 8.f, RGB(0x090b0f, 0.95f), 2);
    P.HudRuleV(BarX + BarW * 0.5f, BarY - 1.f, 10.f, OuterBorder, 3);
    const float FfbFrac = FMath::Clamp(float(S.FfbNormalizedPct) / 100.f, -1.f, 1.f);
    if (FMath::Abs(FfbFrac) > 0.01f)
    {
        const float HalfW = BarW * 0.5f;
        const float FillW = FMath::Abs(FfbFrac) * HalfW;
        const float FillX = (FfbFrac >= 0.f) ? (BarX + HalfW) : (BarX + HalfW - FillW);
        const C BarCol = (FMath::Abs(FfbFrac) > 0.92f) ? CritRed : AccentCyan;
        P.HudBox(FillX, BarY + 1.f, FillW, 6.f, BarCol, 3);
    }
    P.HudText(RightX + ColW - 8.f, FfbY,
        FString::Printf(TEXT("%+.2f N\u00B7m (%+.0f%%)"), S.FfbRimTorqueNm, S.FfbNormalizedPct),
        11.5f, FMath::Abs(S.FfbNormalizedPct) > 92.0 ? CritRed : AccentCyan, 1, "Bold", false, 3, 200.f, 8.5f);

    // Row 4: Assists live status badges (TC1/TC2 or eTCS, ABS, ESC)
    const float AidY = S5Y0 + 3.f * S5Step;
    P.HudBox(RightX + 1.f, AidY - 13.5f, ColW - 2.f, 19.f, ZebraBg, 1);
    const FString TcStr = S.bIsGT3
        ? FString::Printf(TEXT("TC %d/%d Cut %.0f%%%s"),
            FMath::RoundToInt32(S.Tc1Level * 10.0), FMath::RoundToInt32(S.Tc2Level * 10.0),
            S.TcCutPct, S.bTcIgnitionCut ? TEXT("*") : TEXT(""))
        : FString::Printf(TEXT("eTCS %d Cut %.0f%%"), FMath::RoundToInt32(S.EtcsLevel * 10.0), S.TcCutPct);
    const FString AbsStr = FString::Printf(TEXT("ABS %s %s"), *S.AbsLabel, S.bAbsActive ? TEXT("ACT") : TEXT("RDY"));
    const FString EscStr = FString::Printf(TEXT("ESC %+.0f N\u00B7m"), S.EscYawMomentNm);
    DrawStatusPill(P, RightX + 8.f,   AidY - 12.f, 186.f, 16.f, TcStr,  S.bTcActive ? PillBgWarn : PillBgOff, S.bTcActive ? AccentAmber : TextSec);
    DrawStatusPill(P, RightX + 202.f, AidY - 12.f, 182.f, 16.f, AbsStr, S.bAbsActive ? PillBgCrit : PillBgOff, S.bAbsActive ? CritRed : TextSec);
    DrawStatusPill(P, RightX + 392.f, AidY - 12.f, 182.f, 16.f, EscStr, S.bEscActive ? PillBgWarn : PillBgOff, S.bEscActive ? AccentAmber : TextSec);

    // Row 5: Environment
    DrawKVRow(P, RightX, S5Y0 + 4.f * S5Step + 1.f, ColW,
        TourLoc::Pick(TEXT("GripScale / Wet / Debris"), TEXT("\u6293\u5730\u500D\u7387 / \u6E7F\u5EA6 / \u788E\u5C51")),
        FString::Printf(TEXT("Grip %.2fx \u00B7 Wet %.0f%% \u00B7 Debris %.0f%%"),
            S.GripScale, S.WetnessPct, S.MaxDebrisPct),
        (S.WetnessPct > 1.0) ? AccentCyan : (S.MaxDebrisPct > 10.0 ? WarnAmber : TextPri), false);
}

void DrawCompactPhysicsDebug(const FPanel& P, const TourPhysicsDebug::FSnapshot& S)
{
    using namespace PhysicsDebugPalette;
    constexpr float PX = TourPhysicsDebug::CompactDesignX; // 1480
    constexpr float PY = TourPhysicsDebug::CompactDesignY; // 384
    constexpr float PW = TourPhysicsDebug::CompactDesignW; // 408
    constexpr float PH = TourPhysicsDebug::CompactDesignH; // 500

    FPanel::FScopedClip Clip(P, PX, PY, PW, PH);
    DrawPanelFrame(P, PX, PY, PW, PH, PanelBg, OuterBorder, 0);

    // Title Bar
    P.HudBox(PX + 1.f, PY + 1.f, PW - 2.f, 30.f, TitleBg, 1);
    P.HudBox(PX, PY, PW, 2.f, AccentAmber, 2);
    P.HudRuleH(PX, PY + 31.f, PW, OuterBorder, 2);
    P.HudText(PX + 10.f, PY + 20.5f,
        FString::Printf(TEXT("PHYSICS [%s] \u00B7 %s"), TourPhysicsDebug::ToggleKeyLabel, *S.VehicleTag),
        12.5f, TextPri, -1, "Bold", false, 3, 240.f, 9.5f);
    P.HudText(PX + PW - 10.f, PY + 20.5f,
        FString::Printf(TEXT("[%s] FULL"), TourPhysicsDebug::ModeKeyLabel),
        11.f, AccentAmber, 1, "Bold", false, 3, 140.f, 9.f);

    // Compact 4-Corner Tire Summary
    const float TTop = PY + 36.f;
    DrawSectionHeader(P, PX + 6.f, TTop, PW - 12.f,
        TourLoc::Pick(TEXT("TIRES (FL/FR/RL/RR)"), TEXT("\u8F6E\u80CE\u56DB\u8F6E")),
        FString::Printf(TEXT("%d/4 GND"), S.Contacts), AccentCyan);
    const float TblY = TTop + 22.f;
    const float LblW = 76.f;
    const float CW = (PW - 12.f - LblW) * 0.25f;
    static const TCHAR* CN[4] = { TEXT("FL"), TEXT("FR"), TEXT("RL"), TEXT("RR") };
    for (int32 I = 0; I < 4; ++I)
    {
        P.HudText(PX + 6.f + LblW + (float(I) + 0.5f) * CW, TblY + 11.f, CN[I], 10.5f, AccentAmber, 0, "Bold", false, 3, CW - 4.f, 8.f);
    }
    P.HudRuleH(PX + 6.f, TblY + 15.f, PW - 12.f, Hairline, 2);

    const TCHAR* CRows[6] = { TEXT("Fz (N)"), TEXT("Util %"), TEXT("MuX/Y"), TEXT("\u03BA / \u03B1\u00B0"), TEXT("Temp\u00B0C"), TEXT("Bar") };
    for (int32 R = 0; R < 6; ++R)
    {
        const float RY = TblY + 16.f + float(R) * 19.f;
        if ((R % 2) == 1) P.HudBox(PX + 6.f, RY, PW - 12.f, 19.f, ZebraBg, 1);
        P.HudText(PX + 10.f, RY + 13.5f, CRows[R], 10.5f, TextSec, -1, "Bold", false, 3, LblW - 8.f, 8.f);
        for (int32 I = 0; I < 4; ++I)
        {
            const auto& Cr = S.Corner[I];
            FString V;
            C Col = TextPri;
            switch (R)
            {
            case 0: V = FString::Printf(TEXT("%.0f"), Cr.LoadN); Col = Cr.bSupported ? TextPri : CritRed; break;
            case 1: V = FString::Printf(TEXT("%.0f%%"), Cr.GripUtilPct); Col = UtilizationColor(Cr.GripUtilPct); break;
            case 2: V = FString::Printf(TEXT("%.2f"), Cr.MuY); break;
            case 3: V = FString::Printf(TEXT("%+.0f/%+.1f"), Cr.SlipRatio * 100.0, Cr.SlipAngleDeg); break;
            case 4:
            {
                const double AvgT = (Cr.TempInnerC + Cr.TempMidC + Cr.TempOuterC) / 3.0;
                V = FString::Printf(TEXT("%.0f"), AvgT);
                Col = HudThermalColor(AvgT, Cr.OptLowC, Cr.OptHighC);
                break;
            }
            case 5: V = FString::Printf(TEXT("%.2f"), Cr.PressureBar); break;
            default: break;
            }
            P.HudText(PX + 6.f + LblW + float(I + 1) * CW - 4.f, RY + 13.5f, V, 10.5f, Col, 1, "Bold", false, 3, CW - 6.f, 8.f);
        }
    }

    // Powertrain / Aero / Brakes+FFB Condensed Rows
    float CurY = TblY + 136.f;
    DrawSectionHeader(P, PX + 6.f, CurY, PW - 12.f,
        TourLoc::Pick(TEXT("POWERTRAIN & AERO"), TEXT("\u52A8\u529B\u4E0E\u7A7A\u529B")), TEXT(""), AccentAmber);
    CurY += 34.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("Gear / RPM / Power"),
        FString::Printf(TEXT("G%s \u00B7 %.0f \u00B7 %.0f kW"), *FormatGearToken(S.Gear, S.bIsGT3, S.SpeedKph), S.Rpm, S.PowerKW), TextPri, false);
    CurY += 20.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, S.bIsGT3 ? TEXT("Torque / LSD / Boost") : TEXT("Split / SoC / Regen"),
        S.bIsGT3
            ? FString::Printf(TEXT("%.0fNm \u00B7 LSD %.0f \u00B7 %.2fB"), S.TorqueDelivNm, S.LsdLockNm, S.TurboBoostBar)
            : FString::Printf(TEXT("%.0f/%.0f \u00B7 %.0f%% \u00B7 %.0fNm"), S.EvFrontSplitPct, S.EvRearSplitPct, S.EvBatterySocPct, S.EvRegenTorqueNm),
        TextPri, true);
    CurY += 20.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("Downforce (Bal) / Drag"),
        FString::Printf(TEXT("%.0fN (%.0f%%F) / %.0fN"), S.DownforceTotalN, S.AeroFrontBalPct, S.DragN), TextPri, false);
    CurY += 20.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("CdA / ClA \u00B7 RideH F/R"),
        FString::Printf(TEXT("%.2f/%.2f \u00B7 %.0f/%.0fmm"), S.LiveCdA, S.LiveClA, S.RideHeightFrontMm, S.RideHeightRearMm), AccentCyan, true);
    CurY += 20.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("Accel Ax / Ay / Beta"),
        FString::Printf(TEXT("%+.2f / %+.2f g \u00B7 %+.1f\u00B0"), S.AxG, S.AyG, S.SideSlipBetaDeg), TextPri, false);

    CurY += 14.f;
    DrawSectionHeader(P, PX + 6.f, CurY, PW - 12.f,
        TourLoc::Pick(TEXT("BRAKES, FFB & ASSISTS"), TEXT("\u5236\u52A8 / \u529B\u53CD\u9988 / \u7535\u63A7")), TEXT(""), AccentCyan);
    CurY += 34.f;
    const double MaxRotorC = FMath::Max(FMath::Max(S.Corner[0].RotorSurfaceC, S.Corner[1].RotorSurfaceC),
        FMath::Max(S.Corner[2].RotorSurfaceC, S.Corner[3].RotorSurfaceC));
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("Brake Bar / Bias / Max\u00B0C"),
        FString::Printf(TEXT("%.0f/%.0fB \u00B7 %.0f%%F \u00B7 %.0f\u00B0C"), S.BrakeMasterFrontBar, S.BrakeMasterRearBar, S.BrakeBiasFrontPct, MaxRotorC),
        RotorTempColor(MaxRotorC), false);
    CurY += 20.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("Steer / Mz / 960Hz FFB"),
        FString::Printf(TEXT("%+.1f\u00B0 \u00B7 %+.0fNm \u00B7 %+.1fNm"), S.RoadWheelDeg, S.FrontAlignMzSumNm, S.FfbRimTorqueNm), AccentCyan, true);
    CurY += 20.f;
    DrawKVRow(P, PX + 6.f, CurY, PW - 12.f, TEXT("TC Cut / ABS / ESC"),
        FString::Printf(TEXT("TC %.0f%% \u00B7 ABS %s \u00B7 ESC %+.0f"), S.TcCutPct, S.bAbsActive ? TEXT("ACT") : TEXT("OFF"), S.EscYawMomentNm),
        (S.bAbsActive || S.bTcActive || S.bEscActive) ? WarnAmber : TextSec, false);
}
} // namespace

void FPanel::DrawPhysicsDebug(const ATourDriver& Car) const
{
    if (!Car.IsPhysicsDebugOpen())
    {
        return; // Zero overhead when hidden.
    }

    const TourPhysicsDebug::FPanelRect R = TourPhysicsDebug::ComputePanelRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Car.IsPhysicsDebugOpen(), Car.IsPhysicsDebugCompact(),
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (!R.bVisible)
    {
        return;
    }

    const TourPhysicsDebug::FOverlayState& State = Car.GetPhysicsDebugState();
    const TourPhysicsDebug::FSnapshot* SnapPtr = State.Snapshot.bValid ? &State.Snapshot : nullptr;
    TourPhysicsDebug::FSnapshot FallbackSnap;
    if (!SnapPtr)
    {
        const ATourDriver* Focus = Car.GetFocusedCar();
        FallbackSnap = TourPhysicsDebug::ExtractSnapshot(Focus ? *Focus : Car, &Car);
        SnapPtr = &FallbackSnap;
    }

    if (R.bCompact)
    {
        DrawCompactPhysicsDebug(*this, *SnapPtr);
    }
    else
    {
        DrawFullPhysicsDebug(*this, *SnapPtr);
    }
}
} // namespace TourUI

#if WITH_DEV_AUTOMATION_TESTS
namespace
{
struct FDebugBox2F
{
    float X, Y, W, H;
    bool Intersects(const FDebugBox2F& O) const
    {
        return X < O.X + O.W && X + W > O.X && Y < O.Y + O.H && Y + H > O.Y;
    }
};
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysicsDebugOverlayTest, "UnrealTour.HUD.PhysicsDebugOverlay",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourPhysicsDebugOverlayTest::RunTest(const FString&)
{
    using namespace TourPhysicsDebug;
    using namespace TourHudLayout;
    using TourSettings::EPerfOverlayMode;

    // 1. Default OFF state & clean toggles (open/close and full/compact).
    FOverlayState State;
    TestFalse(TEXT("Physics debug defaults to OFF"), State.bOpen);
    TestFalse(TEXT("Physics debug defaults to FULL mode"), State.bCompact);
    TestEqual(TEXT("Zero extracts before opening"), State.ExtractCount, uint64(0));

    TestTrue(TEXT("ToggleOpen turns overlay ON"), ToggleOpen(State));
    TestTrue(TEXT("State.bOpen is true after toggle"), State.bOpen);
    TestTrue(TEXT("ToggleCompact switches to Compact"), ToggleCompact(State));
    TestTrue(TEXT("State.bCompact is true"), State.bCompact);
    TestFalse(TEXT("Second ToggleCompact returns to Full"), ToggleCompact(State));
    TestFalse(TEXT("Second ToggleOpen turns overlay OFF"), ToggleOpen(State));
    TestFalse(TEXT("State.bOpen is false after second toggle"), State.bOpen);

    // 2. Layout non-overlap contract across 720p, 1080p, 1440p, 16:10, and 4K (Full & Compact).
    const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
    const FTourHudRect Footer8 = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
    const FTourPerfOverlayRect Perf8 = ComputePerfOverlayRect(SafeFrameW, SafeFrameH,
        EPerfOverlayMode::Detailed, true, true, false, false, false, 8, true);
    const FDebugBox2F ExistingBoxes[] = {
        {Order8.X, Order8.Y, Order8.W, Order8.H},
        {Footer8.X, Footer8.Y, Footer8.W, Footer8.H},
        {Perf8.X, Perf8.Y, Perf8.W, Perf8.H},
        {StartLightsX, StartLightsY, StartLightsW, StartLightsH},
        {AlertBannerX, AlertBannerY, AlertBannerW, AlertBannerH},
        {TimingX, TimingY, TimingW, TimingH},
        {MinimapX, MinimapY, MinimapW, MinimapH},
        {StripX, StripY, StripW, StripH},
    };
    struct FResSpec { const TCHAR* Name; float W, H; };
    const FResSpec Resolutions[] = {
        {TEXT("720p"),  1280.f, 720.f},
        {TEXT("1080p"), 1920.f, 1080.f},
        {TEXT("1440p"), 2560.f, 1440.f},
        {TEXT("16:10"), 1920.f, 1200.f},
        {TEXT("4K"),    3840.f, 2160.f},
    };
    for (const FResSpec& Res : Resolutions)
    {
        const float Scale = FMath::Min(Res.W / SafeFrameW, Res.H / SafeFrameH);
        const float VW = Res.W / Scale;
        const float VH = Res.H / Scale;
        for (bool bCompact : {false, true})
        {
            const FPanelRect R = ComputePanelRect(VW, VH, true, bCompact, false, false, false);
            TestTrue(*FString::Printf(TEXT("%s %s visible"), Res.Name, bCompact ? TEXT("Compact") : TEXT("Full")), R.bVisible);
            TestTrue(*FString::Printf(TEXT("%s %s inside safe frame"), Res.Name, bCompact ? TEXT("Compact") : TEXT("Full")),
                R.X >= 0.f && R.Y >= 0.f && R.X + R.W <= SafeFrameW && R.Y + R.H <= SafeFrameH);
            const FDebugBox2F PanelBox{R.X, R.Y, R.W, R.H};
            for (int32 B = 0; B < UE_ARRAY_COUNT(ExistingBoxes); ++B)
            {
                TestFalse(*FString::Printf(TEXT("%s %s no overlap with HUD box %d"), Res.Name, bCompact ? TEXT("Compact") : TEXT("Full"), B),
                    PanelBox.Intersects(ExistingBoxes[B]));
            }
        }
        TestFalse(TEXT("Hidden when bOpen==false"), ComputePanelRect(VW, VH, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Hidden in Menu"), ComputePanelRect(VW, VH, true, false, true, false, false).bVisible);
        TestFalse(TEXT("Hidden in Settings"), ComputePanelRect(VW, VH, true, false, false, true, false).bVisible);
        TestFalse(TEXT("Hidden in Inspect"), ComputePanelRect(VW, VH, true, false, false, false, true).bVisible);
    }

    // 3. Real live physics extraction for GT3 (Huracan GT3 & BMW M4 GT3 Twin-Turbo) and SU7 Ultra + 100% read-only verification.
    auto RunVehicleExtractionCheck = [&](ETourVehicleId VehId, bool bSpectateMode, double BrakePedal) -> bool
    {
        const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::ByKind(VehId);
        TourUltra::FVehicleState VS;
        VS.ApplyProfile(TourVehicleRegistry::MakeProfile(Entry));
        VS.bAeroGT = true;
        VS.bAssists = true;
        VS.bSurfaceActive = true;
        VS.bSteeringActive = true;
        VS.bWheelDynamics = true;
        VS.bUseTireMF62 = Entry.bGT3();
        VS.AeroRideHeightFrontM = 0.052;
        VS.AeroRideHeightRearM = 0.060;
        VS.AeroPitchRad = -0.012;
        VS.AeroRollRad = 0.022;
        VS.AssistYawRateRad = 0.35;
        VS.AssistSideslipRad = -0.028;

        TourUltra::FBattery Batt;
        TourUltra::FContact Patches[4] = {};
        const double SpeedMps = 55.0; // 198 km/h
        const double WeightPerCorner = VS.Profile.MassKg * 9.81 * 0.25;
        for (int32 I = 0; I < 4; ++I)
        {
            Patches[I].LoadN = WeightPerCorner * ((I % 2 == 0) ? 1.22 : 0.78);
            Patches[I].SpeedMps = SpeedMps;
            Patches[I].SlipAngleRad = -0.075; // ~4.3 deg cornering
            Patches[I].Asphalt = true;
            Patches[I].GripScale = 1.0;
            Patches[I].SurfaceKind = int32(TourTire::ESurface::DryAsphalt);
            Patches[I].TravelM = 0.018;
            Patches[I].VcompMps = -0.12;
            Patches[I].SpringN = Patches[I].LoadN * 0.92;
            Patches[I].DamperN = -140.0;
            Patches[I].ArbN = (I % 2 == 0) ? 450.0 : -450.0;
            Patches[I].CamberRad = (I < 2) ? -0.035 : -0.045;
            Patches[I].ToeRad = (I >= 2) ? 0.004 : -0.001;
            VS.UnsprungTireLoadN[I] = Patches[I].LoadN;
        }
        if (Entry.bGT3())
        {
            VS.Gear = 4;
            VS.PendingGear = 4;
            VS.EngineRpm = 6800.0;
            VS.ClutchEngagement = 1.0;
        }

        TourUltra::FOutput Out;
        const double Throttle = (BrakePedal > 0.1) ? 0.0 : 0.85;
        for (int32 StepIdx = 0; StepIdx < 30; ++StepIdx)
        {
            Out = TourUltra::Step(Patches, SpeedMps, Throttle, BrakePedal, Batt, &VS, 1.0 / 120.0);
        }

        // Snapshot raw bytes BEFORE extraction to prove 100% read-only zero-side-effect invariant.
        TArray<uint8> VsBefore, OutBefore, BattBefore;
        VsBefore.SetNumUninitialized(sizeof(TourUltra::FVehicleState));
        OutBefore.SetNumUninitialized(sizeof(TourUltra::FOutput));
        BattBefore.SetNumUninitialized(sizeof(TourUltra::FBattery));
        FMemory::Memcpy(VsBefore.GetData(), &VS, sizeof(TourUltra::FVehicleState));
        FMemory::Memcpy(OutBefore.GetData(), &Out, sizeof(TourUltra::FOutput));
        FMemory::Memcpy(BattBefore.GetData(), &Batt, sizeof(TourUltra::FBattery));

        const FSnapshot Snap = ExtractSnapshotFromRaw(
            Out, VS, Batt, Patches, nullptr, nullptr,
            FQuat::Identity, FVector(SpeedMps, -1.5, 0.0), FVector(0.0, 0.0, 0.35),
            0.38, 5.2, Entry.SteeringRatio, Throttle, BrakePedal, 1.0,
            6.5, 0.27, 0.45, -1.42, 4, 8, 1000.0 / 960.0,
            FString(Entry.DisplayName), FString(Entry.HudShortTag), TEXT("TST"),
            bSpectateMode, bSpectateMode ? 2 : 0, bSpectateMode ? 3 : 1, bSpectateMode ? 8 : 1);

        // Verify zero physics state mutation (exact byte parity).
        TestEqual(*FString::Printf(TEXT("%s FVehicleState untouched after extraction"), Entry.Id),
            FMemory::Memcmp(VsBefore.GetData(), &VS, sizeof(TourUltra::FVehicleState)), 0);
        TestEqual(*FString::Printf(TEXT("%s FOutput untouched after extraction"), Entry.Id),
            FMemory::Memcmp(OutBefore.GetData(), &Out, sizeof(TourUltra::FOutput)), 0);
        TestEqual(*FString::Printf(TEXT("%s FBattery untouched after extraction"), Entry.Id),
            FMemory::Memcmp(BattBefore.GetData(), &Batt, sizeof(TourUltra::FBattery)), 0);

        FString FiniteErr;
        TestTrue(*FString::Printf(TEXT("%s snapshot all fields finite (%s)"), Entry.Id, *FiniteErr),
            ValidateSnapshotFinite(Snap, &FiniteErr));
        TestTrue(*FString::Printf(TEXT("%s snapshot marked valid"), Entry.Id), Snap.bValid);
        TestEqual(*FString::Printf(TEXT("%s spectate flag propagated"), Entry.Id), Snap.bIsSpectate, bSpectateMode);
        TestTrue(*FString::Printf(TEXT("%s realistic downforce > 500 N at 198 km/h"), Entry.Id), Snap.DownforceTotalN > 500.0);
        TestTrue(*FString::Printf(TEXT("%s realistic drag > 500 N at 198 km/h"), Entry.Id), Snap.DragN > 500.0);
        TestTrue(*FString::Printf(TEXT("%s realistic live CdA > 0.3"), Entry.Id), Snap.LiveCdA > 0.3 && Snap.LiveCdA < 3.0);
        TestTrue(*FString::Printf(TEXT("%s realistic live ClA > 0.2"), Entry.Id), Snap.LiveClA > 0.2 && Snap.LiveClA < 5.0);
        if (Throttle > 0.5)
        {
            TestTrue(*FString::Printf(TEXT("%s positive power > 50 kW under throttle"), Entry.Id), Snap.PowerKW > 50.0);
            TestTrue(*FString::Printf(TEXT("%s positive torque under throttle"), Entry.Id), Snap.TorqueDelivNm > 50.0);
        }
        else
        {
            TestTrue(*FString::Printf(TEXT("%s positive brake master pressure under braking"), Entry.Id), Snap.BrakeMasterFrontBar > 5.0);
        }
        for (int32 I = 0; I < 4; ++I)
        {
            const FCornerSnapshot& C = Snap.Corner[I];
            TestTrue(*FString::Printf(TEXT("%s Corner[%d] Fz > 1000 N"), Entry.Id, I), C.LoadN > 1000.0);
            TestTrue(*FString::Printf(TEXT("%s Corner[%d] realistic Mu in [0.8, 2.2]"), Entry.Id, I),
                C.MuY >= 0.8 && C.MuY <= 2.2 && C.MuX >= 0.8 && C.MuX <= 2.2);
            TestTrue(*FString::Printf(TEXT("%s Corner[%d] positive |F| while cornering"), Entry.Id, I), C.FMagN > 500.0);
            TestTrue(*FString::Printf(TEXT("%s Corner[%d] realistic tire temp & pressure"), Entry.Id, I),
                C.TempMidC > 20.0 && C.TempMidC < 200.0 && C.PressureBar > 1.0 && C.PressureBar < 3.5);
            TestTrue(*FString::Printf(TEXT("%s Corner[%d] realistic brake rotor temp"), Entry.Id, I),
                C.RotorSurfaceC >= 20.0 && C.RotorSurfaceC < 1200.0);
        }
        if (Entry.bGT3())
        {
            TestTrue(*FString::Printf(TEXT("%s GT3 3-zone thermal active"), Entry.Id), Snap.Corner[0].bThreeZone);
            if (Entry.bTurbocharged && Throttle > 0.5)
            {
                TestTrue(*FString::Printf(TEXT("%s twin-turbo boost > 0.1 Bar under WOT"), Entry.Id), Snap.TurboBoostBar > 0.1);
            }
        }
        else
        {
            TestTrue(*FString::Printf(TEXT("%s SU7 EV battery SoC in (0, 100]"), Entry.Id), Snap.EvBatterySocPct > 0.0 && Snap.EvBatterySocPct <= 100.0);
            if (BrakePedal > 0.5)
            {
                TestTrue(*FString::Printf(TEXT("%s SU7 EV active airbrake deploys under braking"), Entry.Id), Snap.AirbrakeDeployPct > 1.0);
            }
        }
        return true;
    };

    RunVehicleExtractionCheck(ETourVehicleId::HuracanGt3, false, 0.0);
    RunVehicleExtractionCheck(ETourVehicleId::Porsche992Gt3R, true, 0.0);
    RunVehicleExtractionCheck(ETourVehicleId::BmwM4Gt3, false, 0.0);
    RunVehicleExtractionCheck(ETourVehicleId::Su7Ultra, false, 0.0);
    RunVehicleExtractionCheck(ETourVehicleId::Su7Ultra, true, 0.85);

    return true;
}
#endif
