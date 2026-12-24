#include "TourBrakeController.h"

namespace TourBrakeController
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

inline double Clamp(double V, double Lo, double Hi)
{
    return FMath::Clamp(FiniteOr(V, Lo), Lo, Hi);
}

double SmoothStep01(double X)
{
    const double C = FMath::Clamp(X, 0., 1.);
    return C * C * (3. - 2. * C);
}
}

FControllerConfig FControllerConfig::GT3Race()
{
    FControllerConfig C;
    C.Hardware = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
    C.Thermal = TourBrakeThermal::FTuning::GT3Sprint();
    C.Pedal.AnalogDeadzone = .04;
    C.Pedal.AnalogExponent = 1.0;
    C.Pedal.KeyboardAttackPerS = 9.;
    C.Pedal.KeyboardReleasePerS = 14.;
    C.Pedal.AnalogAttackPerS = 24.;
    C.Pedal.AnalogReleasePerS = 18.;
    C.Pedal.bProgressiveDigital = true;
    C.Pedal.bBrakeAssist = true;
    C.Pedal.AssistPressThreshold = .72;
    C.Pedal.AssistReleaseThreshold = .30;
    C.Pedal.AssistPressRatePerS = 5.;
    C.Pedal.AssistTargetPedal = 1.;
    C.Abs.bEnabled = true;
    C.Abs.TargetSlip = .10;
    C.Abs.LowSlip = .088;
    C.Abs.HighSlip = .135;
    C.Abs.ApplyRatePerS = 5.;
    C.Abs.ReleaseRatePerS = 35.;
    C.Abs.FeedForwardGain = 1.0;
    C.Abs.FeedbackGain = 10.;
    C.Abs.MinScale = .02;
    C.Abs.MinSpeedMps = 2.0;
    C.Abs.HighSpeedSlipReduction = .008;
    C.Abs.HighSpeedRefMps = 90.;
    C.Abs.LateralSlipPenalty = .25;
    C.Abs.SplitMuGain = .15;
    C.Abs.DutySmoothingPerS = 20.;
    C.Abs.bCycling = true;
    C.Ebd.bEnabled = true;
    C.Ebd.BaseFrontShare = .668;
    C.Ebd.MinFrontShare = .55;
    C.Ebd.MaxFrontShare = .76;
    C.Ebd.LoadTransferGain = .55;
    C.Ebd.CapacityGain = .35;
    C.Ebd.ReferenceShare = .60;
    C.Ebd.SlewRatePerS = 8.;
    C.Ebd.RearSlipProtection = .90;
    C.Regen.bEnabled = true;
    C.Regen.HandoffStartMps = 0.;
    C.Regen.HandoffEndMps = 5.;
    C.Regen.MaxRegenShare = .65;
    C.Regen.SmoothTauS = .04;
    C.bEnableThermal = true;
    C.bHardwarePackage = true;
    C.MaxEscDeltaNm = 2500.;
    return C;
}

FControllerConfig FControllerConfig::Road()
{
    FControllerConfig C = GT3Race();
    C.Hardware = TourBrakeHardware::FPackageSpec::RoadCarbonCeramic();
    C.Thermal = TourBrakeThermal::FTuning::RoadCarbonCeramic();
    C.Abs.TargetSlip = .105;
    C.Abs.LowSlip = .085;
    C.Abs.HighSlip = .150;
    C.Ebd.BaseFrontShare = .643;
    C.Pedal.bBrakeAssist = true;
    return C;
}

FControllerConfig FControllerConfig::Compat()
{
    FControllerConfig C = Road();
    C.Hardware = TourBrakeHardware::FPackageSpec::CompatLegacy();
    C.Abs.bEnabled = false;
    C.Ebd.bEnabled = false;
    C.Regen.bEnabled = false;
    C.Pedal.bProgressiveDigital = false;
    C.Pedal.bBrakeAssist = false;
    C.bEnableThermal = false;
    return C;
}

void ResetState(FControllerState& State, const FControllerConfig& Config, double InitialTempC)
{
    State = FControllerState{};
    State.Pedal.RawPedal = 0.;
    State.Pedal.EffectivePedal = 0.;
    State.Pedal.PreviousRaw = 0.;
    State.Pedal.AssistScale = 1.;
    State.Pedal.bInitialized = true;
    for (int32 I = 0; I < 4; ++I)
    {
        State.Abs[I] = FAbsWheelState{};
        State.Abs[I].Scale = 1.;
        State.Abs[I].TargetSlip = Config.Abs.TargetSlip;
        State.Abs[I].FeedForward = 1.;
        State.Abs[I].bInitialized = true;
        const bool bFront = I < 2;
        const TourBrakeThermal::FTuning T = TourBrakeThermal::TuningForCorner(
            bFront ? Config.Hardware.Front : Config.Hardware.Rear, Config.Thermal, bFront);
        TourBrakeThermal::ResetState(State.Thermal[I], T);
        const double Init = FMath::IsFinite(InitialTempC) && InitialTempC > 0.
            ? FMath::Clamp(InitialTempC, T.MinC, T.MaxC) : T.InitialC;
        State.Thermal[I].DiscSurfaceC = Init;
        State.Thermal[I].DiscBulkC = Init;
        State.Thermal[I].PadC = Init;
        State.Thermal[I].CaliperC = Init;
        State.Thermal[I].FluidC = Init;
        State.Thermal[I].PeakSurfaceC = Init;
        State.Thermal[I].PeakBulkC = Init;
        State.Thermal[I].PeakPadC = Init;
        State.Thermal[I].PeakFluidC = Init;
    }
    State.Ebd.FrontShare = Config.Ebd.BaseFrontShare;
    State.Ebd.bInitialized = true;
    State.RegenBlend.Handoff = Config.Regen.bEnabled ? 0. : 1.;
    State.RegenBlend.BlendScale = Config.Regen.bEnabled ? 0. : 1.;
    State.RegenBlend.bInitialized = true;
    State.Time = 0.;
    State.bInitialized = true;
}

double MapPedal(double RawPedal, const FPedalConfig& Pedal)
{
    const double Raw = Clamp(RawPedal, 0., 1.);
    if (Raw <= 1e-5) return 0.;
    if (Raw >= 1. - 1e-5) return 1.;
    const double Dead = FMath::Clamp(FiniteOr(Pedal.AnalogDeadzone, .04), 0., .35);
    if (Raw <= Dead) return 0.;
    const double X = (Raw - Dead) / FMath::Max(.05, 1. - Dead);
    const double Exp = FMath::Clamp(FiniteOr(Pedal.AnalogExponent, 1.), .4, 3.);
    return FMath::Clamp(FMath::Pow(X, Exp), 0., 1.);
}

double TargetSlipForWheel(const FAbsConfig& Abs, double SpeedMps, double LateralUtilization,
    double SplitMuDelta)
{
    double Target = Abs.TargetSlip;
    if (SpeedMps > 40. && Abs.HighSpeedRefMps > 40.)
    {
        const double F = FMath::Clamp((SpeedMps - 40.) / (Abs.HighSpeedRefMps - 40.), 0., 1.);
        Target -= FMath::Max(0., Abs.HighSpeedSlipReduction) * F;
    }
    Target -= FMath::Max(0., Abs.LateralSlipPenalty) * FMath::Clamp(LateralUtilization, 0., 1.);
    Target += FMath::Clamp(SplitMuDelta, -.03, .03);
    return FMath::Clamp(Target, .035, .145);
}

FControllerOutput Step(FControllerState& State, const FControllerConfig& Config,
    const FControllerInput& In)
{
    FControllerOutput Out;
    if (!FMath::IsFinite(In.Dt) || !(In.Dt > 0.)) return Out;
    if (!State.bInitialized) ResetState(State, Config);
    const double Dt = In.Dt;
    const double Speed = FMath::Max(0., FiniteOr(In.SpeedMps, 0.));
    const double Radius = FMath::Clamp(FiniteOr(In.WheelRadiusM, .35), .05, 2.);
    const double Raw = FMath::IsFinite(In.Pedal) ? FMath::Clamp(In.Pedal, 0., 1.) : 0.;
    State.Time += Dt;

    // --- Pedal mapping, progressive digital/keyboard ramp and brake assist --
    const bool bDigital = Raw <= 1e-4 || Raw >= 1. - 1e-4;
    double Target = MapPedal(Raw, Config.Pedal);
    if (bDigital && !Config.Pedal.bProgressiveDigital) Target = Raw;
    const double RiseRate = Dt > 1e-6 ? (Raw - State.Pedal.PreviousRaw) / Dt : 0.;
    if (Config.Pedal.bBrakeAssist)
    {
        if (!State.Pedal.bAssistActive)
        {
            const bool bFast = (Raw - State.Pedal.PreviousRaw) >= .15 ||
                RiseRate >= Config.Pedal.AssistPressRatePerS;
            if (Raw >= Config.Pedal.AssistPressThreshold && bFast)
                State.Pedal.bAssistActive = true;
        }
        else if (Raw < Config.Pedal.AssistReleaseThreshold)
        {
            State.Pedal.bAssistActive = false;
        }
        if (State.Pedal.bAssistActive)
            Target = FMath::Max(Target, FMath::Clamp(Config.Pedal.AssistTargetPedal, 0., 1.));
    }
    else State.Pedal.bAssistActive = false;

    const double Attack = bDigital ? Config.Pedal.KeyboardAttackPerS : Config.Pedal.AnalogAttackPerS;
    const double Release = bDigital ? Config.Pedal.KeyboardReleasePerS : Config.Pedal.AnalogReleasePerS;
    const double Delta = Target - State.Pedal.EffectivePedal;
    const double Rate = Delta >= 0. ? Attack : Release;
    const double MaxStep = FMath::Max(0., Rate) * Dt;
    State.Pedal.EffectivePedal = FMath::Clamp(State.Pedal.EffectivePedal +
        FMath::Clamp(Delta, -MaxStep, MaxStep), 0., 1.);
    if (FMath::Abs(Target - State.Pedal.EffectivePedal) < 1e-7)
        State.Pedal.EffectivePedal = Target;
    State.Pedal.RawPedal = Raw;
    State.Pedal.PreviousRaw = Raw;
    State.Pedal.bDigital = bDigital;
    const double PedalEff = State.Pedal.EffectivePedal;
    Out.RawPedal = Raw;
    Out.EffectivePedal = PedalEff;
    Out.bBrakeAssistActive = State.Pedal.bAssistActive;
    Out.bDigitalInput = bDigital;

    // --- EBD dynamic brake balance -----------------------------------------
    if (Config.Ebd.bEnabled)
    {
        double TotalLoad = 0., FrontLoad = 0., TotalCap = 0., FrontCap = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const double Load = FMath::Max(0., FiniteOr(In.TireLoadN[I], 0.));
            const double Cap = FMath::Max(0., FiniteOr(In.TireCapacityN[I], 0.));
            TotalLoad += Load;
            TotalCap += Cap;
            if (I < 2) { FrontLoad += Load; FrontCap += Cap; }
        }
        double Want = Config.Ebd.BaseFrontShare;
        if (TotalCap > 1.) Want = FrontCap / TotalCap;
        else if (TotalLoad > 1.)
        {
            const double LoadShare = FrontLoad / TotalLoad;
            Want = Config.Ebd.BaseFrontShare +
                Config.Ebd.LoadTransferGain * (LoadShare - Config.Ebd.ReferenceShare);
        }
        Want = FMath::Clamp(Want, Config.Ebd.MinFrontShare, Config.Ebd.MaxFrontShare);
        const double Cur = State.Ebd.bInitialized ? State.Ebd.FrontShare : Config.Ebd.BaseFrontShare;
        const double Step = FMath::Max(0., Config.Ebd.SlewRatePerS) * Dt;
        State.Ebd.FrontShare = FMath::Clamp(Cur + FMath::Clamp(Want - Cur, -Step, Step),
            Config.Ebd.MinFrontShare, Config.Ebd.MaxFrontShare);
        State.Ebd.bInitialized = true;
    }
    else
    {
        State.Ebd.FrontShare = FMath::Clamp(Config.Ebd.BaseFrontShare, .3, .85);
        State.Ebd.bInitialized = true;
    }
    Out.EbdFrontShare = State.Ebd.FrontShare;

    // --- Regen low-speed handoff -------------------------------------------
    if (Config.Regen.bEnabled)
    {
        const double Start = FMath::Max(0., Config.Regen.HandoffStartMps);
        const double End = FMath::Max(Start + .1, Config.Regen.HandoffEndMps);
        const double TargetHandoff = SmoothStep01((Speed - Start) / (End - Start));
        const double Tau = FMath::Max(0., Config.Regen.SmoothTauS);
        const double Alpha = Tau > 1e-6 ? 1. - FMath::Exp(-Dt / Tau) : 1.;
        State.RegenBlend.Handoff += (TargetHandoff - State.RegenBlend.Handoff) * Alpha;
        State.RegenBlend.Handoff = FMath::Clamp(State.RegenBlend.Handoff, 0., 1.);
        State.RegenBlend.BlendScale = State.RegenBlend.Handoff;
    }
    else
    {
        State.RegenBlend.Handoff = 1.;
        State.RegenBlend.BlendScale = 1.;
    }
    State.RegenBlend.bInitialized = true;
    Out.RegenBlendScale = Config.Regen.bEnabled ? State.RegenBlend.BlendScale : 0.;

    // --- Per-wheel brake/ABS/thermal ---------------------------------------
    const TourBrakeThermal::FTuning FrontTuning = TourBrakeThermal::TuningForCorner(
        Config.Hardware.Front, Config.Thermal, true);
    const TourBrakeThermal::FTuning RearTuning = TourBrakeThermal::TuningForCorner(
        Config.Hardware.Rear, Config.Thermal, false);
    const double Handbrake = Clamp(In.Handbrake, 0., 1.);
    double MinFade = 1.;
    for (int32 I = 0; I < 4; ++I)
    {
        const bool bFront = I < 2;
        const TourBrakeHardware::FBrakeCornerSpec& Corner = bFront ? Config.Hardware.Front : Config.Hardware.Rear;
        const TourBrakeThermal::FTuning& Tuning = bFront ? FrontTuning : RearTuning;
        TourBrakeThermal::FState& Ther = State.Thermal[I];
        FAbsWheelState& Abs = State.Abs[I];

        const TourBrakeHardware::FThermalContext Ctx{Ther.PadC, Ther.DiscSurfaceC, Ther.FluidC};
        const TourBrakeHardware::FCornerHydraulics Hyd = TourBrakeHardware::EvaluateCorner(
            Config.Hardware, bFront, PedalEff, State.Ebd.FrontShare, 1., Ctx);

        const double WheelSpeed = FMath::IsFinite(In.WheelSpeedMps[I]) && In.WheelSpeedMps[I] >= 0.
            ? In.WheelSpeedMps[I] : Speed;
        const double AbsWheelSpeed = FMath::Abs(WheelSpeed);
        const double CapN = FMath::Max(0., FiniteOr(In.TireCapacityN[I], 0.));
        const double CapTorque = CapN > 0. ? CapN * Radius : 1.e9;
        const double Esc = FMath::Clamp(FiniteOr(In.EscTorqueDeltaNm[I], 0.),
            -FMath::Max(0., Config.MaxEscDeltaNm), FMath::Max(0., Config.MaxEscDeltaNm));
        const double RequestTotal = FMath::Max(0., Hyd.TorqueAtPressureNm + Esc);

        // Slip estimate: measured relaxed slip when available, otherwise a
        // demand/capacity estimate used only before the tire model responds.
        double Measured = FMath::Clamp(-FiniteOr(In.SlipRatio[I], 0.), 0., 2.);
        if (Measured < 0.002 && RequestTotal > 1. && CapTorque > 1.)
            Measured = FMath::Clamp(.10 * RequestTotal / FMath::Max(1., CapTorque), 0., .5);
        const double Lateral = FMath::Clamp(FiniteOr(In.LateralUtilization[I], 0.), 0., 1.);
        const double SplitDelta = Config.Abs.SplitMuGain *
            (FMath::Clamp(FiniteOr(In.SurfaceMuScale[I], 1.), .2, 1.5) - 1.);
        const double TargetSlip = TargetSlipForWheel(Config.Abs, Speed, Lateral, SplitDelta);

        const bool bAbsAllowed = Config.Abs.bEnabled && !In.bThresholdMode &&
            In.bAbsEnabled[I] && Speed >= Config.Abs.MinSpeedMps && PedalEff > .01 && RequestTotal > 1.;
        double Scale = 1.;
        bool bActive = false;
        bool bLocked = false;
        if (bAbsAllowed)
        {
            const double Old = Abs.bInitialized ? FMath::Clamp(Abs.Scale, Config.Abs.MinScale, 1.) : 1.;
            if (!Abs.bSlipInitialized) { Abs.FilteredSlip = Measured; Abs.bSlipInitialized = true; Abs.LastFlipScale = Old; }
            else
            {
                const double SlipAlpha = 1. - FMath::Exp(-Dt / .018);
                Abs.FilteredSlip += (Measured - Abs.FilteredSlip) * SlipAlpha;
            }
            const double FF = FMath::Clamp(
                FMath::Clamp(CapTorque / FMath::Max(RequestTotal, 1e-6), Config.Abs.MinScale, 1.) *
                FMath::Clamp(Config.Abs.FeedForwardGain, .2, 1.5), Config.Abs.MinScale, 1.);
            const double Error = Abs.FilteredSlip - TargetSlip;
            const double Mod = FMath::Clamp(1. - Config.Abs.FeedbackGain * Error, .55, 1.25);
            const double Candidate = FMath::Clamp(FF * Mod, Config.Abs.MinScale, 1.);
            const double RateS = Candidate < Old ? Config.Abs.ReleaseRatePerS : Config.Abs.ApplyRatePerS;
            const double MaxDelta = FMath::Max(0., RateS) * Dt;
            double NewScale = FMath::Clamp(Old + FMath::Clamp(Candidate - Old, -MaxDelta, MaxDelta),
                Config.Abs.MinScale, 1.);
            if (FF >= .9995 && Measured < Config.Abs.LowSlip && Old > .999)
                NewScale = 1.;
            const double Change = NewScale - Old;
            const double Dir = Change < -1e-4 ? -1. : (Change > 1e-4 ? 1. : 0.);
            if (Dir != 0.)
            {
                if (Abs.Direction != 0. && Dir != Abs.Direction &&
                    FMath::Abs(NewScale - Abs.LastFlipScale) >= .012)
                {
                    ++Abs.Cycles;
                    Abs.LastFlipScale = NewScale;
                }
                else if (Abs.Direction == 0.) Abs.LastFlipScale = Old;
                Abs.Direction = Dir;
            }
            if (FF >= .999 && Measured < Config.Abs.LowSlip * .5)
            {
                Abs.Direction = 0.;
                Abs.LastFlipScale = NewScale;
            }
            Scale = NewScale;
            bActive = (FF < .999) || (Measured > Config.Abs.LowSlip) || (Scale < .995);
            bLocked = (Measured > .32 && RequestTotal > CapTorque * 1.02);
            const double Alpha = FMath::Clamp(Dt * Config.Abs.DutySmoothingPerS, 0., 1.);
            Abs.Duty += ((bActive ? 1. : 0.) - Abs.Duty) * Alpha;
            Abs.FeedForward = FF;
            Abs.Scale = NewScale;
            Abs.TargetSlip = TargetSlip;
            Abs.EstimatedSlip = Measured;
            Abs.bLocked = bLocked;
            Abs.bInitialized = true;
        }
        else
        {
            Scale = 1.;
            bActive = false;
            bLocked = (Measured > .32 && RequestTotal > CapTorque * 1.02);
            Abs.Scale = 1.;
            Abs.Direction = 0.;
            Abs.TargetSlip = TargetSlip;
            Abs.EstimatedSlip = Measured;
            Abs.FeedForward = 1.;
            Abs.bLocked = bLocked;
            Abs.bInitialized = true;
        }
        Abs.bActive = bActive;
        Abs.PressureBar = Hyd.LinePressureBar * Scale;

        const double TotalAfterAbs = RequestTotal * Scale;
        double Regen = 0.;
        if (Config.Regen.bEnabled)
        {
            const double Avail = FMath::Max(0., FiniteOr(In.AvailableRegenTorqueNm[I], 0.)) *
                State.RegenBlend.Handoff;
            const double ShareCap = FMath::Clamp(Config.Regen.MaxRegenShare, 0., 1.);
            Regen = FMath::Clamp(FMath::Min3(Avail, TotalAfterAbs * ShareCap, CapTorque * ShareCap),
                0., FMath::Max(0., TotalAfterAbs));
        }
        const double FrictionService = FMath::Max(0., TotalAfterAbs - Regen);
        const double HandbrakeTorque = I >= 2 ? FMath::Max(0., Handbrake * Config.Hardware.HandbrakeTorqueNm *
            FMath::Clamp(Hyd.ThermalScale, 0., 1.)) : 0.;
        const double Total = FrictionService + Regen + HandbrakeTorque;

        // Thermal update from actual friction + handbrake power.
        const double FrictionPower = (FrictionService + HandbrakeTorque) * AbsWheelSpeed / Radius;
        const TourBrakeThermal::FInput TIn{FrictionPower, AbsWheelSpeed,
            TourBrakeHardware::DuctAirflowFactor(Speed, 1.) *
            FMath::Clamp(FiniteOr(In.CoolingScale[I], 1.), .2, 1.5), Dt};
        if (Config.bEnableThermal)
            TourBrakeThermal::StepCorner(Ther, Corner, Config.Hardware.Fluid, Tuning, TIn);
        const TourBrakeThermal::FOutput TOut = TourBrakeThermal::Describe(Ther, Corner,
            Config.Hardware.Fluid, Tuning);

        FWheelBrakeOutput& W = Out.Wheel[I];
        W.FrictionTorqueNm = FrictionService;
        W.RegenTorqueNm = Regen;
        W.HandbrakeNm = HandbrakeTorque;
        W.EscTorqueNm = FMath::Clamp(Esc, -FMath::Abs(Esc), FMath::Abs(Esc));
        W.TotalTorqueNm = Total;
        W.PressureBar = Abs.PressureBar;
        W.ClampForceN = Hyd.ClampForceN;
        W.PadMu = Hyd.PadMu;
        W.ThermalScale = Hyd.ThermalScale;
        W.AbsScale = Scale;
        W.AbsTargetSlip = TargetSlip;
        W.EstimatedSlip = Measured;
        W.AbsDuty = Abs.Duty;
        W.AbsCycles = Abs.Cycles;
        W.bAbsActive = bActive;
        W.bLocked = bLocked;
        W.DiscSurfaceC = TOut.DiscSurfaceC;
        W.DiscBulkC = TOut.DiscBulkC;
        W.PadC = TOut.PadC;
        W.CaliperC = TOut.CaliperC;
        W.FluidC = TOut.FluidC;
        W.PadFade = TOut.PadFade;
        W.DiscFade = TOut.DiscFade;
        W.FluidFade = TOut.FluidPressureScale;
        W.CombinedFade = FMath::Clamp(TOut.CombinedFade * Hyd.FluidPressureScale, .01, 1.);
        W.CoolingPowerW = TOut.CoolingPowerW;
        W.bPadFadeWarning = TOut.bPadFadeWarning;
        W.bFluidWarning = TOut.bFluidWarning;
        W.bDiscGlow = TOut.bDiscGlow;

        Out.TotalFrictionTorqueNm += FrictionService;
        Out.TotalRegenTorqueNm += Regen;
        Out.TotalBrakeTorqueNm += Total;
        Out.bAnyAbsActive = Out.bAnyAbsActive || bActive;
        Out.bAnyLocked = Out.bAnyLocked || bLocked;
        Out.bWarning = Out.bWarning || W.bPadFadeWarning || W.bFluidWarning;
        MinFade = FMath::Min(MinFade, W.CombinedFade);
    }
    Out.ThermalFadeMin = MinFade;
    return Out;
}
}
