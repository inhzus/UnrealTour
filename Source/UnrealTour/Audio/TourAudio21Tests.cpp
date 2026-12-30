#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioBank.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include <type_traits>

namespace TourAudio21TestDetail
{
static constexpr uint32 BusBit(TourSound::EAudioBus B)
{
    return 1u << static_cast<uint32>(B);
}

static TourSound::FFrame MakeGt3Frame(float SpeedKph, TourSound::EVehicleProfile Prof)
{
    TourSound::FFrame F;
    F.Profile = Prof;
    F.Master = 1.f;
    F.Engine = 1.f;
    F.Wind = 1.f;
    F.Tires = 1.f;
    F.Brakes = 1.f;
    F.Ambience = 1.f;
    F.Rivals = 1.f;
    F.Impacts = 0.90f;
    F.StartLights = 0.85f;
    F.SpeedKph = SpeedKph;
    F.Rpm = 6400.f;
    F.RedlineRpm = (Prof == TourSound::EVehicleProfile::GT3_Flat6) ? 9250.f
        : ((Prof == TourSound::EVehicleProfile::GT3_V8_AMG) ? 7500.f
        : ((Prof == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 7200.f : 8600.f));
    F.Gear = 4;
    F.Throttle = 0.92f;
    F.EngineTorqueNorm = 0.88f;
    F.EngineThrottleActual = 0.92f;
    F.SignedDrivelineTorqueNorm = 0.85f;
    F.ClutchEngagement = 1.f;
    F.bPhysicsGearbox = TourSound::IsGt3IceProfile(Prof);
    F.bPhysicsLimiter = TourSound::IsGt3IceProfile(Prof);
    F.Wheel.bValid = true;
    F.Wheel.CompoundKind = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.BrakeDiscMaterial = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.KerbRibPitchM = 0.50f;
    F.Wheel.MaxBrakeTorqueNm[0] = TourSound::IsGt3IceProfile(Prof) ? 3800.f : 4500.f;
    F.Wheel.MaxBrakeTorqueNm[1] = TourSound::IsGt3IceProfile(Prof) ? 2100.f : 2400.f;
    for (int32 I = 0; I < 4; ++I)
    {
        F.Wheel.NominalLoadN[I] = (I < 2) ? 3500.f : 4000.f;
        F.Wheel.LoadN[I] = F.Wheel.NominalLoadN[I];
        F.Wheel.EffectiveAlphaPeakDeg[I] = 7.5f;
        F.Wheel.WheelRadiusM[I] = 0.34f;
        F.Wheel.RoadSpeedMps[I] = SpeedKph / 3.6f;
        F.Wheel.WheelOmegaRad[I] = (SpeedKph / 3.6f) / 0.34f;
        F.Wheel.SurfaceKind[I] = 0;
        F.Wheel.TireTempInnerC[I] = 90.f;
        F.Wheel.TireTempMidC[I] = 90.f;
        F.Wheel.TireTempOuterC[I] = 90.f;
        F.Wheel.TireFlashTempC[I] = 92.f;
        F.Wheel.TireCarcassTempC[I] = 88.f;
        F.Wheel.TireWear[I] = 0.15f;
    }
    return F;
}

struct FAudio21Metrics
{
    double RmsL = 0.0;
    double RmsR = 0.0;
    double Rms = 0.0;
    double Peak = 0.0;
    double Dc = 0.0;
    double LowRms = 0.0;
    double HighRmsL = 0.0;
    double HighRmsR = 0.0;
    double LowCorr = 1.0;
    bool bAllFinite = true;
};

static FAudio21Metrics MeasureVoice(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 W = 0; W < WarmBlocks; ++W)
        Voice.Render(Frame, Buf.GetData(), BlockSize);

    FAudio21Metrics M;
    const float LowCoef = TourAudio::ComputeOnePoleLpCoef(Rate, 250.f);
    const float HiCoef = TourAudio::ComputeOnePoleLpCoef(Rate, 550.f);
    float LpLowL = 0.f, LpLowR = 0.f, LpHiL = 0.f, LpHiR = 0.f;
    double SumSqL = 0.0, SumSqR = 0.0, SumDc = 0.0;
    double SumLowSqL = 0.0, SumLowSqR = 0.0, SumLowDot = 0.0;
    double SumHiL = 0.0, SumHiR = 0.0;
    int64 Count = 0;

    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
        for (int32 I = 0; I < BlockSize; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { M.bAllFinite = false; continue; }
            SumSqL += double(L) * double(L);
            SumSqR += double(R) * double(R);
            SumDc += 0.5 * (double(L) + double(R));
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));

            LpLowL += LowCoef * (L - LpLowL);
            LpLowR += LowCoef * (R - LpLowR);
            SumLowSqL += double(LpLowL) * double(LpLowL);
            SumLowSqR += double(LpLowR) * double(LpLowR);
            SumLowDot += double(LpLowL) * double(LpLowR);

            LpHiL += HiCoef * (L - LpHiL);
            LpHiR += HiCoef * (R - LpHiR);
            const float HiL = L - LpHiL;
            const float HiR = R - LpHiR;
            SumHiL += double(HiL) * double(HiL);
            SumHiR += double(HiR) * double(HiR);
            ++Count;
        }
    }
    if (Count > 0)
    {
        M.RmsL = FMath::Sqrt(SumSqL / double(Count));
        M.RmsR = FMath::Sqrt(SumSqR / double(Count));
        M.Rms = FMath::Sqrt(0.5 * (SumSqL + SumSqR) / double(Count));
        M.Dc = FMath::Abs(SumDc / double(Count));
        M.LowRms = FMath::Sqrt(0.5 * (SumLowSqL + SumLowSqR) / double(Count));
        M.HighRmsL = FMath::Sqrt(SumHiL / double(Count));
        M.HighRmsR = FMath::Sqrt(SumHiR / double(Count));
        const double Denom = FMath::Sqrt(SumLowSqL * SumLowSqR);
        M.LowCorr = (Denom > 1e-12) ? (SumLowDot / Denom) : 1.0;
    }
    return M;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio21Test, "UnrealTour.Audio.Audio21",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio21Test::RunTest(const FString&)
{
    using namespace TourAudio21TestDetail;
    constexpr float Rate = 48000.f;
    constexpr int32 Block = 512;

    // T0: Contract & POD invariants
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain trivially copyable POD");
    static_assert(TourSound::NumSampleIds == 156, "ExpectedCount must remain 156 during Audio 2.1");

    // T1: Pillar A - Real Per-Cylinder Firing-Order Ignition Cut (Upshift, TC, Rev-Limiter) + Shift Cut Depth
    {
        TourSound::FVoice VAmg(Rate);
        TourSound::FFrame FAmg = MakeGt3Frame(210.f, TourSound::EVehicleProfile::GT3_V8_AMG);
        FAmg.Tires = 0.f; FAmg.Wind = 0.f; FAmg.Brakes = 0.f; FAmg.Ambience = 0.f;
        FAmg.Rpm = 7100.f;
        const FAudio21Metrics MWot = MeasureVoice(VAmg, FAmg, 16, 20);
        const uint64 CutsBefore = VAmg.GetPerCylinderCutCount();

        TourSound::FFrame FCut = FAmg;
        FCut.ShiftPhase = uint8(TourSound::EShiftPhase::UpshiftCut);
        FCut.PhysicsShiftCut = 1.f;
        const FAudio21Metrics MCut = MeasureVoice(VAmg, FCut, 2, 6);
        const uint64 CutsAfterShift = VAmg.GetPerCylinderCutCount();
        const double ShiftCutDb = 20.0 * FMath::LogX(10.0, FMath::Max(MWot.Rms, 1e-6) / FMath::Max(MCut.Rms, 1e-6));

        TestTrue(FString::Printf(TEXT("T1: AMG upshift per-cyl cuts fired (%llu -> %llu) with crisp depth %.2f dB"),
            CutsBefore, CutsAfterShift, ShiftCutDb),
            CutsAfterShift > CutsBefore && ShiftCutDb >= 8.5);

        TourSound::FFrame FTc = FAmg;
        FTc.bTcIgnitionCutPulse = 1u;
        FTc.TcDriveCut = 0.65f;
        MeasureVoice(VAmg, FTc, 2, 8);
        const uint64 CutsAfterTc = VAmg.GetPerCylinderCutCount();
        TestTrue(FString::Printf(TEXT("T1: Bosch MS6.4 TC skips firing-order cylinders (%llu -> %llu)"),
            CutsAfterShift, CutsAfterTc),
            CutsAfterTc > CutsAfterShift);

        TourSound::FFrame FLim = FAmg;
        FLim.Rpm = 7520.f;
        MeasureVoice(VAmg, FLim, 2, 10);
        const uint64 CutsAfterLim = VAmg.GetPerCylinderCutCount();
        TestTrue(FString::Printf(TEXT("T1: Rev-limiter skips firing-order cylinders (%llu -> %llu)"),
            CutsAfterTc, CutsAfterLim),
            CutsAfterLim > CutsAfterTc);
    }

    // T2: Pillar A - 5-Car Hood/Chase Parity + McLaren 720S WOT vs Idle Spread
    {
        static constexpr TourSound::EVehicleProfile Gt3Cars[5] = {
            TourSound::EVehicleProfile::GT3_V10,
            TourSound::EVehicleProfile::GT3_Flat6,
            TourSound::EVehicleProfile::GT3_V8_AMG,
            TourSound::EVehicleProfile::GT3_TurboI6_BmwM4,
            TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        for (int32 C = 0; C < 5; ++C)
        {
            TourSound::FVoice VChase(Rate), VHood(Rate);
            TourSound::FFrame F = MakeGt3Frame(215.f, Gt3Cars[C]);
            F.Rpm = (Gt3Cars[C] == TourSound::EVehicleProfile::GT3_V8_AMG || Gt3Cars[C] == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 6600.f : 7800.f;
            const FAudio21Metrics MC = MeasureVoice(VChase, F, 16, 20);
            F.Hood = 1.f;
            const FAudio21Metrics MH = MeasureVoice(VHood, F, 16, 20);
            TestTrue(FString::Printf(TEXT("T2: Car %d Chase/Hood finite & headroom (C pk=%.3f, H pk=%.3f, C corr=%.2f, H corr=%.2f)"),
                C, MC.Peak, MH.Peak, MC.LowCorr, MH.LowCorr),
                MC.bAllFinite && MH.bAllFinite && MC.Peak < 0.885 && MH.Peak < 0.885
                && MC.LowCorr >= 0.85 && MH.LowCorr >= 0.85);
        }

        TourSound::FVoice VMcWot(Rate), VMcIdle(Rate);
        TourSound::FFrame FMc = MakeGt3Frame(220.f, TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        FMc.Hood = 1.f; FMc.Tires = 0.f; FMc.Wind = 0.f; FMc.Brakes = 0.f; FMc.Ambience = 0.f; FMc.Rpm = 7800.f;
        const FAudio21Metrics MMcWot = MeasureVoice(VMcWot, FMc, 16, 20);
        FMc.SpeedKph = 0.f; FMc.Rpm = 1050.f; FMc.Throttle = 0.f; FMc.EngineTorqueNorm = 0.05f; FMc.EngineThrottleActual = 0.f;
        const FAudio21Metrics MMcIdle = MeasureVoice(VMcIdle, FMc, 16, 20);
        const double SpreadDb = 20.0 * FMath::LogX(10.0, FMath::Max(MMcWot.Rms, 1e-6) / FMath::Max(MMcIdle.Rms, 1e-6));
        TestTrue(FString::Printf(TEXT("T2: McLaren 720S Hood WOT-vs-Idle spread %.2f dB (>= 9 dB)"), SpreadDb), SpreadDb >= 9.0);
    }

    // T3: Pillar B - 3-Point Radiation, Continuous CameraYawRelRad Look-Back, and M4 Right-Fender HF Bias
    {
        TourSound::FVoice VRear(Rate), VFront(Rate);
        TourSound::FFrame F = MakeGt3Frame(215.f, TourSound::EVehicleProfile::GT3_V10);
        F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Rpm = 7800.f;
        F.CameraYawRelRad = 0.f; F.CameraDistM = 4.5f;
        const FAudio21Metrics MRear = MeasureVoice(VRear, F, 16, 24);
        F.CameraYawRelRad = UE_PI;
        const FAudio21Metrics MFront = MeasureVoice(VFront, F, 16, 24);
        TestTrue(FString::Printf(TEXT("T3: Look-Back CameraYawRelRad=PI darkens/attenuates rear exhaust vs Rear Chase (Rear=%.4f, Front=%.4f)"),
            MRear.Rms, MFront.Rms),
            MFront.Rms < MRear.Rms * 0.96 && MFront.Rms > 0.01);

        TourSound::FVoice VM4(Rate);
        TourSound::FFrame FM4 = MakeGt3Frame(205.f, TourSound::EVehicleProfile::GT3_TurboI6_BmwM4);
        FM4.Tires = 0.f; FM4.Wind = 0.f; FM4.Brakes = 0.f; FM4.Ambience = 0.f; FM4.Rpm = 6600.f;
        const FAudio21Metrics MM4 = MeasureVoice(VM4, FM4, 16, 24);
        TestTrue(FString::Printf(TEXT("T3: BMW M4 right-fender HF bias (HiR=%.4f > HiL=%.4f) with mono-coherent sub (LowCorr=%.3f)"),
            MM4.HighRmsR, MM4.HighRmsL, MM4.LowCorr),
            MM4.HighRmsR > MM4.HighRmsL * 1.04 && MM4.LowCorr >= 0.85);
    }

    // T4: Pillar C - TV Broadcast Abeam Flyby Whoosh Fix + Split Close-Hero vs Far-Pack HDR
    {
        TourSound::FVoice VTv(Rate);
        TourSound::FFrame FTv = MakeGt3Frame(260.f, TourSound::EVehicleProfile::GT3_V10);
        FTv.bTvBroadcast = 1u;
        FTv.BusSoloMask = BusBit(TourSound::EAudioBus::AeroWind);
        FTv.Wind = 1.f; FTv.Engine = 0.f; FTv.Tires = 0.f; FTv.Ambience = 0.f;
        FTv.NumRivals = 1;
        TourSound::FRivalFrame& RF = FTv.RivalSlots[0];
        RF = {}; RF.CarIndex = 7; RF.Profile = TourSound::EVehicleProfile::GT3_Flat6;
        RF.DistanceM = 4.2f; RF.Pan = 0.f; RF.FrontDot = 0.f; RF.ExhaustDot = 0.f;
        RF.RadialVelMps = 0.f; // Exact abeam crossing: radial velocity == 0, State.SpeedKph == RV.SpeedKph == 260!
        RF.SpeedKph = 260.f; RF.Rpm = 8400.f; RF.Gear = 6; RF.Throttle = 1.f; RF.bPhysicsGearbox = true;
        const FAudio21Metrics MTv = MeasureVoice(VTv, FTv, 10, 20);
        TestTrue(FString::Printf(TEXT("T4: TV broadcast abeam flyby whoosh active at FrontDot=0/RadialVel=0 (Rms=%.4f)"), MTv.Rms),
            MTv.Rms > 0.015 && MTv.bAllFinite);

        // Verify Far-rival (Slot 5, 28 m) renders cleanly with non-zero output and respects RivalPowertrain solo.
        TourSound::FVoice VFar(Rate);
        TourSound::FFrame FFar = MakeGt3Frame(220.f, TourSound::EVehicleProfile::GT3_V10);
        FFar.BusSoloMask = BusBit(TourSound::EAudioBus::RivalPowertrain);
        FFar.NumRivals = 6;
        for (int32 R = 0; R < 6; ++R)
        {
            TourSound::FRivalFrame& RSlot = FFar.RivalSlots[R];
            RSlot = {}; RSlot.CarIndex = 30 + R; RSlot.Profile = TourSound::EVehicleProfile::GT3_V8_AMG;
            RSlot.DistanceM = (R < 4) ? 28.f : 26.f;
            RSlot.Pan = -0.5f + 0.2f * float(R); RSlot.FrontDot = 0.3f; RSlot.ExhaustDot = 0.7f;
            RSlot.SpeedKph = 225.f; RSlot.Rpm = 6700.f; RSlot.Gear = 5; RSlot.Throttle = 0.92f; RSlot.bPhysicsGearbox = true;
        }
        const FAudio21Metrics MFar = MeasureVoice(VFar, FFar, 16, 20);
        TestTrue(FString::Printf(TEXT("T4: Far-Pack rivals render cleanly via split FarRivalBuf (Rms=%.4f, pk=%.4f)"), MFar.Rms, MFar.Peak),
            MFar.Rms > 0.008 && MFar.Peak < 0.885 && MFar.bAllFinite);
    }

    // T5: Pillar D - Bridge Portal Pressure Slap + Wall Slapback Deduplication
    {
        TourSound::FVoice VFast(Rate), VSlow(Rate);
        TourSound::FFrame FOpen = MakeGt3Frame(225.f, TourSound::EVehicleProfile::GT3_V10);
        FOpen.BusSoloMask = BusBit(TourSound::EAudioBus::AmbienceReverbBus);
        FOpen.SpatialZone = TourSound::ESpatialZoneKind::Open;
        FOpen.UnderpassReverbBoost = 0.f;
        float Buf[Block * 2];
        for (int32 W = 0; W < 8; ++W) VFast.Render(FOpen, Buf, Block);

        TourSound::FFrame FBridge = FOpen;
        FBridge.SpatialZone = TourSound::ESpatialZoneKind::UnderpassBridge;
        FBridge.UnderpassReverbBoost = 0.24f;
        VFast.Render(FBridge, Buf, Block);
        const float FastSlapEnv = VFast.GetBridgePortalSlapEnv();

        TourSound::FFrame FSlowOpen = FOpen; FSlowOpen.SpeedKph = 80.f;
        for (int32 W = 0; W < 8; ++W) VSlow.Render(FSlowOpen, Buf, Block);
        TourSound::FFrame FSlowBridge = FBridge; FSlowBridge.SpeedKph = 80.f;
        VSlow.Render(FSlowBridge, Buf, Block);
        const float SlowSlapEnv = VSlow.GetBridgePortalSlapEnv();

        TestTrue(FString::Printf(TEXT("T5: Bridge portal pressure slap fires >120 kph (%.3f) and stays 0 at 80 kph (%.3f)"),
            FastSlapEnv, SlowSlapEnv),
            FastSlapEnv > 0.20f && SlowSlapEnv <= 0.001f);
    }

    // T6: Pillar D - Flat-Spot Thump, Front-to-Rear Puddle Stagger, and Wet-Brake Water-Film Clearing Wipe
    {
        // Flat-spot build during sustained lockup + rolling decay
        TourSound::FVoice VFlat(Rate);
        TourSound::FFrame FLock = MakeGt3Frame(140.f, TourSound::EVehicleProfile::GT3_V10);
        FLock.BusSoloMask = BusBit(TourSound::EAudioBus::TiresAndSurface);
        FLock.Wheel.LockupIntensity[0] = 0.92f;
        FLock.Wheel.bWheelLocked[0] = 1u;
        float Buf[Block * 2];
        for (int32 B = 0; B < 80; ++B) VFlat.Render(FLock, Buf, Block); // ~0.85 s lockup
        const float SevLocked = VFlat.GetMaxFlatSpotSeverity();

        TourSound::FFrame FRoll = MakeGt3Frame(140.f, TourSound::EVehicleProfile::GT3_V10);
        FRoll.BusSoloMask = BusBit(TourSound::EAudioBus::TiresAndSurface);
        const FAudio21Metrics MFlatRoll = MeasureVoice(VFlat, FRoll, 4, 24);
        for (int32 B = 0; B < 180; ++B) VFlat.Render(FRoll, Buf, Block);
        const float SevHealed = VFlat.GetMaxFlatSpotSeverity();
        TestTrue(FString::Printf(TEXT("T6: Flat-spot builds on lockup (%.3f), thumps while rolling (LowRms=%.4f), decays (%.3f)"),
            SevLocked, MFlatRoll.LowRms, SevHealed),
            SevLocked > 0.12f && MFlatRoll.LowRms > 0.005 && SevHealed < SevLocked);

        // Front vs Rear puddle stagger produces distinct spectral signatures
        TourSound::FVoice VFrontPud(Rate), VRearPud(Rate);
        TourSound::FFrame FPudBase = MakeGt3Frame(165.f, TourSound::EVehicleProfile::GT3_V10);
        FPudBase.BusSoloMask = BusBit(TourSound::EAudioBus::TiresAndSurface);
        FPudBase.Wheel.SurfaceKind[0] = FPudBase.Wheel.SurfaceKind[2] = 1;
        FPudBase.Wheel.WheelWetness[0] = FPudBase.Wheel.WheelWetness[2] = 0.85f;
        TourSound::FFrame FFrontPud = FPudBase; FFrontPud.Wheel.WheelWaterDepthMm[0] = 5.5f;
        TourSound::FFrame FRearPud  = FPudBase; FRearPud.Wheel.WheelWaterDepthMm[2]  = 5.5f;
        const FAudio21Metrics MFP = MeasureVoice(VFrontPud, FFrontPud, 0, 12);
        const FAudio21Metrics MRP = MeasureVoice(VRearPud, FRearPud, 0, 12);
        TestTrue(FString::Printf(TEXT("T6: Front & rear puddle stagger both produce non-zero finite splashes (F=%.4f, R=%.4f)"),
            MFP.Rms, MRP.Rms),
            MFP.Rms > 0.01 && MRP.Rms > 0.01 && MFP.bAllFinite && MRP.bAllFinite);

        // Wet brake disc water-film builds off-brake and wipes clean under braking
        TourSound::FVoice VWetBrk(Rate);
        TourSound::FFrame FWetOff = MakeGt3Frame(170.f, TourSound::EVehicleProfile::GT3_V10);
        FWetOff.BusSoloMask = BusBit(TourSound::EAudioBus::BrakesAndAssists);
        for (int32 I = 0; I < 4; ++I) { FWetOff.Wheel.SurfaceKind[I] = 1; FWetOff.Wheel.WheelWetness[I] = 0.92f; }
        for (int32 B = 0; B < 95; ++B) VWetBrk.Render(FWetOff, Buf, Block); // ~1.0 s off-brake in rain
        const float FilmWet = VWetBrk.GetWetDiscFilmMax();

        TourSound::FFrame FWetOn = FWetOff;
        FWetOn.Wheel.BrakePedal = 0.85f;
        for (int32 I = 0; I < 4; ++I) { FWetOn.Wheel.BrakeFrictionTorqueNm[I] = (I < 2) ? 2600.f : 1400.f; FWetOn.Wheel.BrakePressureBar[I] = 75.f; }
        for (int32 B = 0; B < 45; ++B) VWetBrk.Render(FWetOn, Buf, Block); // ~0.48 s active braking
        const float FilmWiped = VWetBrk.GetWetDiscFilmMax();
        TestTrue(FString::Printf(TEXT("T6: Wet brake water-film charges off-brake (%.3f) and wipes under braking (%.3f)"),
            FilmWet, FilmWiped),
            FilmWet > 0.50f && FilmWiped < FilmWet * 0.45f);
    }

    // T7: SU7 EV Isolation & Full 8-Car Wet Spa CPU Guardrail (<= 0.45 ms/512f)
    {
        TourSound::FVoice VEv(Rate);
        TourSound::FFrame FEv = MakeGt3Frame(190.f, TourSound::EVehicleProfile::EV_SU7Ultra);
        FEv.MotorRpm = 15200.f; FEv.MotorLoad = 0.78f;
        const FAudio21Metrics MEv = MeasureVoice(VEv, FEv, 12, 20);
        TestTrue(TEXT("T7: SU7 EV untouched & zero combustion per-cyl cuts"),
            MEv.bAllFinite && MEv.Peak < 0.885 && VEv.GetPerCylinderCutCount() == 0u);

        TourSound::FVoice VBench(Rate);
        TourSound::FFrame F = MakeGt3Frame(232.f, TourSound::EVehicleProfile::GT3_V10);
        F.Hood = 1.f; F.Rpm = 7850.f; F.Gear = 5; F.Throttle = 0.95f;
        F.RainIntensity = 0.88f; F.TrackWetnessGlobal = 0.90f; F.RainWindSpeedMps = 11.5f;
        F.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
        F.LeftWallDistanceM = 2.0f; F.RightWallDistanceM = 14.f;
        F.CameraYawRelRad = 0.25f; F.CameraDistM = 4.2f;
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.SurfaceKind[I] = 1; F.Wheel.WheelWetness[I] = 0.90f;
            F.Wheel.WheelWaterDepthMm[I] = 3.2f; F.Wheel.KerbFraction[I] = (I == 0 || I == 2) ? 0.70f : 0.f;
        }
        F.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {}; RF.CarIndex = 90 + R;
            RF.Profile = (R % 2 == 0) ? TourSound::EVehicleProfile::GT3_V8_AMG : TourSound::EVehicleProfile::GT3_Flat6;
            RF.DistanceM = (R == 0) ? 3.2f : (7.0f + 5.0f * float(R));
            RF.Pan = (R % 2) ? 0.65f : -0.65f; RF.FrontDot = 0.25f; RF.ExhaustDot = 0.75f;
            RF.SpeedKph = 234.f; RF.Rpm = 7400.f; RF.Gear = 5; RF.Throttle = 0.94f;
            RF.bPhysicsGearbox = true; RF.WetSpray = 0.82f; RF.PuddleDepthMm = 2.4f;
        }
        float Buf[Block * 2];
        for (int32 W = 0; W < 24; ++W) VBench.Render(F, Buf, Block);
        constexpr int32 BenchBlocks = 200;
        const double T0 = FPlatformTime::Seconds();
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            VBench.Render(F, Buf, Block);
        }
        const double MsPerBlock = ((FPlatformTime::Seconds() - T0) * 1000.0) / double(BenchBlocks);
        AddInfo(FString::Printf(TEXT("T7 Audio 2.1 Full-Load 8-Car Wet Spa + Kerb + Puddle CPU: %.3f ms / 512 frames"), MsPerBlock));
        TestTrue(FString::Printf(TEXT("T7: CPU <= 0.45 ms/512f target (got %.3f ms)"), MsPerBlock), MsPerBlock <= 0.45);
    }

    return true;
}
#endif
