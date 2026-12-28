#include "TourAudioSpatial.h"
#include "TourAudioDsp.h"

namespace TourAudio
{
FDualAnchorGeometry FSpatializer::ComputeDualAnchorGeometry(
    const FVector& SourcePosCm,
    const FVector& SourceVelMps,
    const FVector& SourceForward,
    const FVector& FocusPosCm,
    const FVector& CamPosCm,
    const FRotator& CamRot,
    const FVector& ListenerVelMps)
{
    FDualAnchorGeometry Out;
    const FRotationMatrix CamMat(CamRot);
    const FVector CamFwd = CamMat.GetScaledAxis(EAxis::X);
    const FVector CamRight = CamMat.GetScaledAxis(EAxis::Y);

    // Distance & exhaust directivity anchored at ego chassis center (FocusPos, 0% chase boom).
    const FVector DeltaFocusM = (SourcePosCm - FocusPosCm) * 0.01;
    const double DistM = DeltaFocusM.Size();
    if (!FMath::IsFinite(DistM))
    {
        Out.DistanceM = 1000.f;
        return Out;
    }
    const FVector DirFocus = (DistM > 1.e-3) ? (DeltaFocusM / DistM) : CamFwd;

    // Smoothly blend pan origin from ego chassis (d < 15 m) to active camera (d > 30 m)
    // so door-to-door battles localize strongly while far-field glances stay screen-locked.
    const double PanBlend = FMath::SmoothStep(double(PanBlendNearM), double(PanBlendFarM), DistM);
    const FVector PanOrigin = FMath::Lerp(FocusPosCm, CamPosCm, PanBlend);
    const FVector DeltaPanM = (SourcePosCm - PanOrigin) * 0.01;
    const double DistPanM = DeltaPanM.Size();
    const FVector DirPan = (DistPanM > 1.e-3) ? (DeltaPanM / DistPanM) : CamFwd;

    // Keep Doppler line-of-sight on the active camera.
    const FVector DeltaCamM = (SourcePosCm - CamPosCm) * 0.01;
    const double DistCamM = DeltaCamM.Size();
    const FVector DirCam = (DistCamM > 1.e-3) ? (DeltaCamM / DistCamM) : DirFocus;

    const FVector SafeSrcVel = (FMath::IsFinite(SourceVelMps.X) && FMath::IsFinite(SourceVelMps.Y) && FMath::IsFinite(SourceVelMps.Z))
        ? SourceVelMps : FVector::ZeroVector;
    const FVector SafeLisVel = (FMath::IsFinite(ListenerVelMps.X) && FMath::IsFinite(ListenerVelMps.Y) && FMath::IsFinite(ListenerVelMps.Z))
        ? ListenerVelMps : FVector::ZeroVector;

    Out.DistanceM = float(DistM);
    Out.Pan = float(FMath::Clamp((DeltaPanM | CamRight) / FMath::Max(DistPanM, 1.5), -1., 1.));
    Out.FrontDot = float(FMath::Clamp(DirPan | CamFwd, -1., 1.));
    Out.ExhaustDot = float(FMath::Clamp(DirFocus | SourceForward, -1., 1.));
    // Positive closing velocity (approaching) raises Doppler pitch; negative (receding) lowers it.
    Out.RadialVelMps = float(FMath::Clamp(-((SafeSrcVel - SafeLisVel) | DirCam), -95., 95.));
    return Out;
}

FSpatialResult FSpatializer::Evaluate(const FSpatialSourceParams& Params, float SampleRate)
{
    FSpatialResult Out;
    const float SafeRate = FMath::Max(SampleRate, 8000.f);
    const float Dt = 1.f / SafeRate;
    const float Dist = FMath::Max(FMath::IsFinite(Params.DistanceM) ? Params.DistanceM : 100.f, 0.5f);
    const float Pan = FMath::Clamp(FMath::IsFinite(Params.Pan) ? Params.Pan : 0.f, -1.f, 1.f);
    const float FrontDot = FMath::Clamp(FMath::IsFinite(Params.FrontDot) ? Params.FrontDot : 0.f, -1.f, 1.f);
    const float ExhaustDot = FMath::Clamp(FMath::IsFinite(Params.ExhaustDot) ? Params.ExhaustDot : 0.f, -1.f, 1.f);
    const float Closing = FMath::Clamp(FMath::IsFinite(Params.RadialVelMps) ? Params.RadialVelMps : 0.f, -95.f, 95.f);
    const float HoodTrim = Unit(FMath::IsFinite(Params.HoodTrim) ? Params.HoodTrim : 0.f);
    const float FarTrim = Unit(FMath::IsFinite(Params.FarTrim) ? Params.FarTrim : 0.f);
    const float Tilt = FMath::IsFinite(Params.TimbreTilt) ? Params.TimbreTilt : 0.f;

    // 3-region hybrid distance rolloff:
    //   0..7.0 m plateau (0 dB flat), (7.0/d)^0.70 mid-field (~ -4.2 dB/doubling), smooth far cull.
    const float DistAtten = (Dist <= PlateauDistM) ? 1.0f : FMath::Pow(PlateauDistM / Dist, MidFieldExponent);
    const bool bIsRival = (Params.Category == ESpatialCategory::RivalGT3 || Params.Category == ESpatialCategory::RivalEV);
    const float Cull = bIsRival
        ? (1.f - FMath::SmoothStep(RivalCullStartM, RivalCullEndM, Dist))
        : (1.f - FMath::SmoothStep(EventCullStartM, EventCullEndM, Dist));

    // Directivity, perspective trims & pan spread per category.
    float Directivity = 1.f;
    float PerspMul = 1.f;
    float PanSpread = 0.88f;
    float Fc = 13000.f;

    if (Params.Category == ESpatialCategory::RivalGT3)
    {
        Directivity = 1.f + 0.24f * ExhaustDot;
        // Calibrated perspective trims: Far Chase (-2.0 dB) > Close Chase (-3.5 dB) > Hood (-6.5 dB).
        PerspMul = MonoPanRmsComp * BaseCloseCalib * (1.f - 0.24f * FarTrim) * (1.f - 0.25f * HoodTrim);
        PanSpread = 0.90f;
        Fc = FMath::Clamp(14000.f / (1.f + 0.065f * FMath::Max(0.f, Dist - 4.f)), 1600.f, 14000.f);
        Fc *= 1.f + 0.24f * FMath::Min(FrontDot, 0.f);
        Fc *= 1.f + 0.12f * FMath::Max(ExhaustDot, 0.f) + Tilt;
    }
    else if (Params.Category == ESpatialCategory::RivalEV)
    {
        Directivity = 1.f + 0.10f * ExhaustDot;
        PerspMul = MonoPanRmsComp * BaseCloseCalib * (1.f - 0.24f * FarTrim) * (1.f - 0.25f * HoodTrim);
        PanSpread = 0.90f;
        // Gentle EV air-absorption protection (< 45 m) preserves 2.5-7 kHz inverter legibility.
        const float NearSlope = 0.024f * FMath::Min(FMath::Max(0.f, Dist - 4.f), 41.f);
        const float FarSlope = 0.058f * FMath::Max(0.f, Dist - 45.f);
        Fc = FMath::Clamp(15000.f / (1.f + NearSlope + FarSlope), 2200.f, 15000.f);
        Fc *= 1.f + 0.16f * FMath::Min(FrontDot, 0.f);
        Fc *= 1.f + 0.06f * FMath::Max(ExhaustDot, 0.f) + Tilt;
    }
    else
    {
        // Impacts, Scrapes & Props share the same 3-region hybrid distance rolloff, constant-power pan,
        // air-absorption LPF, Hood windscreen cap, micro-ITD, and reverb send curve.
        Directivity = 1.f;
        PerspMul = 1.f;
        PanSpread = 0.88f;
        Fc = FMath::Clamp(13000.f / (1.f + 0.065f * FMath::Max(0.f, Dist - 4.f)), 1400.f, 13000.f);
        Fc *= 1.f + 0.18f * FMath::Min(FrontDot, 0.f);
    }

    const float HoodCapFc = FMath::Lerp(16000.f, 6500.f, HoodTrim);
    Fc = FMath::Clamp(FMath::Min(Fc, HoodCapFc), 900.f, 16000.f);
    // 330 kph resampling anti-aliasing: cap air/post LPF to min(Fc, 0.42 * Rate / Step) when Step > 1.35.
    Fc = ComputeAntiAliasCutoffHz(Fc, SafeRate, Params.MaxResampleStep);

    Out.SpatialGain = PerspMul * DistAtten * Cull * Directivity;
    const float PanClamped = Pan * PanSpread;
    const float Theta = (PanClamped + 1.f) * 0.25f * UE_PI;
    Out.GainL = Out.SpatialGain * FMath::Cos(Theta);
    Out.GainR = Out.SpatialGain * FMath::Sin(Theta);
    Out.AirCutoffHz = Fc;
    Out.AirLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * Fc * Dt);
    Out.DopplerRatio = ComputeDopplerRatio(Closing);
    Out.ItdDelaySamples = FMath::Clamp(FMath::Abs(Pan) * 0.00042f * SafeRate, 0.f, float(FMicroItdDelay::BufSize - 4));
    Out.bDelayLeft = (Pan > 0.f);
    Out.ReverbSend = bIsRival
        ? (Out.SpatialGain * FMath::Clamp(0.18f + 0.42f * Unit((Dist - 6.f) / 40.f), 0.14f, 0.60f))
        : (Out.SpatialGain * FMath::Clamp(0.12f + 0.36f * Unit((Dist - 5.f) / 35.f), 0.10f, 0.48f));
    return Out;
}
}
