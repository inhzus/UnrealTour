#include "TourAudioSpatial.h"
#include "TourAudioDsp.h"
#include "TourAudioPackProfile.h"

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
    namespace ST = HdrPriorityAcoustics::SpatialTuning;
    FDualAnchorGeometry Out;
    const FRotationMatrix CamMat(CamRot);
    const FVector CamFwd = CamMat.GetScaledAxis(EAxis::X);
    const FVector CamRight = CamMat.GetScaledAxis(EAxis::Y);
    const FVector CamUp = CamMat.GetScaledAxis(EAxis::Z);

    const FVector DeltaFocusM = (SourcePosCm - FocusPosCm) * 0.01;
    const double DistM = DeltaFocusM.Size();
    if (!FMath::IsFinite(DistM))
    {
        Out.DistanceM = 1000.f;
        return Out;
    }
    const FVector DirFocus = (DistM > 1.e-3) ? (DeltaFocusM / DistM) : CamFwd;

    const double PanBlend = FMath::SmoothStep(double(PanBlendNearM), double(PanBlendFarM), DistM);
    const FVector PanOrigin = FMath::Lerp(FocusPosCm, CamPosCm, PanBlend);
    const FVector DeltaPanM = (SourcePosCm - PanOrigin) * 0.01;
    const double DistPanM = DeltaPanM.Size();
    const FVector DirPan = (DistPanM > 1.e-3) ? (DeltaPanM / DistPanM) : CamFwd;

    const FVector DeltaCamM = (SourcePosCm - CamPosCm) * 0.01;
    const double DistCamM = DeltaCamM.Size();
    const FVector DirCam = (DistCamM > 1.e-3) ? (DeltaCamM / DistCamM) : DirFocus;

    const FVector SafeSrcVel = (FMath::IsFinite(SourceVelMps.X) && FMath::IsFinite(SourceVelMps.Y) && FMath::IsFinite(SourceVelMps.Z))
        ? SourceVelMps : FVector::ZeroVector;
    const FVector SafeLisVel = (FMath::IsFinite(ListenerVelMps.X) && FMath::IsFinite(ListenerVelMps.Y) && FMath::IsFinite(ListenerVelMps.Z))
        ? ListenerVelMps : FVector::ZeroVector;

    Out.DistanceM = float(DistM);
    Out.Pan = float(FMath::Clamp((DeltaPanM | CamRight) / FMath::Max(DistPanM, double(ST::PanMinDenomM)), -1., 1.));
    Out.FrontDot = float(FMath::Clamp(DirPan | CamFwd, -1., 1.));
    Out.ElevationDot = float(FMath::Clamp(DirPan | CamUp, -1., 1.));
    Out.ExhaustDot = float(FMath::Clamp(DirFocus | SourceForward, -1., 1.));
    Out.RadialVelMps = float(FMath::Clamp(-((SafeSrcVel - SafeLisVel) | DirCam), -double(ST::MaxClosingMps), double(ST::MaxClosingMps)));
    return Out;
}

FSpatialResult FSpatializer::Evaluate(const FSpatialSourceParams& Params, float SampleRate)
{
    namespace ST = HdrPriorityAcoustics::SpatialTuning;
    FSpatialResult Out;
    const float SafeRate = FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz);
    const float Dist = FMath::Max(FMath::IsFinite(Params.DistanceM) ? Params.DistanceM : 100.f, ST::MinSafeDistM);
    const float Pan = FMath::Clamp(FMath::IsFinite(Params.Pan) ? Params.Pan : 0.f, -1.f, 1.f);
    const float FrontDot = FMath::Clamp(FMath::IsFinite(Params.FrontDot) ? Params.FrontDot : 0.f, -1.f, 1.f);
    const float ExhaustDot = FMath::Clamp(FMath::IsFinite(Params.ExhaustDot) ? Params.ExhaustDot : 0.f, -1.f, 1.f);
    const float Closing = FMath::Clamp(FMath::IsFinite(Params.RadialVelMps) ? Params.RadialVelMps : 0.f, -ST::MaxClosingMps, ST::MaxClosingMps);
    const float HoodTrim = Unit(FMath::IsFinite(Params.HoodTrim) ? Params.HoodTrim : 0.f);
    const float FarTrim = Unit(FMath::IsFinite(Params.FarTrim) ? Params.FarTrim : 0.f);
    const float Tilt = FMath::IsFinite(Params.TimbreTilt) ? Params.TimbreTilt : 0.f;

    const float DistAtten = (Dist <= PlateauDistM) ? 1.0f : FMath::Pow(PlateauDistM / Dist, MidFieldExponent);
    const bool bIsRival = (Params.Category == ESpatialCategory::RivalGT3 || Params.Category == ESpatialCategory::RivalEV);
    const float Cull = bIsRival
        ? (1.f - FMath::SmoothStep(RivalCullStartM, RivalCullEndM, Dist))
        : (1.f - FMath::SmoothStep(EventCullStartM, EventCullEndM, Dist));

    float Directivity = 1.f;
    float PerspMul = 1.f;
    float PanSpread = ST::EventPanSpread;
    float Fc = ST::EventAirFcBaseHz;

    if (Params.Category == ESpatialCategory::RivalGT3)
    {
        Directivity = 1.f + ST::RivalGt3Directivity * ExhaustDot;
        PerspMul = MonoPanRmsComp * BaseCloseCalib * (1.f - ST::FarPerspAtten * FarTrim) * (1.f - ST::HoodPerspAtten * HoodTrim);
        PanSpread = ST::RivalPanSpread;
        Fc = FMath::Clamp(ST::Gt3AirFcBaseHz / (1.f + ST::Gt3AirSlope * FMath::Max(0.f, Dist - ST::Gt3AirRefDistM)), ST::Gt3AirFcMinHz, ST::Gt3AirFcBaseHz);
        Fc *= 1.f + ST::RivalGt3Directivity * FMath::Min(FrontDot, 0.f);
        Fc *= 1.f + 0.12f * FMath::Max(ExhaustDot, 0.f) + Tilt;
    }
    else if (Params.Category == ESpatialCategory::RivalEV)
    {
        Directivity = 1.f + ST::RivalEvDirectivity * ExhaustDot;
        PerspMul = MonoPanRmsComp * BaseCloseCalib * (1.f - ST::FarPerspAtten * FarTrim) * (1.f - ST::HoodPerspAtten * HoodTrim);
        PanSpread = ST::RivalPanSpread;
        const float NearSlope = ST::EvAirNearSlope * FMath::Min(FMath::Max(0.f, Dist - ST::Gt3AirRefDistM), ST::EvAirNearSpanM);
        const float FarSlope = ST::EvAirFarSlope * FMath::Max(0.f, Dist - ST::EvAirFarRefM);
        Fc = FMath::Clamp(ST::EvAirFcBaseHz / (1.f + NearSlope + FarSlope), ST::EvAirFcMinHz, ST::EvAirFcBaseHz);
        Fc *= 1.f + 0.16f * FMath::Min(FrontDot, 0.f);
        Fc *= 1.f + 0.06f * FMath::Max(ExhaustDot, 0.f) + Tilt;
    }
    else
    {
        Fc = FMath::Clamp(ST::EventAirFcBaseHz / (1.f + ST::Gt3AirSlope * FMath::Max(0.f, Dist - ST::Gt3AirRefDistM)), ST::EventAirFcMinHz, ST::EventAirFcBaseHz);
        Fc *= 1.f + 0.18f * FMath::Min(FrontDot, 0.f);
    }

    const float HoodCapFc = FMath::Lerp(ST::HoodCapFcOpenHz, ST::HoodCapFcClosedHz, HoodTrim);
    Fc = FMath::Clamp(FMath::Min(Fc, HoodCapFc), ST::AirFcMinClampHz, ST::HoodCapFcOpenHz);
    // Audio 3.0 Wave 3.0B Pillar 5: Zero-ray geometric occlusion smooth diffraction LPF & direct path attenuation
    // (0-default safe -> bit-identical when Occlusion == 0).
    namespace GO = GeometricOcclusionAcoustics;
    const float Occl = Unit(FMath::IsFinite(Params.Occlusion) ? Params.Occlusion : 0.f);
    float DirectOcclMul = 1.f;
    float RevOcclMul = 1.f;
    if (Occl > GO::ActiveEps)
    {
        const float OcclFcScale = FMath::Lerp(1.f, GO::AirFcOccludedMinScale, Occl);
        Fc = FMath::Clamp(Fc * OcclFcScale, GO::MinDiffractionFcHz, ST::HoodCapFcOpenHz);
        DirectOcclMul = 1.f - GO::DirectAttenMax * Occl;
        RevOcclMul = 1.f - GO::ReverbAttenMax * Occl;
    }
    Fc = ComputeAntiAliasCutoffHz(Fc, SafeRate, Params.MaxResampleStep);

    const float BaseSpatialGain = PerspMul * DistAtten * Cull * Directivity;
    Out.SpatialGain = BaseSpatialGain * DirectOcclMul;
    const float PanClamped = Pan * PanSpread;
    const float Theta = (PanClamped + 1.f) * 0.25f * UE_PI;
    Out.GainL = Out.SpatialGain * FMath::Cos(Theta);
    Out.GainR = Out.SpatialGain * FMath::Sin(Theta);
    Out.AirCutoffHz = Fc;
    Out.AirLpCoef = ComputeOnePoleLpCoef(SafeRate, Fc);
    Out.DopplerRatio = ComputeDopplerRatio(Closing);
    Out.ItdDelaySamples = FMath::Clamp(FMath::Abs(Pan) * ST::MaxItdSec * SafeRate, 0.f, float(FMicroItdDelay::BufSize - 4));
    Out.bDelayLeft = (Pan > 0.f);
    Out.ReverbSend = bIsRival
        ? (BaseSpatialGain * RevOcclMul * FMath::Clamp(ST::RivalRevBase + ST::RivalRevSpan * Unit((Dist - 6.f) / 40.f), ST::RivalRevMin, ST::RivalRevMax))
        : (BaseSpatialGain * RevOcclMul * FMath::Clamp(ST::EventRevBase + ST::EventRevSpan * Unit((Dist - 5.f) / 35.f), ST::EventRevMin, ST::EventRevMax));
    return Out;
}
}
