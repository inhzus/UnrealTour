#include "TourTvDirector.h"
#include "TourTvCameraRigs.h"
#include "TourChaseCamera.h"

namespace TourTvDirectorInternal
{
    inline double WrapStationM(double StationM, double TrackLenM)
    {
        if (TrackLenM <= 1.0) return 0.0;
        double W = FMath::Fmod(StationM, TrackLenM);
        if (W < 0.0) W += TrackLenM;
        return W;
    }

    inline bool IsClassicTransition(ETourTvShotType From, ETourTvShotType To)
    {
        if (From == To) return false;
        switch (From)
        {
        case ETourTvShotType::FrontApproach:
            return To == ETourTvShotType::ApexPan
                || To == ETourTvShotType::RearReceding
                || To == ETourTvShotType::LowKerb;
        case ETourTvShotType::ApexPan:
            return To == ETourTvShotType::RearReceding
                || To == ETourTvShotType::ElevatedSweep
                || To == ETourTvShotType::FrontApproach;
        case ETourTvShotType::RearReceding:
            return To == ETourTvShotType::FrontApproach
                || To == ETourTvShotType::ElevatedSweep
                || To == ETourTvShotType::ApexPan;
        case ETourTvShotType::ElevatedSweep:
            return To == ETourTvShotType::FrontApproach
                || To == ETourTvShotType::ApexPan
                || To == ETourTvShotType::LowKerb;
        case ETourTvShotType::LowKerb:
            return To == ETourTvShotType::RearReceding
                || To == ETourTvShotType::FrontApproach
                || To == ETourTvShotType::ElevatedSweep;
        }
        return false;
    }

    inline bool IsRacecraftBattleState(TourRace::ERacecraftState State)
    {
        return State == TourRace::ERacecraftState::Overtaking
            || State == TourRace::ERacecraftState::Defending
            || State == TourRace::ERacecraftState::SideBySide
            || State == TourRace::ERacecraftState::Drafting;
    }
}

double FTourTvDirector::FCritSpring::Advance(double Target, double OmegaRadS, double Dt)
{
    if (Dt <= 0.0 || !FMath::IsFinite(Dt) || !FMath::IsFinite(Target))
    {
        return Value;
    }
    // Exact analytical critically damped spring integration (unconditionally stable for any Dt).
    const double W = FMath::Max(0.1, OmegaRadS);
    const double E = FMath::Exp(-W * Dt);
    const double Err = Value - Target;
    const double C1 = Err;
    const double C2 = Velocity + W * Err;
    Value = Target + (C1 + C2 * Dt) * E;
    Velocity = (C2 - W * (C1 + C2 * Dt)) * E;
    if (!FMath::IsFinite(Value) || !FMath::IsFinite(Velocity))
    {
        Value = Target;
        Velocity = 0.0;
    }
    return Value;
}

void FTourTvDirector::ConfigureForCircuit(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& InSurvey)
{
    ActiveCircuitId = CircuitId;
    Survey = InSurvey;

    TArray<FTourTvCameraRig> Combined = TourTvCameraRigs::GetCuratedRigs(CircuitId);
    if (Survey.IsValid())
    {
        if (Combined.IsEmpty())
        {
            Combined = GenerateProceduralRigs(*Survey);
        }
        else
        {
            // Append 4-6 procedural high-visibility bIsBackupSafe sweep rigs for guaranteed occlusion escape.
            TArray<FTourTvCameraRig> Backups = GenerateBackupSafeRigs(*Survey);
            Combined.Append(MoveTemp(Backups));
        }
    }
    BuildResolvedRigs(Combined);
    Reset();
}

void FTourTvDirector::ConfigureWithRigs(
    const TArray<FTourTvCameraRig>& InRigs,
    const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& InSurvey)
{
    Survey = InSurvey;
    BuildResolvedRigs(InRigs);
    Reset();
}

void FTourTvDirector::Reset()
{
    ActiveRigIndex = INDEX_NONE;
    ClockS = 0.0;
    DwellS = 0.0;
    TimeSinceLastCutS = 100.0;
    OccludedAccumS = 0.0;
    DriftElapsedS = 0.0;
    LastScreenDirSign = 0.0;
    bPendingFocusCut = true;
    bHasAim = false;
    SmoothedAimDir = FVector::ForwardVector;
    ZoomFovSpring.Snap(42.0);
    BattleBlend = 0.0;
    ActiveBattleRivalIndex = INDEX_NONE;
    bBattleLatched = false;
    LastOutput = {};
    BlacklistUntilS.Init(-1.0, Rigs.Num());
}

void FTourTvDirector::OnFocusCarChanged()
{
    bPendingFocusCut = true;
    OccludedAccumS = 0.0;
}

bool FTourTvDirector::IsRigBlacklisted(int32 RigIndex) const
{
    return BlacklistUntilS.IsValidIndex(RigIndex) && ClockS < BlacklistUntilS[RigIndex];
}

double FTourTvDirector::GetRigBlacklistRemainingS(int32 RigIndex) const
{
    if (!BlacklistUntilS.IsValidIndex(RigIndex)) return 0.0;
    return FMath::Max(0.0, BlacklistUntilS[RigIndex] - ClockS);
}

void FTourTvDirector::BuildResolvedRigs(const TArray<FTourTvCameraRig>& InSpecs)
{
    RigSpecs = InSpecs;
    Rigs.Reset();
    Rigs.Reserve(InSpecs.Num());
    BlacklistUntilS.Init(-1.0, InSpecs.Num());

    const bool bHasSurvey = Survey.IsValid() && Survey->LengthCm > 100.0;
    const double TrackLenM = bHasSurvey ? (Survey->LengthCm * 0.01) : 5000.0;

    for (const FTourTvCameraRig& Spec : InSpecs)
    {
        FResolvedRig Resolved;
        Resolved.Spec = Spec;
        Resolved.TrackSideSign = (Spec.LateralOffsetM >= 0.0) ? 1.0 : -1.0;

        if (Spec.bUseWorldAnchor)
        {
            Resolved.BaseAnchorWorldCm = Spec.WorldAnchorCm;
            Resolved.RoadZCm = Spec.WorldAnchorCm.Z - Spec.HeightAboveRoadM * 100.0;
            Resolved.DriftWorldVelMps = Spec.DriftVelMps;
        }
        else if (bHasSurvey)
        {
            const double AnchorCm = TourTvDirectorInternal::WrapStationM(Spec.AnchorStationM, TrackLenM) * 100.0;
            const int32 Idx = Survey->SampleIndex(AnchorCm);
            const FVector RoadCenter = Survey->At(Idx);
            const FVector Along2D = Survey->Along2D(Idx);
            const FVector Right2D = (FVector::UpVector ^ Along2D).GetSafeNormal();

            const double LatCm = Spec.LateralOffsetM * 100.0;
            const double Camber = Survey->CamberAt(Idx);
            const double RoadEdgeZCm = RoadCenter.Z - LatCm * FMath::Tan(Camber) * 0.35;
            Resolved.RoadZCm = RoadCenter.Z;

            FVector AnchorPos = RoadCenter + Right2D * LatCm;
            AnchorPos.Z = RoadEdgeZCm + Spec.HeightAboveRoadM * 100.0;

            // Detect Suzuka underpass portal rigs vs above-ground hillside rigs.
            bool bInUnderpassCorridor = false;
            if (Survey->Crossover.bActive)
            {
                const double UStart = Survey->Crossover.UnderpassStartM - 45.0;
                const double UEnd = Survey->Crossover.UnderpassEndM + 45.0;
                const double WrappedAnchorM = TourTvDirectorInternal::WrapStationM(Spec.AnchorStationM, TrackLenM);
                bInUnderpassCorridor = (WrappedAnchorM >= UStart && WrappedAnchorM <= UEnd)
                    && (Spec.HeightAboveRoadM <= 4.0);
                Resolved.bIsUnderpassRig = bInUnderpassCorridor;

                // If anchor XY sits inside crossover AABB and rig serves underpass, clamp strictly below soffit.
                if (bInUnderpassCorridor && Survey->Crossover.AabbCm.bIsValid
                    && Survey->Crossover.AabbCm.IsInsideOrOn(FVector2D(AnchorPos.X, AnchorPos.Y)))
                {
                    const double MaxZ = Survey->Crossover.OverpassSoffitZCm - Tuning.OverpassSoffitMarginCm;
                    AnchorPos.Z = FMath::Min(AnchorPos.Z, MaxZ);
                }
            }

            // Ensure non-underpass rigs never spawn inside a sloped hillside on 3D circuits (Spa/Suzuka).
            if (!bInUnderpassCorridor && Survey->ElevationFallback.IsValid())
            {
                double TerrainM = 0.0;
                if (Survey->ElevationFallback.SampleHeightM(AnchorPos.X, AnchorPos.Y, TerrainM))
                {
                    const bool bInsideCrossoverAabb = Survey->Crossover.bActive
                        && Survey->Crossover.AabbCm.bIsValid
                        && Survey->Crossover.AabbCm.IsInsideOrOn(FVector2D(AnchorPos.X, AnchorPos.Y));
                    if (!bInsideCrossoverAabb)
                    {
                        const double MinGroundClearCm = (Spec.ShotType == ETourTvShotType::LowKerb) ? 140.0 : 250.0;
                        AnchorPos.Z = FMath::Max(AnchorPos.Z, TerrainM * 100.0 + MinGroundClearCm);
                    }
                }
            }

            Resolved.BaseAnchorWorldCm = AnchorPos;
            // Convert spline-local DriftVelMps (X = along track, Y = right, Z = up) to world velocity.
            Resolved.DriftWorldVelMps = Along2D * Spec.DriftVelMps.X
                + Right2D * Spec.DriftVelMps.Y
                + FVector::UpVector * Spec.DriftVelMps.Z;
        }
        else
        {
            Resolved.BaseAnchorWorldCm = FVector(Spec.AnchorStationM * 100.0, Spec.LateralOffsetM * 100.0, Spec.HeightAboveRoadM * 100.0);
            Resolved.DriftWorldVelMps = Spec.DriftVelMps;
        }

        Rigs.Add(MoveTemp(Resolved));
    }
}

FVector FTourTvDirector::EvaluateRigPositionCm(int32 RigIdx, double ElapsedDriftS, double FocusStationM, FVector& OutVelMps) const
{
    OutVelMps = FVector::ZeroVector;
    if (!Rigs.IsValidIndex(RigIdx)) return FVector::ZeroVector;

    const FResolvedRig& Rig = Rigs[RigIdx];
    FVector PosCm = Rig.BaseAnchorWorldCm;

    const double DriftSpeedMps = Rig.DriftWorldVelMps.Size();
    if (DriftSpeedMps > 1.e-4 && Rig.Spec.MaxDriftDistM > 1.e-3 && ElapsedDriftS > 0.0)
    {
        const double TravelM = DriftSpeedMps * ElapsedDriftS;
        if (TravelM < Rig.Spec.MaxDriftDistM)
        {
            PosCm += Rig.DriftWorldVelMps * (ElapsedDriftS * 100.0);
            OutVelMps = Rig.DriftWorldVelMps;
        }
        else
        {
            const FVector DriftDir = Rig.DriftWorldVelMps / DriftSpeedMps;
            PosCm += DriftDir * (Rig.Spec.MaxDriftDistM * 100.0);
            OutVelMps = FVector::ZeroVector;
        }
    }

    if (Survey.IsValid() && Survey->Crossover.bActive)
    {
        ClampCameraUnderBridgeSoffit(Survey->Crossover, FocusStationM, PosCm, Tuning.OverpassSoffitMarginCm);
    }
    return PosCm;
}

bool FTourTvDirector::IsStationInInterval(double StationM, double StartM, double EndM, double TrackLenM) const
{
    if (TrackLenM <= 1.0) return false;
    const double S = TourTvDirectorInternal::WrapStationM(StationM, TrackLenM);
    const double A = TourTvDirectorInternal::WrapStationM(StartM, TrackLenM);
    const double B = TourTvDirectorInternal::WrapStationM(EndM, TrackLenM);
    if (A <= B)
    {
        return S >= A && S <= B;
    }
    // Wrap-around across Start/Finish line (e.g., 5720 -> 260 on Silverstone).
    return S >= A || S <= B;
}

double FTourTvDirector::CircularDeltaM(double FromM, double ToM, double TrackLenM) const
{
    if (TrackLenM <= 1.0) return ToM - FromM;
    double D = TourTvDirectorInternal::WrapStationM(ToM, TrackLenM) - TourTvDirectorInternal::WrapStationM(FromM, TrackLenM);
    if (D > 0.5 * TrackLenM) D -= TrackLenM;
    if (D < -0.5 * TrackLenM) D += TrackLenM;
    return D;
}

double FTourTvDirector::DistanceToExitM(double StationM, double EnterM, double ExitM, double TrackLenM) const
{
    if (!IsStationInInterval(StationM, EnterM, ExitM, TrackLenM))
    {
        return -1.0;
    }
    const double S = TourTvDirectorInternal::WrapStationM(StationM, TrackLenM);
    const double B = TourTvDirectorInternal::WrapStationM(ExitM, TrackLenM);
    double Rem = B - S;
    if (Rem < 0.0) Rem += TrackLenM;
    return Rem;
}

bool FTourTvDirector::DoesSegmentIntersectCrossoverBridge(
    const TourCircuit::FCrossoverZone& Crossover,
    const FVector& SegmentACm,
    const FVector& SegmentBCm)
{
    if (!Crossover.bActive || !Crossover.AabbCm.bIsValid)
    {
        return false;
    }
    // Bridge deck slab occupies Crossover.AabbCm in XY and [OverpassSoffitZCm - 25, OverpassSoffitZCm + 240] in Z
    // (covers soffit beam, 100 cm deck thickness, and solid bridge parapets/barriers).
    const FVector BoxMin(Crossover.AabbCm.Min.X, Crossover.AabbCm.Min.Y, Crossover.OverpassSoffitZCm - 25.0);
    const FVector BoxMax(Crossover.AabbCm.Max.X, Crossover.AabbCm.Max.Y, Crossover.OverpassSoffitZCm + 240.0);

    const FVector D = SegmentBCm - SegmentACm;
    double TMin = 0.0;
    double TMax = 1.0;

    auto ClipAxis = [&](double Origin, double Dir, double MinB, double MaxB) -> bool
    {
        if (FMath::Abs(Dir) < 1.e-6)
        {
            return (Origin >= MinB && Origin <= MaxB);
        }
        double T1 = (MinB - Origin) / Dir;
        double T2 = (MaxB - Origin) / Dir;
        if (T1 > T2) Swap(T1, T2);
        TMin = FMath::Max(TMin, T1);
        TMax = FMath::Min(TMax, T2);
        return TMin <= TMax;
    };

    if (!ClipAxis(SegmentACm.X, D.X, BoxMin.X, BoxMax.X)) return false;
    if (!ClipAxis(SegmentACm.Y, D.Y, BoxMin.Y, BoxMax.Y)) return false;
    if (!ClipAxis(SegmentACm.Z, D.Z, BoxMin.Z, BoxMax.Z)) return false;
    return TMax >= 0.0 && TMin <= 1.0;
}

bool FTourTvDirector::ClampCameraUnderBridgeSoffit(
    const TourCircuit::FCrossoverZone& Crossover,
    double FocusStationM,
    FVector& InOutCamPosCm,
    double MarginCm)
{
    if (!Crossover.bActive || !Crossover.AabbCm.bIsValid)
    {
        return false;
    }
    const double StartM = Crossover.UnderpassStartM - FTourChaseCamera::UnderpassApproachMarginM;
    const double EndM = Crossover.UnderpassEndM + FTourChaseCamera::UnderpassApproachMarginM;
    if (FocusStationM < StartM || FocusStationM > EndM)
    {
        return false;
    }
    if (!Crossover.AabbCm.IsInsideOrOn(FVector2D(InOutCamPosCm.X, InOutCamPosCm.Y)))
    {
        return false;
    }
    const double MaxCamZCm = Crossover.OverpassSoffitZCm - MarginCm;
    if (InOutCamPosCm.Z > MaxCamZCm)
    {
        InOutCamPosCm.Z = MaxCamZCm;
        return true;
    }
    return false;
}

double FTourTvDirector::CompressBroadcastAudioDistanceM(double RawDistM)
{
    if (!FMath::IsFinite(RawDistM) || RawDistM <= 0.0)
    {
        return 0.0;
    }
    constexpr double PivotM = 16.0;
    constexpr double SpanM = 36.0;
    constexpr double ScaleM = 75.0;
    if (RawDistM <= PivotM)
    {
        return RawDistM;
    }
    const double Compressed = PivotM + SpanM * FMath::Tanh((RawDistM - PivotM) / ScaleM);
    return FMath::Min(RawDistM, Compressed);
}

bool FTourTvDirector::ProjectWorldPointToViewportUV(
    const FVector& CamPosCm,
    const FRotator& CamRot,
    float HorizontalFovDeg,
    const FVector& WorldPointCm,
    FVector2D& OutUV,
    double AspectRatio)
{
    const FRotationMatrix Mat(CamRot);
    const FVector Fwd = Mat.GetScaledAxis(EAxis::X);
    const FVector Right = Mat.GetScaledAxis(EAxis::Y);
    const FVector Up = Mat.GetScaledAxis(EAxis::Z);
    const FVector Delta = WorldPointCm - CamPosCm;

    const double Z = FVector::DotProduct(Delta, Fwd);
    if (Z <= 1.0)
    {
        OutUV = FVector2D(-1.0, -1.0);
        return false;
    }
    const double X = FVector::DotProduct(Delta, Right);
    const double Y = FVector::DotProduct(Delta, Up);

    const double SafeAspect = FMath::Max(0.5, AspectRatio);
    const double TanHalfH = FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(double(HorizontalFovDeg), 10.0, 170.0) * 0.5));
    const double TanHalfV = TanHalfH / SafeAspect;

    OutUV.X = 0.5 + 0.5 * (X / (Z * FMath::Max(1.e-6, TanHalfH)));
    OutUV.Y = 0.5 - 0.5 * (Y / (Z * FMath::Max(1.e-6, TanHalfV)));
    return true;
}

bool FTourTvDirector::IsAnalyticalLosBlocked(
    int32 RigIdx,
    const FVector& CamPosCm,
    const FTourTvCarSnapshot& Focus,
    double LookaheadS) const
{
    if (!Survey.IsValid() || !Rigs.IsValidIndex(RigIdx)) return false;

    const FResolvedRig& Rig = Rigs[RigIdx];
    const double TrackLenM = Survey->LengthCm * 0.01;

    // Predict car position LookaheadS ahead so bridge / crest cuts fire 0.30 s BEFORE occlusion.
    const FVector TargetRoofCm = Focus.WorldPosCm + Focus.WorldVelMps * (LookaheadS * 100.0) + FVector(0.0, 0.0, 115.0);
    const double PredictedStationM = TourTvDirectorInternal::WrapStationM(Focus.StationM + Focus.SpeedMps * LookaheadS, TrackLenM);

    // 1. Explicit rig exclusion range (e.g., Suzuka Degner 2 & Crossover/130R excluding underpass).
    if (Rig.Spec.ExcludeStartM >= 0.0 && Rig.Spec.ExcludeEndM >= 0.0)
    {
        if (IsStationInInterval(Focus.StationM, Rig.Spec.ExcludeStartM, Rig.Spec.ExcludeEndM, TrackLenM)
            || IsStationInInterval(PredictedStationM, Rig.Spec.ExcludeStartM, Rig.Spec.ExcludeEndM, TrackLenM))
        {
            return true;
        }
    }

    // 2. Suzuka 3D Crossover analytical bridge slab guard.
    if (Survey->Crossover.bActive)
    {
        const auto& C = Survey->Crossover;
        const bool bCarInUnderpassNow = (Focus.StationM >= C.UnderpassStartM - 15.0 && Focus.StationM <= C.UnderpassEndM + 15.0);
        const bool bCarInUnderpassSoon = (PredictedStationM >= C.UnderpassStartM - 15.0 && PredictedStationM <= C.UnderpassEndM + 15.0);
        if (bCarInUnderpassNow || bCarInUnderpassSoon)
        {
            // High rig sitting above overpass soffit cannot safely view underpass traffic!
            if (CamPosCm.Z > C.OverpassSoffitZCm - Tuning.OverpassSoffitMarginCm)
            {
                return true;
            }
            if (DoesSegmentIntersectCrossoverBridge(C, CamPosCm, Focus.WorldPosCm + FVector(0.0, 0.0, 115.0))
                || DoesSegmentIntersectCrossoverBridge(C, CamPosCm, TargetRoofCm))
            {
                return true;
            }
        }
    }

    // 3. Undulating 3D terrain crest guard (e.g., Spa Eau Rouge -> Raidillon +16.8% blind crest).
    if (Survey->HasElevationVariation() && Survey->ElevationFallback.IsValid())
    {
        const bool bInUnderpass = Survey->Crossover.bActive
            && (Focus.StationM >= Survey->Crossover.UnderpassStartM - 25.0 && Focus.StationM <= Survey->Crossover.UnderpassEndM + 25.0);
        if (!bInUnderpass)
        {
            static constexpr double SampleTs[3] = { 0.30, 0.55, 0.78 };
            for (double T : SampleTs)
            {
                const FVector P = FMath::Lerp(CamPosCm, TargetRoofCm, T);
                if (Survey->Crossover.bActive && Survey->Crossover.AabbCm.bIsValid
                    && Survey->Crossover.AabbCm.IsInsideOrOn(FVector2D(P.X, P.Y)))
                {
                    continue;
                }
                double TerrainM = 0.0;
                if (Survey->ElevationFallback.SampleHeightM(P.X, P.Y, TerrainM))
                {
                    // Sightline genuinely penetrates intervening terrain crest (>25 cm below coarse terrain grid).
                    if (P.Z < TerrainM * 100.0 - 25.0)
                    {
                        return true;
                    }
                }
            }
        }
    }

    return false;
}

double FTourTvDirector::ComputeRigScore(
    int32 RigIdx,
    const FTourTvDirectorInput& In,
    bool bBattleNearby,
    bool bStandingStartHold,
    bool bIsCurrentRig,
    double TrackLenM) const
{
    const FResolvedRig& Rig = Rigs[RigIdx];
    const FTourTvCameraRig& Spec = Rig.Spec;

    FVector DummyVel;
    const FVector CamPosCm = EvaluateRigPositionCm(RigIdx, bIsCurrentRig ? DriftElapsedS : 0.0, In.Focus.StationM, DummyVel);
    const double DistM = FVector::Dist(CamPosCm, In.Focus.WorldPosCm) * 0.01;
    if (!FMath::IsFinite(DistM) || DistM > Spec.MaxRangeM)
    {
        return -1000.0;
    }

    // Hard analytical LOS / exclusion check (Suzuka underpass & Spa crest guard).
    if (IsAnalyticalLosBlocked(RigIdx, CamPosCm, In.Focus, Tuning.BridgeEarlyCutLeadS))
    {
        return -1000.0;
    }

    // 1. Zone coverage score W_zone (0..40)
    double WZone = 0.0;
    const bool bInZone = IsStationInInterval(In.Focus.StationM, Spec.EnterStationM, Spec.ExitStationM, TrackLenM);
    if (bInZone)
    {
        const double RemExitM = DistanceToExitM(In.Focus.StationM, Spec.EnterStationM, Spec.ExitStationM, TrackLenM);
        const double PeakDistM = FMath::Abs(CircularDeltaM(In.Focus.StationM, Spec.PeakStationM, TrackLenM));
        const double SigmaM = FMath::Max(60.0, 0.35 * FMath::Abs(CircularDeltaM(Spec.EnterStationM, Spec.ExitStationM, TrackLenM)));
        const double Gauss = FMath::Exp(-0.5 * FMath::Square(PeakDistM / SigmaM));
        WZone = 25.0 + 15.0 * Gauss;
        if (RemExitM >= 0.0 && RemExitM < 25.0)
        {
            WZone *= (RemExitM / 25.0);
        }
    }
    else
    {
        // Outside zone: backup-safe rigs still receive modest fallback utility if in range.
        WZone = Spec.bIsBackupSafe ? 6.0 : -18.0;
    }

    // 2. Distance comfort score W_dist (0..25)
    double WDist = 0.0;
    if (DistM < 9.0)
    {
        WDist = -15.0 + 25.0 * FMath::Clamp(DistM / 9.0, 0.0, 1.0);
    }
    else if (DistM <= 110.0)
    {
        const double NearRamp = FMath::Clamp((DistM - 9.0) / 9.0, 0.0, 1.0);
        WDist = 15.0 + 10.0 * NearRamp;
    }
    else
    {
        const double FarStart = FMath::Min(110.0, 0.85 * Spec.MaxRangeM);
        const double FarSpan = FMath::Max(10.0, Spec.MaxRangeM - FarStart);
        const double FarAlpha = FMath::Clamp((DistM - FarStart) / FarSpan, 0.0, 1.0);
        WDist = 25.0 * (1.0 - FarAlpha * FarAlpha);
    }

    // 3. Shot-type alternating rhythm bonus W_rhythm (-12..+12)
    //    Ignored on focus-car switches (new car is at a completely different circuit sector).
    double WRhythm = 0.0;
    if (!bPendingFocusCut && Rigs.IsValidIndex(ActiveRigIndex) && !bIsCurrentRig)
    {
        const ETourTvShotType CurType = Rigs[ActiveRigIndex].Spec.ShotType;
        if (Spec.ShotType == CurType)
        {
            WRhythm = -10.0;
        }
        else if (TourTvDirectorInternal::IsClassicTransition(CurType, Spec.ShotType))
        {
            WRhythm = +12.0;
        }
        else
        {
            WRhythm = +5.0;
        }
    }

    // 4. 180-degree screen-direction axis continuity W_axis (-8..+8)
    double WAxis = 0.0;
    if (!bPendingFocusCut && Rigs.IsValidIndex(ActiveRigIndex) && !bIsCurrentRig && In.Focus.SpeedMps > 4.0)
    {
        if (Spec.ShotType == ETourTvShotType::ElevatedSweep
            || Rigs[ActiveRigIndex].Spec.ShotType == ETourTvShotType::ElevatedSweep)
        {
            WAxis = +8.0; // Neutral crane/aerial shot naturally resets the 180-deg line of action
        }
        else if (FMath::Abs(LastScreenDirSign) > 0.5)
        {
            const FVector LookDir = (In.Focus.WorldPosCm - CamPosCm).GetSafeNormal();
            const FVector CamRight = (FVector::UpVector ^ LookDir).GetSafeNormal();
            const double CandScreenSign = FMath::Sign(FVector::DotProduct(In.Focus.WorldVelMps, CamRight));
            if (CandScreenSign * LastScreenDirSign >= 0.0)
            {
                WAxis = +8.0;
            }
            else
            {
                // Allow axis crossing naturally at S-bend curvature reversals or hairpins (>120 deg).
                bool bNaturalAxisReset = false;
                if (Survey.IsValid())
                {
                    for (const TourCircuit::FBendSpec& B : Survey->Bends)
                    {
                        const double BendMidM = 0.5 * (B.EntryCm + B.ExitCm) * 0.01;
                        if (FMath::Abs(CircularDeltaM(In.Focus.StationM, BendMidM, TrackLenM)) < 85.0
                            && FMath::Abs(FMath::RadiansToDegrees(B.SignedAngleRad)) >= 110.0)
                        {
                            bNaturalAxisReset = true;
                            break;
                        }
                    }
                }
                WAxis = bNaturalAxisReset ? +4.0 : -8.0;
            }
        }
    }

    // 5. Two-car battle framing preference W_battle (0..+10)
    double WBattle = 0.0;
    if (bBattleNearby)
    {
        switch (Spec.ShotType)
        {
        case ETourTvShotType::ApexPan:       WBattle = +10.0; break;
        case ETourTvShotType::ElevatedSweep: WBattle = +9.0;  break;
        case ETourTvShotType::FrontApproach: WBattle = +7.0;  break;
        case ETourTvShotType::RearReceding:  WBattle = +4.0;  break;
        case ETourTvShotType::LowKerb:       WBattle = -6.0;  break; // Avoid foreground car blocking trailing car
        }
    }

    // 6. Standing-start preference: lock start straight FrontApproach during 5-red-lights hold.
    double WStart = 0.0;
    if (bStandingStartHold)
    {
        if (Spec.ShotType == ETourTvShotType::FrontApproach && bInZone)
        {
            WStart = +28.0;
        }
    }

    // 7. In-place dwell hysteresis bonus W_hyst (+18 while fresh, smoothly decays past MaxDwellS).
    double WHyst = 0.0;
    if (bIsCurrentRig)
    {
        if (DwellS < Tuning.MaxDwellS)
        {
            WHyst = 18.0;
        }
        else
        {
            // Decay aggressively past MaxDwellS so static rigs always yield to a fresh angle.
            WHyst = -15.0 - 10.0 * (DwellS - Tuning.MaxDwellS);
        }
    }

    // 8. Occlusion blacklist penalty P_occ (-100 while cooling down).
    const double POcc = IsRigBlacklisted(RigIdx) ? 100.0 : 0.0;

    // 9. Priority boost: curated landmark rigs >= 1.0 win during normal clear driving;
    //    procedural emergency backup rigs (PriorityWeight < 0.5) yield unless occlusion triggers.
    const double PriorityBoost = (Spec.PriorityWeight - 1.0f) * 35.0;

    return WZone + WDist + WRhythm + WAxis + WBattle + WStart + WHyst + PriorityBoost - POcc;
}

int32 FTourTvDirector::SelectBestRig(
    const FTourTvDirectorInput& In,
    bool bBattleNearby,
    bool bEmergencyOcclusion,
    int32 ExcludeRigIdx,
    double TrackLenM) const
{
    struct FCand
    {
        int32 Index = INDEX_NONE;
        double Score = -1.e9;
    };
    TArray<FCand, TInlineAllocator<32>> Candidates;
    Candidates.Reserve(Rigs.Num());

    for (int32 I = 0; I < Rigs.Num(); ++I)
    {
        if (I == ExcludeRigIdx) continue;
        double Score = ComputeRigScore(I, In, bBattleNearby, In.bStandingStartHold, I == ActiveRigIndex, TrackLenM);
        if (bEmergencyOcclusion && Rigs[I].Spec.bIsBackupSafe)
        {
            // Strongly prefer pre-verified bIsBackupSafe high-visibility sweep rigs on occlusion escape.
            Score += 55.0;
        }
        Candidates.Add({ I, Score });
    }

    Candidates.Sort([](const FCand& A, const FCand& B) { return A.Score > B.Score; });

    if (bEmergencyOcclusion && In.LosPrecheck.IsBound())
    {
        const FVector TargetRoofCm = In.Focus.WorldPosCm + FVector(0.0, 0.0, 115.0);
        const int32 CheckCount = FMath::Min(Candidates.Num(), 3);
        for (int32 K = 0; K < CheckCount; ++K)
        {
            if (Candidates[K].Score <= -500.0) break;
            FVector DummyVel;
            const FVector CandCamCm = EvaluateRigPositionCm(Candidates[K].Index, 0.0, In.Focus.StationM, DummyVel);
            if (In.LosPrecheck.IsClear(CandCamCm, TargetRoofCm))
            {
                return Candidates[K].Index;
            }
        }
    }

    if (!Candidates.IsEmpty() && Candidates[0].Score > -500.0)
    {
        return Candidates[0].Index;
    }

    // Ultimate fallback: pick closest non-excluded rig (preferring bIsBackupSafe) so camera never drops out.
    int32 BestIdx = INDEX_NONE;
    double BestDist = 1.e12;
    for (int32 I = 0; I < Rigs.Num(); ++I)
    {
        if (I == ExcludeRigIdx) continue;
        FVector DummyVel;
        const FVector Pos = EvaluateRigPositionCm(I, 0.0, In.Focus.StationM, DummyVel);
        if (IsAnalyticalLosBlocked(I, Pos, In.Focus, 0.0)) continue;
        double D = FVector::Dist(Pos, In.Focus.WorldPosCm);
        if (Rigs[I].Spec.bIsBackupSafe) D *= 0.65;
        if (D < BestDist)
        {
            BestDist = D;
            BestIdx = I;
        }
    }
    if (BestIdx == INDEX_NONE && !Rigs.IsEmpty())
    {
        BestIdx = (ExcludeRigIdx == 0 && Rigs.Num() > 1) ? 1 : 0;
    }
    return BestIdx;
}

void FTourTvDirector::UpdateBattleTracking(
    const FTourTvDirectorInput& In,
    double Dt,
    double TrackLenM,
    const FTourTvCarSnapshot*& OutRival)
{
    OutRival = nullptr;
    const double SearchDistM = bBattleLatched ? Tuning.BattleExitDistM : Tuning.BattleEnterDistM;

    const FTourTvCarSnapshot* BestRival = nullptr;
    double BestScore = 1.e9;

    for (const FTourTvCarSnapshot& R : In.Rivals)
    {
        if (R.CarIndex == In.Focus.CarIndex) continue;
        const double DistM = FVector::Dist(R.WorldPosCm, In.Focus.WorldPosCm) * 0.01;
        if (!FMath::IsFinite(DistM) || DistM > SearchDistM) continue;

        double WeightedDist = DistM;
        if (TourTvDirectorInternal::IsRacecraftBattleState(R.RacecraftState)
            || TourTvDirectorInternal::IsRacecraftBattleState(In.Focus.RacecraftState))
        {
            WeightedDist *= 0.80;
        }
        if (R.CarIndex == ActiveBattleRivalIndex)
        {
            WeightedDist -= 1.5; // Mild target stickiness when 3-wide
        }
        if (WeightedDist < BestScore)
        {
            BestScore = WeightedDist;
            BestRival = &R;
        }
    }

    if (BestRival)
    {
        bBattleLatched = true;
        ActiveBattleRivalIndex = BestRival->CarIndex;
        OutRival = BestRival;
    }
    else
    {
        bBattleLatched = false;
        ActiveBattleRivalIndex = INDEX_NONE;
    }

    const double TargetBlend = bBattleLatched ? 1.0 : 0.0;
    const double Tau = bBattleLatched ? Tuning.BattleRiseTauS : Tuning.BattleFallTauS;
    const double Alpha = (Dt > 0.0) ? (1.0 - FMath::Exp(-Dt / FMath::Max(1.e-3, Tau))) : 1.0;
    BattleBlend = FMath::Clamp(FMath::Lerp(BattleBlend, TargetBlend, Alpha), 0.0, 1.0);
    if (BattleBlend < 1.e-3 && !bBattleLatched) BattleBlend = 0.0;
}

double FTourTvDirector::ComputeTargetFovDeg(
    const FResolvedRig& Rig,
    const FVector& CamPosCm,
    const FVector& CamFwd,
    const FVector& CamRight,
    const FVector& CamUp,
    const FTourTvCarSnapshot& Focus,
    const FTourTvCarSnapshot* Rival,
    double CurBattleBlend) const
{
    const double DistM = FMath::Max(6.0, FVector::Dist(CamPosCm, Focus.WorldPosCm) * 0.01);
    // Effective 3D visual vehicle extent (m) for broadcast telephoto compression (24 deg far -> 44-58 deg near).
    const double EffectiveHeightM = FMath::Clamp(Focus.RoofHeightM * 2.35, 2.75, 3.45);
    const double TargetVfovRad = 2.0 * FMath::Atan(EffectiveHeightM / (2.0 * DistM * Tuning.TargetCarScreenFrac));
    const double TanHalfV = FMath::Tan(0.5 * TargetVfovRad);
    const double SoloHFovDeg = 2.0 * FMath::RadiansToDegrees(FMath::Atan(TanHalfV * Tuning.ReferenceAspectRatio));

    const double RigMin = FMath::Max(double(Tuning.GlobalMinFovDeg), double(Rig.Spec.MinFovDeg));
    const double RigMax = FMath::Min(double(Tuning.GlobalSoloMaxFovDeg), double(Rig.Spec.MaxFovDeg));
    double TargetFovDeg = FMath::Clamp(SoloHFovDeg, RigMin, FMath::Max(RigMin, RigMax));

    if (Rival && CurBattleBlend > 1.e-3)
    {
        const double SafeSpanFrac = FMath::Max(0.20, 1.0 - 2.0 * Tuning.BattleMarginFrac); // 0.72 for 14% margins
        const double CarRadiusCm = Tuning.BattleCarRadiusM * 100.0;
        const double CarVertRadiusCm = 140.0;

        auto ReqTanHalfHForCar = [&](const FVector& PosCm) -> double
        {
            const FVector Delta = PosCm - CamPosCm;
            const double Z = FMath::Max(250.0, FVector::DotProduct(Delta, CamFwd));
            const double X = FMath::Abs(FVector::DotProduct(Delta, CamRight));
            const double Y = FMath::Abs(FVector::DotProduct(Delta, CamUp));
            const double ReqH = (X + CarRadiusCm) / (Z * SafeSpanFrac);
            const double ReqVAsH = Tuning.ReferenceAspectRatio * ((Y + CarVertRadiusCm) / (Z * SafeSpanFrac));
            return FMath::Max(ReqH, ReqVAsH);
        };

        const double MaxTanH = FMath::Max(
            ReqTanHalfHForCar(Focus.WorldPosCm + FVector(0.0, 0.0, 65.0)),
            ReqTanHalfHForCar(Rival->WorldPosCm + FVector(0.0, 0.0, 65.0)));
        const double BattleHFovDeg = 2.0 * FMath::RadiansToDegrees(FMath::Atan(MaxTanH));
        const double BlendedBattleFov = FMath::Lerp(TargetFovDeg, FMath::Max(TargetFovDeg, BattleHFovDeg), CurBattleBlend);
        const double BattleCeiling = FMath::Min(double(Tuning.GlobalBattleMaxFovDeg),
            FMath::Max(RigMax + 8.0, BattleHFovDeg));
        TargetFovDeg = FMath::Clamp(BlendedBattleFov, RigMin, FMath::Max(RigMin, BattleCeiling));
    }

    return FMath::Clamp(TargetFovDeg, double(Tuning.GlobalMinFovDeg), double(Tuning.GlobalBattleMaxFovDeg));
}

void FTourTvDirector::CommitRigCut(int32 NewRigIdx, const FTourTvDirectorInput& In, double TrackLenM)
{
    ActiveRigIndex = NewRigIdx;
    DwellS = 0.0;
    TimeSinceLastCutS = 0.0;
    OccludedAccumS = 0.0;
    DriftElapsedS = 0.0;
    bPendingFocusCut = false;
    bHasAim = false; // Snap gimbal immediately on cut frame (zero 1-frame interpolation smear!)
}

FTourTvDirectorOutput FTourTvDirector::Update(const FTourTvDirectorInput& In)
{
    FTourTvDirectorOutput Out;
    if (Rigs.IsEmpty())
    {
        LastOutput = Out;
        return Out;
    }

    const double Dt = (FMath::IsFinite(In.Dt) && In.Dt > 0.0) ? FMath::Min(In.Dt, 0.1) : (1.0 / 60.0);
    const double TrackLenM = (Survey.IsValid() && Survey->LengthCm > 100.0) ? (Survey->LengthCm * 0.01) : 5000.0;
    ClockS += Dt;
    TimeSinceLastCutS += Dt;

    // 1. Evaluate 2-car battle proximity & hysteresis blend.
    const FTourTvCarSnapshot* BattleRival = nullptr;
    UpdateBattleTracking(In, Dt, TrackLenM, BattleRival);
    const bool bBattleNearby = (BattleRival != nullptr) || (BattleBlend > 0.25);

    // 2. Evaluate cut triggers (Focus-car change, manual force cut, Layer-1/2 occlusion, range/exit/pass-by, normal score).
    bool bCutThisFrame = false;
    if (!Rigs.IsValidIndex(ActiveRigIndex) || bPendingFocusCut)
    {
        const int32 Best = SelectBestRig(In, bBattleNearby, false, INDEX_NONE, TrackLenM);
        CommitRigCut(Best, In, TrackLenM);
        bCutThisFrame = true;
    }
    else
    {
        DwellS += Dt;
        DriftElapsedS += Dt;

        FVector CurVelMps;
        const FVector CurCamPosCm = EvaluateRigPositionCm(ActiveRigIndex, DriftElapsedS, In.Focus.StationM, CurVelMps);
        const double CurDistM = FVector::Dist(CurCamPosCm, In.Focus.WorldPosCm) * 0.01;
        const FResolvedRig& CurRig = Rigs[ActiveRigIndex];

        const bool bAnalyticalBlocked = IsAnalyticalLosBlocked(ActiveRigIndex, CurCamPosCm, In.Focus, Tuning.BridgeEarlyCutLeadS);
        if (In.bCurrentRigOccluded)
        {
            OccludedAccumS += Dt;
        }
        else
        {
            OccludedAccumS = FMath::Max(0.0, OccludedAccumS - Dt * 2.5);
        }

        const bool bLayer2OcclusionCut = (OccludedAccumS >= Tuning.OcclusionTriggerS)
            && (TimeSinceLastCutS >= Tuning.EmergencyCutCooldownS);
        const bool bLayer1EmergencyCut = bAnalyticalBlocked
            && (TimeSinceLastCutS >= Tuning.EmergencyCutCooldownS);
        const bool bRangeExceeded = !FMath::IsFinite(CurDistM) || (CurDistM > CurRig.Spec.MaxRangeM);
        const bool bExitedZone = !IsStationInInterval(In.Focus.StationM, CurRig.Spec.EnterStationM, CurRig.Spec.ExitStationM, TrackLenM);

        // Detect high-speed pass-by behind FrontApproach camera (>135 deg receding past rig).
        bool bFrontPassedBy = false;
        if (CurRig.Spec.ShotType == ETourTvShotType::FrontApproach && In.Focus.SpeedMps > 12.0 && CurDistM > 14.0)
        {
            const FVector ToCarDir = (In.Focus.WorldPosCm - CurCamPosCm).GetSafeNormal2D();
            const FVector VelDir = In.Focus.WorldVelMps.GetSafeNormal2D();
            const double PassDot = FVector::DotProduct(ToCarDir, VelDir);
            // PassDot > 0.707 means car is moving directly away from a FrontApproach rig (past >135 deg).
            bFrontPassedBy = (PassDot > 0.78) && (DwellS >= Tuning.LowKerbMinDwellS);
        }

        const double ActiveMinDwell = (CurRig.Spec.ShotType == ETourTvShotType::LowKerb)
            ? Tuning.LowKerbMinDwellS
            : Tuning.MinDwellS;

        if (In.bForceCutNextRig)
        {
            const int32 NextIdx = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (NextIdx != INDEX_NONE && NextIdx != ActiveRigIndex)
            {
                CommitRigCut(NextIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if (bLayer2OcclusionCut || bLayer1EmergencyCut)
        {
            if (BlacklistUntilS.IsValidIndex(ActiveRigIndex))
            {
                BlacklistUntilS[ActiveRigIndex] = ClockS + Tuning.BlacklistCooldownS;
            }
            const int32 EscapeIdx = SelectBestRig(In, bBattleNearby, /*bEmergencyOcclusion=*/true, ActiveRigIndex, TrackLenM);
            if (EscapeIdx != INDEX_NONE && EscapeIdx != ActiveRigIndex)
            {
                CommitRigCut(EscapeIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if ((bRangeExceeded || bExitedZone) && DwellS >= Tuning.EmergencyCutCooldownS)
        {
            const int32 NextIdx = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (NextIdx != INDEX_NONE && NextIdx != ActiveRigIndex)
            {
                CommitRigCut(NextIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if (bFrontPassedBy)
        {
            const int32 NextIdx = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (NextIdx != INDEX_NONE && NextIdx != ActiveRigIndex)
            {
                CommitRigCut(NextIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if (DwellS >= ActiveMinDwell)
        {
            const double CurScore = ComputeRigScore(ActiveRigIndex, In, bBattleNearby, In.bStandingStartHold, true, TrackLenM);
            const int32 BestOther = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (BestOther != INDEX_NONE && BestOther != ActiveRigIndex)
            {
                const double BestOtherScore = ComputeRigScore(BestOther, In, bBattleNearby, In.bStandingStartHold, false, TrackLenM);
                const double MarginThreshold = (DwellS >= Tuning.MaxDwellS) ? 0.0 : 4.0;
                if (BestOtherScore > CurScore + MarginThreshold)
                {
                    CommitRigCut(BestOther, In, TrackLenM);
                    bCutThisFrame = true;
                }
            }
        }
    }

    // 3. Compose exact world pose, lead-space aim, 2-car midpoint, and smooth telephoto optical zoom.
    const FResolvedRig& ActiveRig = Rigs[ActiveRigIndex];
    FVector CamVelMps = FVector::ZeroVector;
    const FVector CamPosCm = EvaluateRigPositionCm(ActiveRigIndex, DriftElapsedS, In.Focus.StationM, CamVelMps);

    // Lead-space framing (0.18-0.35 s velocity lookahead capped at 8.0 m so car nose has breathing room;
    // smoothly pulls back during 2-car battle framing so both cars stay symmetrically centered in frame).
    const double LeadBattleScale = FMath::Lerp(1.0, 0.30, BattleBlend);
    const double FocusLeadM = FMath::Min(Tuning.MaxLeadDistM, In.Focus.SpeedMps * ActiveRig.Spec.LeadTimeSec) * LeadBattleScale;
    const FVector FocusVelDir = (In.Focus.SpeedMps > 2.0) ? In.Focus.WorldVelMps.GetSafeNormal() : In.Focus.WorldForward.GetSafeNormal();
    const FVector FocusAimCm = In.Focus.WorldPosCm + FocusVelDir * (FocusLeadM * 100.0) + FVector(0.0, 0.0, 62.0);

    FVector TargetAimCm = FocusAimCm;
    if (BattleRival && BattleBlend > 1.e-3)
    {
        const double RivalLeadM = FMath::Min(Tuning.MaxLeadDistM, BattleRival->SpeedMps * ActiveRig.Spec.LeadTimeSec * 0.85) * LeadBattleScale;
        const FVector RivalVelDir = (BattleRival->SpeedMps > 2.0) ? BattleRival->WorldVelMps.GetSafeNormal() : BattleRival->WorldForward.GetSafeNormal();
        const FVector RivalAimCm = BattleRival->WorldPosCm + RivalVelDir * (RivalLeadM * 100.0) + FVector(0.0, 0.0, 62.0);
        const FVector WeightedMidCm = FocusAimCm * Tuning.BattleFocusWeight + RivalAimCm * Tuning.BattleRivalWeight;
        TargetAimCm = FMath::Lerp(FocusAimCm, WeightedMidCm, BattleBlend);
    }

    const FVector RawAimDir = (TargetAimCm - CamPosCm).GetSafeNormal();
    if (bCutThisFrame || !bHasAim)
    {
        // Zero-smear hard cut: snap aim immediately on cut frame (never blend from previous rig!).
        SmoothedAimDir = RawAimDir.IsNearlyZero() ? FVector::ForwardVector : RawAimDir;
        bHasAim = true;
    }
    else
    {
        // Independent Pan (Yaw) & Tilt (Pitch) smooth servo damping.
        const FRotator CurRot = SmoothedAimDir.Rotation();
        const FRotator TgtRot = RawAimDir.Rotation();
        const double PanAlpha = 1.0 - FMath::Exp(-double(ActiveRig.Spec.PanDampingHz) * Dt);
        const double TiltAlpha = 1.0 - FMath::Exp(-double(ActiveRig.Spec.TiltDampingHz) * Dt);
        const double NewYaw = CurRot.Yaw + FRotator::NormalizeAxis(TgtRot.Yaw - CurRot.Yaw) * PanAlpha;
        const double NewPitch = FMath::Clamp(
            CurRot.Pitch + FRotator::NormalizeAxis(TgtRot.Pitch - CurRot.Pitch) * TiltAlpha,
            -75.0, 45.0);
        SmoothedAimDir = FRotator(NewPitch, NewYaw, 0.0).Vector().GetSafeNormal();
    }

    FRotator FinalRot = SmoothedAimDir.Rotation();
    FinalRot.Roll = 0.0; // Broadcast tripod/crane level horizon (zero Dutch tilt)

    const FRotationMatrix RotMat(FinalRot);
    const FVector CamFwd = RotMat.GetScaledAxis(EAxis::X);
    const FVector CamRight = RotMat.GetScaledAxis(EAxis::Y);
    const FVector CamUp = RotMat.GetScaledAxis(EAxis::Z);

    const double TargetFovDeg = ComputeTargetFovDeg(
        ActiveRig, CamPosCm, CamFwd, CamRight, CamUp, In.Focus, BattleRival, BattleBlend);
    if (bCutThisFrame)
    {
        ZoomFovSpring.Snap(TargetFovDeg);
    }
    else
    {
        ZoomFovSpring.Advance(TargetFovDeg, Tuning.ZoomSpringOmegaRadS, Dt);
    }

    const float FinalFov = float(FMath::Clamp(
        ZoomFovSpring.Value,
        double(Tuning.GlobalMinFovDeg),
        double(Tuning.GlobalBattleMaxFovDeg)));

    // Record screen-direction axis continuity sign for next cut evaluation.
    if (In.Focus.SpeedMps > 4.0)
    {
        const double DirSign = FVector::DotProduct(In.Focus.WorldVelMps, CamRight);
        if (FMath::Abs(DirSign) > 0.5)
        {
            LastScreenDirSign = FMath::Sign(DirSign);
        }
    }

    Out.CamWorldPosCm = CamPosCm;
    Out.CamWorldRot = FinalRot;
    Out.CamWorldVelMps = bCutThisFrame ? FVector::ZeroVector : CamVelMps;
    Out.HorizontalFovDeg = FinalFov;
    Out.bCameraCutThisFrame = bCutThisFrame;
    Out.bValid = true;
    Out.ActiveRigIndex = ActiveRigIndex;
    Out.ActiveRigId = ActiveRig.Spec.RigId;
    Out.HudZoneLabel = FString(ActiveRig.Spec.HudZoneLabel);
    Out.ActiveShotType = ActiveRig.Spec.ShotType;
    Out.DwellSeconds = DwellS;
    Out.bTwoCarBattleActive = (BattleRival != nullptr && BattleBlend > 0.10);
    Out.BattleBlend = BattleBlend;
    Out.BattleRivalCarIndex = BattleRival ? BattleRival->CarIndex : INDEX_NONE;
    Out.AimWorldPosCm = TargetAimCm;

    LastOutput = Out;
    return Out;
}

bool FTourTvDirector::ForceSelectRigById(FName RigId, const FTourTvDirectorInput& In, FTourTvDirectorOutput& Out)
{
    for (int32 I = 0; I < Rigs.Num(); ++I)
    {
        if (Rigs[I].Spec.RigId == RigId)
        {
            const double TrackLenM = (Survey.IsValid() && Survey->LengthCm > 100.0) ? (Survey->LengthCm * 0.01) : 5000.0;
            CommitRigCut(I, In, TrackLenM);

            // Compose pose directly on the requested rig without letting Update() override it.
            FTourTvDirectorInput HoldIn = In;
            HoldIn.bForceCutNextRig = false;
            HoldIn.bCurrentRigOccluded = false;
            HoldIn.Dt = 1.0 / 60.0;

            const FResolvedRig& ActiveRig = Rigs[ActiveRigIndex];
            FVector CamVelMps = FVector::ZeroVector;
            const FVector CamPosCm = EvaluateRigPositionCm(ActiveRigIndex, 0.0, HoldIn.Focus.StationM, CamVelMps);

            const FTourTvCarSnapshot* BattleRival = nullptr;
            UpdateBattleTracking(HoldIn, 0.5, TrackLenM, BattleRival);

            const double FocusLeadM = FMath::Min(Tuning.MaxLeadDistM, HoldIn.Focus.SpeedMps * ActiveRig.Spec.LeadTimeSec);
            const FVector FocusVelDir = (HoldIn.Focus.SpeedMps > 2.0) ? HoldIn.Focus.WorldVelMps.GetSafeNormal() : HoldIn.Focus.WorldForward.GetSafeNormal();
            const FVector FocusAimCm = HoldIn.Focus.WorldPosCm + FocusVelDir * (FocusLeadM * 100.0) + FVector(0.0, 0.0, 62.0);
            FVector TargetAimCm = FocusAimCm;
            if (BattleRival && BattleBlend > 1.e-3)
            {
                const FVector RivalAimCm = BattleRival->WorldPosCm + FVector(0.0, 0.0, 62.0);
                TargetAimCm = FMath::Lerp(FocusAimCm, FocusAimCm * Tuning.BattleFocusWeight + RivalAimCm * Tuning.BattleRivalWeight, BattleBlend);
            }

            SmoothedAimDir = (TargetAimCm - CamPosCm).GetSafeNormal();
            bHasAim = true;
            FRotator FinalRot = SmoothedAimDir.Rotation();
            FinalRot.Roll = 0.0;
            const FRotationMatrix RotMat(FinalRot);
            const double TargetFov = ComputeTargetFovDeg(
                ActiveRig, CamPosCm,
                RotMat.GetScaledAxis(EAxis::X), RotMat.GetScaledAxis(EAxis::Y), RotMat.GetScaledAxis(EAxis::Z),
                HoldIn.Focus, BattleRival, BattleBlend);
            ZoomFovSpring.Snap(TargetFov);

            Out = {};
            Out.CamWorldPosCm = CamPosCm;
            Out.CamWorldRot = FinalRot;
            Out.CamWorldVelMps = FVector::ZeroVector;
            Out.HorizontalFovDeg = float(TargetFov);
            Out.bCameraCutThisFrame = true;
            Out.bValid = true;
            Out.ActiveRigIndex = ActiveRigIndex;
            Out.ActiveRigId = ActiveRig.Spec.RigId;
            Out.HudZoneLabel = FString(ActiveRig.Spec.HudZoneLabel);
            Out.ActiveShotType = ActiveRig.Spec.ShotType;
            Out.DwellSeconds = 0.0;
            Out.bTwoCarBattleActive = (BattleRival != nullptr && BattleBlend > 0.10);
            Out.BattleBlend = BattleBlend;
            Out.BattleRivalCarIndex = BattleRival ? BattleRival->CarIndex : INDEX_NONE;
            Out.AimWorldPosCm = TargetAimCm;
            LastOutput = Out;
            return true;
        }
    }
    return false;
}

TArray<FTourTvCameraRig> FTourTvDirector::GenerateBackupSafeRigs(const TourCircuit::FTourCircuitSurvey& InSurvey)
{
    TArray<FTourTvCameraRig> Backups;
    const double LenM = InSurvey.LengthCm * 0.01;
    if (LenM < 300.0 || InSurvey.NumSamples() < 16) return Backups;

    const int32 NumBackups = FMath::Clamp(FMath::RoundToInt(LenM / 1200.0), 4, 6);
    Backups.Reserve(NumBackups);
    const double StepM = LenM / double(NumBackups);

    static const TCHAR* BackupLabels[6] = {
        TEXT("SECTOR 1 CRANE"),
        TEXT("SECTOR 1 HIGH"),
        TEXT("SECTOR 2 CRANE"),
        TEXT("SECTOR 2 HIGH"),
        TEXT("SECTOR 3 CRANE"),
        TEXT("SECTOR 3 HIGH")
    };

    for (int32 K = 0; K < NumBackups; ++K)
    {
        double CenterM = TourTvDirectorInternal::WrapStationM((double(K) + 0.5) * StepM, LenM);
        // Keep elevated backup rigs out of Suzuka's crossover underpass zone.
        if (InSurvey.Crossover.bActive
            && CenterM >= InSurvey.Crossover.UnderpassStartM - 60.0
            && CenterM <= InSurvey.Crossover.UnderpassEndM + 60.0)
        {
            CenterM = TourTvDirectorInternal::WrapStationM(InSurvey.Crossover.UnderpassEndM + 120.0, LenM);
        }

        const int32 SampleIdx = InSurvey.SampleIndex(CenterM * 100.0);
        const double SideSign = (K % 2 == 0) ? 1.0 : -1.0;
        const double WallM = InSurvey.Wall(SampleIdx, SideSign > 0.0 ? 1 : 0) * 0.01;
        const double LatM = SideSign * FMath::Clamp(WallM + 4.0, 16.0, 28.0);

        FTourTvCameraRig R;
        R.RigId = FName(*FString::Printf(TEXT("PROC_BACKUP_%02d"), K + 1));
        R.HudZoneLabel = BackupLabels[K % 6];
        R.ShotType = ETourTvShotType::ElevatedSweep;
        R.EnterStationM = TourTvDirectorInternal::WrapStationM(CenterM - 0.55 * StepM, LenM);
        R.ExitStationM = TourTvDirectorInternal::WrapStationM(CenterM + 0.55 * StepM, LenM);
        R.PeakStationM = CenterM;
        R.AnchorStationM = CenterM;
        R.LateralOffsetM = LatM;
        R.HeightAboveRoadM = 17.5;
        R.MinFovDeg = 34.0f;
        R.MaxFovDeg = 54.0f;
        R.MaxRangeM = FMath::Clamp(0.65 * StepM, 260.0, 480.0);
        R.PanDampingHz = 6.5f;
        R.TiltDampingHz = 6.0f;
        R.LeadTimeSec = 0.25;
        R.DriftVelMps = FVector(0.9, 0.0, 0.0);
        R.MaxDriftDistM = 6.0;
        R.PriorityWeight = 0.35f; // Strictly yields to curated rigs during normal clear driving; preferred on emergency occlusion!
        R.bIsBackupSafe = true;
        if (InSurvey.Crossover.bActive)
        {
            R.ExcludeStartM = InSurvey.Crossover.UnderpassStartM - 15.0;
            R.ExcludeEndM = InSurvey.Crossover.UnderpassEndM + 15.0;
        }
        Backups.Add(R);
    }
    return Backups;
}

TArray<FTourTvCameraRig> FTourTvDirector::GenerateProceduralRigs(const TourCircuit::FTourCircuitSurvey& InSurvey)
{
    TArray<FTourTvCameraRig> Out;
    const double LenM = InSurvey.LengthCm * 0.01;
    if (LenM < 200.0 || InSurvey.NumSamples() < 16) return Out;

    // Partition circuit into ~320 m broadcast beats with generous overlap for 100% circular coverage.
    const int32 BeatCount = FMath::Clamp(FMath::RoundToInt(LenM / 320.0), 6, 28);
    const double BeatLenM = LenM / double(BeatCount);
    const double OverlapM = FMath::Clamp(0.18 * BeatLenM, 30.0, 75.0);
    Out.Reserve(BeatCount + 6);

    static const TCHAR* ShotZoneLabels[5] = {
        TEXT("STRAIGHT CAM"),
        TEXT("APEX CAM"),
        TEXT("EXIT CAM"),
        TEXT("AERIAL SWEEP"),
        TEXT("KERB CAM")
    };

    for (int32 B = 0; B < BeatCount; ++B)
    {
        const double StartM = double(B) * BeatLenM;
        const double EndM = StartM + BeatLenM;
        const double MidM = StartM + 0.5 * BeatLenM;

        // Inspect survey bends overlapping this beat to select authentic shot archetype & outside offset.
        bool bHasTightBend = false;
        bool bHasSBend = false;
        double DominantSign = (B % 2 == 0) ? 1.0 : -1.0;
        double BestBendStationM = MidM;
        double PrevSign = 0.0;
        double PrevBendM = -1000.0;

        for (const TourCircuit::FBendSpec& Bend : InSurvey.Bends)
        {
            const double BendMidM = 0.5 * (Bend.EntryCm + Bend.ExitCm) * 0.01;
            if (BendMidM >= StartM - 40.0 && BendMidM <= EndM + 40.0)
            {
                const double Sign = (Bend.SignedAngleRad >= 0.0) ? 1.0 : -1.0;
                if (PrevSign != 0.0 && Sign != PrevSign && FMath::Abs(BendMidM - PrevBendM) < 180.0)
                {
                    bHasSBend = true;
                }
                if (Bend.MinRadiusM > 1.0 && Bend.MinRadiusM < 90.0)
                {
                    bHasTightBend = true;
                    DominantSign = Sign;
                    BestBendStationM = BendMidM;
                }
                PrevSign = Sign;
                PrevBendM = BendMidM;
            }
        }

        ETourTvShotType Type = ETourTvShotType::FrontApproach;
        double AnchorM = EndM - 30.0;
        double HeightM = 5.5;
        float MinFov = 25.0f;
        float MaxFov = 46.0f;
        bool bBackup = false;

        if (bHasSBend)
        {
            Type = ETourTvShotType::ElevatedSweep;
            AnchorM = MidM;
            HeightM = 16.0;
            MinFov = 36.0f;
            MaxFov = 52.0f;
            bBackup = true;
        }
        else if (bHasTightBend)
        {
            Type = ETourTvShotType::ApexPan;
            AnchorM = BestBendStationM;
            HeightM = 4.5;
            MinFov = 30.0f;
            MaxFov = 46.0f;
        }
        else if (B % 3 == 0)
        {
            Type = ETourTvShotType::FrontApproach;
            AnchorM = EndM - 30.0;
            HeightM = 5.5;
            MinFov = 24.0f;
            MaxFov = 44.0f;
        }
        else if (B % 3 == 1)
        {
            Type = ETourTvShotType::RearReceding;
            AnchorM = StartM + 55.0;
            HeightM = 3.2;
            MinFov = 26.0f;
            MaxFov = 54.0f;
        }
        else
        {
            Type = ETourTvShotType::ElevatedSweep;
            AnchorM = MidM;
            HeightM = 15.0;
            MinFov = 36.0f;
            MaxFov = 52.0f;
            bBackup = true;
        }

        AnchorM = TourTvDirectorInternal::WrapStationM(AnchorM, LenM);
        const int32 SampleIdx = InSurvey.SampleIndex(AnchorM * 100.0);
        const double HalfW = InSurvey.Width(SampleIdx) * 0.01;
        const double OutSide = -DominantSign; // Outside of turn for ApexPan; alternates on straights
        const double WallM = InSurvey.Wall(SampleIdx, OutSide > 0.0 ? 1 : 0) * 0.01;
        const double SafeLatMag = FMath::Max(HalfW + 5.0, WallM - 1.5);
        double LatM = OutSide * FMath::Clamp(SafeLatMag, 12.5, 26.0);

        // Guard Suzuka-style 3D crossover underpass automatically.
        if (InSurvey.Crossover.bActive
            && AnchorM >= InSurvey.Crossover.UnderpassStartM - 30.0
            && AnchorM <= InSurvey.Crossover.UnderpassEndM + 30.0)
        {
            Type = ETourTvShotType::FrontApproach;
            AnchorM = TourTvDirectorInternal::WrapStationM(InSurvey.Crossover.UnderpassEndM + 35.0, LenM);
            HeightM = 2.8;
            LatM = FMath::Clamp(HalfW + 4.5, 11.0, 14.0);
            bBackup = false;
        }

        FTourTvCameraRig R;
        R.RigId = FName(*FString::Printf(TEXT("PROC_BEAT_%02d"), B + 1));
        R.HudZoneLabel = ShotZoneLabels[int32(Type)];
        R.ShotType = Type;
        R.EnterStationM = TourTvDirectorInternal::WrapStationM(StartM - OverlapM, LenM);
        R.ExitStationM = TourTvDirectorInternal::WrapStationM(EndM + OverlapM, LenM);
        R.PeakStationM = TourTvDirectorInternal::WrapStationM(MidM, LenM);
        R.AnchorStationM = AnchorM;
        R.LateralOffsetM = LatM;
        R.HeightAboveRoadM = HeightM;
        R.MinFovDeg = MinFov;
        R.MaxFovDeg = MaxFov;
        R.MaxRangeM = FMath::Max(260.0, BeatLenM + OverlapM + 95.0);
        R.PanDampingHz = (Type == ETourTvShotType::ElevatedSweep) ? 6.5f : 8.5f;
        R.TiltDampingHz = (Type == ETourTvShotType::ElevatedSweep) ? 6.0f : 7.5f;
        R.LeadTimeSec = 0.22;
        R.DriftVelMps = (Type == ETourTvShotType::ElevatedSweep) ? FVector(1.0, 0.0, 0.0) : FVector::ZeroVector;
        R.MaxDriftDistM = 6.0;
        R.PriorityWeight = 1.0f;
        R.bIsBackupSafe = bBackup;
        Out.Add(R);
    }

    // Ensure at least 4 high-visibility backup safe rigs exist.
    int32 BackupCount = 0;
    for (const FTourTvCameraRig& R : Out)
    {
        if (R.bIsBackupSafe) ++BackupCount;
    }
    if (BackupCount < 4)
    {
        Out.Append(GenerateBackupSafeRigs(InSurvey));
    }
    return Out;
}
