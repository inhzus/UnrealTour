#pragma once
#include "CoreMinimal.h"
#include "Algo/BinarySearch.h"
#include "Track/TourCircuitSurvey.h"

namespace TourDrive
{
    struct FProjection
    {
        double Along = 0;
        double Distance = TNumericLimits<double>::Max();
        FVector2D Tangent = FVector2D(1,0);
        FVector2D Point = FVector2D::ZeroVector;
        int32 Edge = 0;
    };

    // The mesh, centerline distance, lap timer and circuit map share one route.
    struct FRoute
    {
        // Named 3D Figure-8 crossover projection constants (SI / cm).
        static constexpr double ProjectLocalDeckDeltaZCm = 320.0;  // [Real] cm, < 0.45 * 720 cm bridge deck separation
        static constexpr double ProjectLocalMaxXyCm      = 4500.0; // [Tuned] cm (45 m), max lateral radius for local coherent accept
        static constexpr double ProjectGlobalZWeight     = 6.0;    // [Tuned] dimensionless, 7.2 m Z delta -> 43.2 m XY equiv penalty
        static constexpr int32  ProjectLocalRadius       = 24;     // [Tuned] edges, +/-48 m @ 2 m spacing (covers 250 km/h lookahead)

        TArray<FVector2D> Points;
        TArray<double> Stations;
        TArray<double> ElevationsCm;
        TArray<double> Grades;
        TArray<double> CambersRad;
        TArray<double> VerticalCurvInvM;
        FBox2D Bounds = FBox2D(ForceInit);
        double Length = 0;
        double HalfWidth = 0;
        double MinZCm = 0;
        double MaxZCm = 0;
        double OutOfWorldDropMarginCm = 300.0;
        TSharedPtr<const TourCircuit::FTourCircuitSurvey> Survey;

        void Init(const TArray<FVector>& Samples, double Width)
        {
            HalfWidth = Width;
            Survey.Reset();
            Points.Reset();
            Stations.Reset();
            ElevationsCm.Reset();
            Grades.Reset();
            CambersRad.Reset();
            VerticalCurvInvM.Reset();
            Length = 0;
            MinZCm = 0;
            MaxZCm = 0;
            OutOfWorldDropMarginCm = 300.0;
            Bounds = FBox2D(ForceInit);
            for (const auto& Sample : Samples)
            {
                const FVector2D P(Sample.X, Sample.Y);
                if (!Points.IsEmpty() && Points.Last().Equals(P,.001)) continue;
                Points.Add(P);
                ElevationsCm.Add(Sample.Z);
                Bounds += P;
            }
            if (Points.Num() > 1 && Points[0].Equals(Points.Last(),.001))
            {
                Points.Pop();
                ElevationsCm.Pop();
            }
            check(Points.Num() >= 3);
            const int32 N = Points.Num();
            MinZCm = ElevationsCm[0];
            MaxZCm = ElevationsCm[0];
            for (int32 I = 1; I < N; ++I)
            {
                MinZCm = FMath::Min(MinZCm, ElevationsCm[I]);
                MaxZCm = FMath::Max(MaxZCm, ElevationsCm[I]);
            }
            Points.Add(FVector2D(Points[0]));
            const double FirstZ = ElevationsCm[0];
            ElevationsCm.Add(FirstZ);
            Stations.Add(0.);
            for (int32 I=1; I<Points.Num(); ++I)
            {
                Length += (Points[I]-Points[I-1]).Size();
                Stations.Add(Length);
            }
            Grades.SetNumZeroed(N);
            CambersRad.SetNumZeroed(N);
            VerticalCurvInvM.SetNumZeroed(N);
            for (int32 I = 0; I < N; ++I)
            {
                const int32 Prev = (I - 1 + N) % N;
                const int32 Next = (I + 1) % N;
                const double Ds = (Points[I] - Points[Prev]).Size() + (Points[Next] - Points[I]).Size();
                Grades[I] = Ds > 1.e-3 ? (ElevationsCm[Next] - ElevationsCm[Prev]) / Ds : 0.;
            }
            const int32 CurvSpan = FMath::Clamp(N / 700, 1, 4);
            const double AvgSpacingM = (Length / double(N)) * 0.01;
            const double CurvDenomM = 2.0 * CurvSpan * AvgSpacingM;
            if (CurvDenomM > 1.e-3)
            {
                for (int32 I = 0; I < N; ++I)
                {
                    const double T0 = FMath::Atan(Grades[(I - CurvSpan + N) % N]);
                    const double T1 = FMath::Atan(Grades[(I + CurvSpan) % N]);
                    VerticalCurvInvM[I] = (T1 - T0) / CurvDenomM;
                }
            }
        }

        void InitFromSurvey(const TSharedRef<const TourCircuit::FTourCircuitSurvey>& InSurvey)
        {
            Init(InSurvey->Line, InSurvey->NominalHalfWidthCm);
            Survey = InSurvey;
            MinZCm = InSurvey->MinZCm;
            MaxZCm = InSurvey->MaxZCm;
            OutOfWorldDropMarginCm = InSurvey->OutOfWorldDropMarginCm;
            const int32 N = Points.Num() - 1;
            if (InSurvey->CamberRad.Num() == N) CambersRad = InSurvey->CamberRad;
            if (InSurvey->Grade.Num() == N) Grades = InSurvey->Grade;
            if (InSurvey->VerticalCurvInvM.Num() == N) VerticalCurvInvM = InSurvey->VerticalCurvInvM;
        }

        bool HasNonZeroElevation() const { return (MaxZCm - MinZCm) > 1.0; }
        double FallOutFloorZCm() const { return MinZCm - OutOfWorldDropMarginCm; }
        double HalfWidthAtEdge(int32 Edge) const { return Survey.IsValid() ? Survey->Width(Edge) : HalfWidth; }
        double WallAtEdge(int32 Edge, int32 Side) const { return Survey.IsValid() ? Survey->Wall(Edge, Side) : (HalfWidth + 750.0); }
        double KerbAt(double StationCm, double SignedOffsetCm, double EdgeHalfWidthCm) const
        {
            return Survey.IsValid() ? Survey->KerbRumbleAt(StationCm, SignedOffsetCm, EdgeHalfWidthCm) : 0.0;
        }

        int32 SampleIndex(double Along) const
        {
            const int32 N = Points.Num() - 1;
            if (N <= 0 || Length <= 1.e-6) return 0;
            const double D = FMath::Fmod(FMath::Fmod(Along, Length) + Length, Length);
            return FMath::Clamp(Algo::UpperBound(Stations, D) - 1, 0, N - 1);
        }

        FVector2D At(double Along) const
        {
            const double D = FMath::Fmod(FMath::Fmod(Along,Length)+Length,Length);
            const int32 I = FMath::Clamp(Algo::UpperBound(Stations,D)-1,0,Stations.Num()-2);
            return FMath::Lerp(Points[I],Points[I+1],(D-Stations[I])/(Stations[I+1]-Stations[I]));
        }

        double ElevationAt(double Along) const
        {
            if (ElevationsCm.Num() < 2 || Length <= 1.e-6) return 0.0;
            const double D = FMath::Fmod(FMath::Fmod(Along, Length) + Length, Length);
            const int32 I = FMath::Clamp(Algo::UpperBound(Stations, D) - 1, 0, Stations.Num() - 2);
            return FMath::Lerp(ElevationsCm[I], ElevationsCm[I + 1], (D - Stations[I]) / FMath::Max(1.e-6, Stations[I + 1] - Stations[I]));
        }

        double GradeAt(double Along) const
        {
            const int32 N = Grades.Num();
            if (N < 1 || Length <= 1.e-6) return 0.0;
            const double D = FMath::Fmod(FMath::Fmod(Along, Length) + Length, Length);
            const int32 I = FMath::Clamp(Algo::UpperBound(Stations, D) - 1, 0, N - 1);
            const double Span = FMath::Max(1.e-6, Stations[I + 1] - Stations[I]);
            return FMath::Lerp(Grades[I], Grades[(I + 1) % N], FMath::Clamp((D - Stations[I]) / Span, 0.0, 1.0));
        }

        double CamberAt(double Along) const
        {
            const int32 N = CambersRad.Num();
            if (N < 1 || Length <= 1.e-6) return 0.0;
            const double D = FMath::Fmod(FMath::Fmod(Along, Length) + Length, Length);
            const int32 I = FMath::Clamp(Algo::UpperBound(Stations, D) - 1, 0, N - 1);
            const double Span = FMath::Max(1.e-6, Stations[I + 1] - Stations[I]);
            return FMath::Lerp(CambersRad[I], CambersRad[(I + 1) % N], FMath::Clamp((D - Stations[I]) / Span, 0.0, 1.0));
        }

        // Signed 2D centerline curvature in 1/m (+ = right turn, - = left turn, matching TourCircuitSurvey).
        double SignedCurvatureAtEdge(int32 Edge) const
        {
            const int32 N = Points.Num() - 1;
            if (N < 4 || Length <= 1.e-3) return 0.0;
            const int32 Span = FMath::Clamp(N / 300, 1, 4);
            const int32 E0 = ((Edge - Span) % N + N) % N;
            const int32 E1 = ((Edge + Span) % N + N) % N;
            const FVector2D T0 = (Points[E0 + 1] - Points[E0]).GetSafeNormal();
            const FVector2D T1 = (Points[E1 + 1] - Points[E1]).GetSafeNormal();
            if (T0.IsNearlyZero() || T1.IsNearlyZero()) return 0.0;
            const double Cross = FVector2D::CrossProduct(T0, T1);
            const double Dot = FMath::Clamp(FVector2D::DotProduct(T0, T1), -1.0, 1.0);
            const double DeltaAngleRad = FMath::Atan2(Cross, Dot);
            const double AvgStepM = (Length / double(N)) * 0.01;
            const double ArcM = 2.0 * double(Span) * AvgStepM;
            return (ArcM > 1.e-3) ? (DeltaAngleRad / ArcM) : 0.0;
        }

        FProjection Project(FVector2D P, int32 Near=INDEX_NONE) const
        {
            FProjection Result;
            double Best = TNumericLimits<double>::Max();
            const int32 N = Points.Num()-1;
            // Each tire is within a few metres of the chassis projection.
            // Keep the global search for the chassis so resets can never lose the route.
            const int32 Radius = 10;
            const bool Local = Near!=INDEX_NONE && N>2*Radius+1;
            for (int32 J=0; J<(Local ? 2*Radius+1 : N); ++J)
            {
                const int32 I = Local ? (Near+N-Radius+J)%N : J;
                const FVector2D D = Points[I+1]-Points[I];
                const double T = FMath::Clamp(((P-Points[I])|D)/D.SizeSquared(),0.,1.);
                const FVector2D Closest = Points[I]+T*D;
                const double Squared = (P-Closest).SizeSquared();
                if (Squared>=Best) continue;
                Best=Squared;
                Result.Point=Closest;
                Result.Along=FMath::Lerp(Stations[I],Stations[I+1],T);
                Result.Edge=I;
            }
            Result.Tangent=(Points[Result.Edge+1]-Points[Result.Edge]).GetSafeNormal();
            Result.Distance=FMath::Sqrt(Best);
            if (Result.Along>=Length) Result.Along=0.;
            return Result;
        }

        // 3D Z-aware & station-coherent route projection safe across Figure-8 overpass/underpass crossovers.
        // Phase 1: coherent local window [Near - Radius, Near + Radius] mod N rejecting wrong-deck edges
        //          with |P.Z - RoadZ| > ProjectLocalDeckDeltaZCm when elevation is non-zero; returns immediately
        //          when horizontal distance <= ProjectLocalMaxXyCm.
        // Phase 2: global 3D fallback minimizing DistXY^2 + (ProjectGlobalZWeight * (P.Z - RoadZ))^2,
        //          followed by tight local XY refinement on the winning deck so steep slopes (e.g. Eau Rouge)
        //          keep 0.0 mm longitudinal bias while Result.Distance remains pure 2D horizontal distance.
        FProjection Project3D(const FVector& P, int32 Near = INDEX_NONE, int32 Radius = ProjectLocalRadius) const
        {
            FProjection Result;
            const int32 N = Points.Num() - 1;
            if (N <= 0) return Result;

            const FVector2D P2D(P.X, P.Y);
            const bool bCheckZ = HasNonZeroElevation() && ElevationsCm.Num() >= N + 1;

            auto TryLocalWindow = [&](int32 CenterEdge, int32 WinRadius, double MaxAcceptXySq, FProjection& OutProj) -> bool
            {
                const int32 SafeCenter = ((CenterEdge % N) + N) % N;
                const int32 EffRadius = FMath::Min(FMath::Max(1, WinRadius), N / 2);
                const int32 Span = FMath::Min(N, 2 * EffRadius + 1);
                double BestSqXY = TNumericLimits<double>::Max();
                bool bFound = false;
                for (int32 J = 0; J < Span; ++J)
                {
                    const int32 I = (SafeCenter + N - EffRadius + J) % N;
                    const FVector2D D = Points[I + 1] - Points[I];
                    const double SegSq = D.SizeSquared();
                    const double T = SegSq > 1.e-12 ? FMath::Clamp(((P2D - Points[I]) | D) / SegSq, 0., 1.) : 0.;
                    if (bCheckZ)
                    {
                        const double RoadZ = FMath::Lerp(ElevationsCm[I], ElevationsCm[I + 1], T);
                        if (FMath::Abs(P.Z - RoadZ) > ProjectLocalDeckDeltaZCm) continue;
                    }
                    const FVector2D Closest = Points[I] + T * D;
                    const double SqXY = (P2D - Closest).SizeSquared();
                    if (SqXY >= BestSqXY) continue;
                    BestSqXY = SqXY;
                    OutProj.Point = Closest;
                    OutProj.Along = FMath::Lerp(Stations[I], Stations[I + 1], T);
                    OutProj.Edge = I;
                    bFound = true;
                }
                if (!bFound || BestSqXY > MaxAcceptXySq) return false;
                OutProj.Tangent = (Points[OutProj.Edge + 1] - Points[OutProj.Edge]).GetSafeNormal();
                OutProj.Distance = FMath::Sqrt(BestSqXY);
                if (OutProj.Along >= Length) OutProj.Along = 0.;
                return true;
            };

            // Phase 1: coherent local window.
            if (Near != INDEX_NONE)
            {
                const double MaxXySq = ProjectLocalMaxXyCm * ProjectLocalMaxXyCm;
                if (TryLocalWindow(Near, Radius, MaxXySq, Result))
                {
                    return Result;
                }
            }

            // Phase 2: global 3D Z-weighted fallback.
            const double WzSq = bCheckZ ? (ProjectGlobalZWeight * ProjectGlobalZWeight) : 0.0;
            double BestScore = TNumericLimits<double>::Max();
            double BestSqXY = TNumericLimits<double>::Max();
            for (int32 I = 0; I < N; ++I)
            {
                const FVector2D D = Points[I + 1] - Points[I];
                const double SegSq = D.SizeSquared();
                const double T = SegSq > 1.e-12 ? FMath::Clamp(((P2D - Points[I]) | D) / SegSq, 0., 1.) : 0.;
                const FVector2D Closest = Points[I] + T * D;
                const double SqXY = (P2D - Closest).SizeSquared();
                const double Dz = bCheckZ ? (P.Z - FMath::Lerp(ElevationsCm[I], ElevationsCm[I + 1], T)) : 0.0;
                const double Score = SqXY + WzSq * Dz * Dz;
                if (Score >= BestScore) continue;
                BestScore = Score;
                BestSqXY = SqXY;
                Result.Point = Closest;
                Result.Along = FMath::Lerp(Stations[I], Stations[I + 1], T);
                Result.Edge = I;
            }
            Result.Tangent = (Points[Result.Edge + 1] - Points[Result.Edge]).GetSafeNormal();
            Result.Distance = FMath::Sqrt(BestSqXY);
            if (Result.Along >= Length) Result.Along = 0.;

            // Tight pure-XY refinement on the winning deck removes slope-induced longitudinal bias
            // (e.g. Eau Rouge 16.8% grade with +51 cm chassis CG) while preserving deck disambiguation.
            if (bCheckZ)
            {
                FProjection Refined;
                if (TryLocalWindow(Result.Edge, 4, TNumericLimits<double>::Max(), Refined))
                {
                    return Refined;
                }
            }
            return Result;
        }
    };

    struct FLap
    {
        // [Design/FIA] Minimum fraction of TrackLength required to credit a race lap on S/F crossing
        // (prevents reverse-oscillation / teleport credit while ensuring off-track laps ALWAYS count).
        static constexpr double MinRaceLapProgressFraction = 0.85;
        // [Real/FIA] 300.0 m (30000 cm) final-sector zone before S/F: cutting the last corner in
        // Qualifying invalidates both the outgoing lap and the next flying lap.
        static constexpr double QualifyingFinalSectorCm = 30000.0;

        double Elapsed=0, Best=0, Last=0, Previous=0, Progress=0, PreviousDt=0;
        double LastCrossOvershootS=0.;
        int32 Count=0;
        bool bValid=true;
        bool bCleanLap=true;
        bool bNextLapInvalid=false;
        bool bLastLapClean=true;

        void ResetRun(double Station=0.)
        {
            Elapsed=0;
            Previous=Station;
            PreviousDt=0;
            Progress=0;
            LastCrossOvershootS=0.;
            bValid=Station==0.;
            bCleanLap=bValid;
            bNextLapInvalid=false;
            bLastLapClean=true;
        }

        // Initialise a car placed on a staggered standing-start grid slot.
        // Slots behind the start/finish stripe wrap to near Length and begin
        // with negative Progress so crossing the stripe at launch does not
        // prematurely credit Lap 1.
        void ResetGridSlot(double StartStationCm, double LengthCm)
        {
            Elapsed=0;
            PreviousDt=0;
            LastCrossOvershootS=0.;
            Count=0;
            Last=0;
            Best=0;
            bValid=true;
            bCleanLap=true;
            bNextLapInvalid=false;
            bLastLapClean=true;
            if (LengthCm<=0.)
            {
                Previous=0;
                Progress=0;
                return;
            }
            const double Wrapped=FMath::Fmod(FMath::Fmod(StartStationCm,LengthCm)+LengthCm,LengthCm);
            Previous=Wrapped;
            Progress=(Wrapped > LengthCm*.5) ? (Wrapped-LengthCm) : Wrapped;
        }

        // Signed route distance prevents credit for oscillating over the line.
        // Clock interpolation avoids rounding the finish to the next frame.
        // When bRaceCountingMode is true (Race / Spectate), crossing S/F after covering
        // >= 85% of TrackLength ALWAYS increments Count; dirty laps set bCleanLap=false
        // so they cannot claim Best (Fastest Clean Lap).
        void Advance(double Dt, double Station, double Length, bool bOnTrack, bool bRaceCountingMode = false)
        {
            const double Raw=Station-Previous;
            double Step=Raw;
            if (Step < -Length*.5) Step+=Length;
            else if (Step > Length*.5) Step-=Length;
            const bool bForwardCross=Raw < -Length*.5;
            Previous=Station;
            Elapsed+=Dt;
            Progress+=Step;
            // The pawn samples pose before physics. This displacement belongs
            // to the previous tick, including the frame after a capture hitch.
            const double MotionDt=PreviousDt>0. ? PreviousDt : Dt;
            PreviousDt=Dt;
            const bool bStepPlausible = FMath::Abs(Step)<=12000.*MotionDt+200.;

            if (bRaceCountingMode)
            {
                bCleanLap &= bOnTrack && bStepPlausible;
                bValid = bCleanLap;
                if (!bForwardCross || Step<=0.) return;
                const double Excess=Dt*FMath::Clamp(Station/Step,0.,1.);
                LastCrossOvershootS=Excess;
                if (Progress >= Length * MinRaceLapProgressFraction)
                {
                    Last=Elapsed-Excess;
                    bLastLapClean=bCleanLap;
                    if (bCleanLap)
                        Best=Best==0. ? Last : FMath::Min(Best, Last);
                    ++Count;
                    Elapsed=Excess;
                    Progress=Station;
                    bCleanLap=bOnTrack;
                    bValid=bCleanLap;
                }
                return;
            }

            // Qualifying / hotlap strict mode: 4-wheels-out invalidates current lap, and
            // cutting within the final 300 m before S/F also invalidates the next flying lap.
            bValid &= bOnTrack && bStepPlausible;
            bCleanLap = bValid;
            if (!bOnTrack && Length > 0. && Station >= (Length - QualifyingFinalSectorCm))
            {
                bNextLapInvalid = true;
            }
            if (!bForwardCross || Step<=0.) return;
            const double Excess=Dt*FMath::Clamp(Station/Step,0.,1.);
            LastCrossOvershootS=Excess;
            if (bValid && Progress>=Length-.01)
            {
                Last=Elapsed-Excess;
                Best=Best==0. ? Last : FMath::Min(Best, Last);
                bLastLapClean=true;
                ++Count;
            }
            if (!bValid || Progress>=Length-.01)
            {
                if (!bValid) bLastLapClean=false;
                Elapsed=Excess;
                Progress=Station;
                bValid=bOnTrack && !bNextLapInvalid;
                bCleanLap=bValid;
                bNextLapInvalid=false;
            }
        }
    };

    struct FTrackLimitsSample
    {
        bool bOnTrack = true;
        double MinExcessCm = 0.0;
        int32 WheelsOutsideCount = 0;
    };

    // FIA-style four-wheels-out track-limit evaluator.
    // A wheel stays in-bounds while touching the asphalt, white line, or active
    // painted kerb band. Only when all four wheels cross outside does the car
    // leave track limits (with a brief debounce for tiny grazes and immediate
    // invalidation for clear corner cuts / deep off-track excursions).
    struct FTrackLimits
    {
        static constexpr double KerbWidthCm = 103.0;
        static constexpr double TireTreadHalfCm = 16.0;
        static constexpr double ImmediateCutCm = 100.0;
        static constexpr double GraceSeconds = 0.25;
        // [Tuned] Edge-relative legal-asphalt/kerb excursion CI gate ceiling (cm):
        // replaces legacy raw 600 cm centerline cap so wide Silverstone corners (6.0-7.2 m
        // from centerline, 100% on asphalt) and FIA-legal 2-wide battles (chassis center <= ~39 cm
        // past edge, both inner tires >= 57 cm strictly on legal asphalt/kerb) pass cleanly while
        // genuine off-track excursions fail immediately alongside FIA 4-wheels-out Lap.bValid.
        static constexpr double MaxAllowedEdgeExcursionCm = 135.0; // cm (1.35 m)

        double OffTrackSeconds = 0.0;

        void Reset() { OffTrackSeconds = 0.0; }

        FTrackLimitsSample UpdateDetailed(double Dt, const double WheelExcessCm[4])
        {
            FTrackLimitsSample Sample;
            double MinExcess = WheelExcessCm[0];
            int32 OutsideCount = 0;
            for (int32 I = 0; I < 4; ++I)
            {
                MinExcess = FMath::Min(MinExcess, WheelExcessCm[I]);
                if (WheelExcessCm[I] > 0.0) ++OutsideCount;
            }
            Sample.MinExcessCm = MinExcess;
            Sample.WheelsOutsideCount = OutsideCount;
            if (MinExcess <= 0.0)
            {
                OffTrackSeconds = 0.0;
                Sample.bOnTrack = true;
                return Sample;
            }
            if (MinExcess >= ImmediateCutCm)
            {
                OffTrackSeconds = GraceSeconds;
                Sample.bOnTrack = false;
                return Sample;
            }
            OffTrackSeconds += FMath::Max(0.0, Dt);
            Sample.bOnTrack = OffTrackSeconds < GraceSeconds;
            return Sample;
        }

        // Signed outer-tire excursion beyond the legal track edge in cm
        // (<= 0 means outer tire sidewall is strictly inside the legal edge).
        static double ComputeEdgeExcursionCm(double CenterDistCm, double HalfWidthCm,
            double OuterTireHalfSpanCm, double ActiveKerbWidthCm = 0.0)
        {
            const double LegalEdgeCm = FMath::Max(0.0, HalfWidthCm) + FMath::Max(0.0, ActiveKerbWidthCm);
            return (FMath::Max(0.0, CenterDistCm) + FMath::Max(0.0, OuterTireHalfSpanCm)) - LegalEdgeCm;
        }

        // Edge-relative off-track CI gate: requires FIA valid lap AND max excursion within ceiling.
        static bool PassesEdgeRelativeGate(bool bLapValid, double MaxEdgeExcursionCm,
            double MaxAllowedExcursionCm = MaxAllowedEdgeExcursionCm)
        {
            return bLapValid && FMath::IsFinite(MaxEdgeExcursionCm) && MaxEdgeExcursionCm <= MaxAllowedExcursionCm;
        }

        // Each wheel supplies its excess distance past its legal track edge in cm
        // (<= 0 means inside track limits on asphalt or legal kerb).
        // Returns true while within track limits, false once violated.
        bool Update(double Dt, const double WheelExcessCm[4])
        {
            return UpdateDetailed(Dt, WheelExcessCm).bOnTrack;
        }
    };
}
