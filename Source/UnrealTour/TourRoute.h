#pragma once
#include "CoreMinimal.h"
#include "Algo/BinarySearch.h"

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
        TArray<FVector2D> Points;
        TArray<double> Stations;
        FBox2D Bounds = FBox2D(ForceInit);
        double Length = 0;
        double HalfWidth = 0;

        void Init(const TArray<FVector>& Samples, double Width)
        {
            HalfWidth = Width;
            Points.Reset();
            Stations.Reset();
            Length = 0;
            Bounds = FBox2D(ForceInit);
            for (const auto& Sample : Samples)
            {
                const FVector2D P(Sample.X, Sample.Y);
                if (!Points.IsEmpty() && Points.Last().Equals(P,.001)) continue;
                Points.Add(P);
                Bounds += P;
            }
            if (Points.Num() > 1 && Points[0].Equals(Points.Last(),.001)) Points.Pop();
            check(Points.Num() >= 3);
            Points.Add(FVector2D(Points[0]));
            Stations.Add(0.);
            for (int32 I=1; I<Points.Num(); ++I)
            {
                Length += (Points[I]-Points[I-1]).Size();
                Stations.Add(Length);
            }
        }

        FVector2D At(double Along) const
        {
            const double D = FMath::Fmod(FMath::Fmod(Along,Length)+Length,Length);
            const int32 I = FMath::Clamp(Algo::UpperBound(Stations,D)-1,0,Stations.Num()-2);
            return FMath::Lerp(Points[I],Points[I+1],(D-Stations[I])/(Stations[I+1]-Stations[I]));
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
    };

    struct FLap
    {
        double Elapsed=0, Best=0, Last=0, Previous=0, Progress=0, PreviousDt=0;
        int32 Count=0;
        bool bValid=true;

        void ResetRun(double Station=0.)
        {
            Elapsed=0;
            Previous=Station;
            PreviousDt=0;
            Progress=0;
            bValid=Station==0.;
        }

        // Initialise a car placed on a staggered standing-start grid slot.
        // Slots behind the start/finish stripe wrap to near Length and begin
        // with negative Progress so crossing the stripe at launch does not
        // prematurely credit Lap 1.
        void ResetGridSlot(double StartStationCm, double LengthCm)
        {
            Elapsed=0;
            PreviousDt=0;
            Count=0;
            Last=0;
            Best=0;
            bValid=true;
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
        void Advance(double Dt, double Station, double Length, bool bOnTrack)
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
            bValid &= bOnTrack && FMath::Abs(Step)<=12000.*MotionDt+200.;
            if (!bForwardCross || Step<=0.) return;
            const double Excess=Dt*FMath::Clamp(Station/Step,0.,1.);
            if (bValid && Progress>=Length-.01)
            {
                Last=Elapsed-Excess;
                Best=Best==0. ? Last : FMath::Min(Best, Last);
                ++Count;
            }
            if (!bValid || Progress>=Length-.01)
            {
                Elapsed=Excess;
                Progress=Station;
                bValid=bOnTrack;
            }
        }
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

        double OffTrackSeconds = 0.0;

        void Reset() { OffTrackSeconds = 0.0; }

        // Each wheel supplies its excess distance past its legal track edge in cm
        // (<= 0 means inside track limits on asphalt or legal kerb).
        // Returns true while within track limits, false once violated.
        bool Update(double Dt, const double WheelExcessCm[4])
        {
            double MinExcess = WheelExcessCm[0];
            for (int32 I = 1; I < 4; ++I) MinExcess = FMath::Min(MinExcess, WheelExcessCm[I]);
            if (MinExcess <= 0.0)
            {
                OffTrackSeconds = 0.0;
                return true;
            }
            if (MinExcess >= ImmediateCutCm)
            {
                OffTrackSeconds = GraceSeconds;
                return false;
            }
            OffTrackSeconds += FMath::Max(0.0, Dt);
            return OffTrackSeconds < GraceSeconds;
        }
    };
}
