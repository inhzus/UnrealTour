#pragma once
#include "../Track/TourTrack.h"
#include "Physics/TourVehicle.h"

namespace TourDrive
{
inline bool SampleWheel(const ATourTrack* Circuit,const FVector& Mount,FHitResult& Hit,float& Travel)
{
    constexpr float Ride=50.f, Limit=12.f;
    Travel=-Limit;
    if (!IsValid(Circuit) || !Circuit->TraceGround(Hit,Mount,Ride+Limit)) return false;
    Travel=FMath::Clamp(Ride-Hit.Distance,-Limit,Limit);
    return true;
}

// One force application per wheel and game tick. Integrate equal time slices
// on a constant-velocity path near the edge. Missing slices contribute zero.
// Keep the moment arm on the current chassis, never at a future world position.
struct FWheelStep
{
    FVector Force=FVector::ZeroVector;
    double Fraction=0., Height=0.;
    double TravelM=0., VcompMps=0., SpringN=0., DamperN=0., BumpStopN=0.;
    int32 Count=1;

    template<typename Tire>
    void Integrate(const ATourTrack* Circuit,FVector Mount,FVector Delta,double Static,double VerticalSpeed,Tire&& Evaluate,
                   double MassScale=1.,bool bUltra=false)
    {
        // 10 cm resolves the 103 cm kerb even at 350 km/h and 30 Hz (33 rays).
        // A fast landing can also traverse a large part of the 12 cm droop
        // range in one tick. Resolve that axis in eighths of the range.
        const double Steps=FMath::Max(Delta.Size2D()/10.,FMath::Abs(Delta.Z)/1.5);
        Count=FMath::Clamp(FMath::CeilToInt32(Steps),1,40);
        const double Weight=1./Count;
        double TravelSum=0., VcompSum=0., SpringSum=0., DamperSum=0., BumpSum=0.;
        for (int32 J=0; J<Count; ++J)
        {
            const FVector At=Count==1 ? Mount : Mount+Delta*((J+.5)*Weight);
            FHitResult Hit;
            float Travel;
            if (!SampleWheel(Circuit,At,Hit,Travel)) continue;
            double Spring, Damper, Bump=0., Load;
            if (bUltra)
            {
                const auto Corner=TourVehicle::CornerLoad(Static,Travel*.01,-VerticalSpeed,MassScale);
                Spring=Corner.Spring; Damper=Corner.Damper; Bump=Corner.BumpStop; Load=Corner.Load;
            }
            else
            {
                Spring=Static+Travel*510.*MassScale;
                Damper=-VerticalSpeed*4400.*MassScale;
                Load=FMath::Clamp(Spring+Damper,0.,14000.*MassScale);
            }
            const FVector2D Grip=Evaluate(Hit.ImpactPoint,Travel,Load);
            Fraction+=Weight;
            Height+=Weight*Hit.ImpactPoint.Z;
            TravelSum+=Weight*Travel*.01;
            VcompSum+=Weight*(-VerticalSpeed);
            SpringSum+=Weight*Spring;
            DamperSum+=Weight*Damper;
            BumpSum+=Weight*Bump;
            Force+=FVector(Grip,Load)*Weight;
        }
        if (Fraction>0)
        {
            Height/=Fraction;
            TravelM=TravelSum/Fraction;
            VcompMps=VcompSum/Fraction;
            SpringN=SpringSum/Fraction;
            DamperN=DamperSum/Fraction;
            BumpStopN=BumpSum/Fraction;
        }
        else TravelM=-TourVehicle::TravelLimit;
    }
};
}
