#pragma once
#include "../Track/TourTrack.h"
#include "TourCarBody.h"
#include "Physics/TourVehicle.h"

namespace TourDrive
{
// Pure chassis-local visual wheel pose result (cm and m).
struct FVisualWheelPose
{
    FVector ChassisLocalHubCm=FVector::ZeroVector;
    double RawTravelM=0.;
    double ClampedTravelM=0.;
    bool bBumpClamped=false;
};

// Projects a world-Z wheel contact/unsprung reference height (UnsprungZCm) onto
// the chassis-local Up axis so wheel motion tracks the strut cleanly on steep 3D
// grades (e.g. Spa Raidillon +16.8% slope -> exact 0.0 mm fore-aft arch shift),
// bounded by the vehicle's visual wheel-arch bump ceiling and droop limit.
inline FVisualWheelPose ComputeVisualWheelPose(const FTourWheelLayout& Layout,int32 WheelIndex,
    const FTransform& ChassisTransform,double UnsprungZCm,double ArchBumpMaxM,
    double DroopMaxM=TourVehicle::TravelLimit)
{
    FVisualWheelPose Out;
    const FVector AxleLocalCm=Layout.Axle(WheelIndex);
    const FVector MountWorldCm=ChassisTransform.TransformPosition(AxleLocalCm);
    const FVector ChassisUp=ChassisTransform.GetUnitAxis(EAxis::Z);
    const double UpZ=FMath::Clamp(ChassisUp.Z,TourVehicle::VisualSlopeUpZMin,1.);
    // Perpendicular distance from the chassis mount to the unsprung tire contact
    // plane along chassis-local Up: equals (MountZ - UnsprungZ) on flat ground and
    // (MountZ - UnsprungZ)*cos(grade) on 3D slopes so the tire kisses the road with
    // zero world-Z fore-aft drift inside the fender arch.
    const double PerpDistCm=(MountWorldCm.Z-UnsprungZCm)*UpZ;
    const double RawTravelCm=50.-PerpDistCm;
    const double MinTravelCm=-FMath::Max(0.,DroopMaxM)*100.;
    const double MaxTravelCm=FMath::Max(0.,ArchBumpMaxM)*100.;
    const double ClampedTravelCm=FMath::Clamp(RawTravelCm,MinTravelCm,MaxTravelCm);
    Out.RawTravelM=RawTravelCm*.01;
    Out.ClampedTravelM=ClampedTravelCm*.01;
    Out.bBumpClamped=RawTravelCm>MaxTravelCm+1.e-6;
    Out.ChassisLocalHubCm=AxleLocalCm+FVector(0.,0.,Layout.RadiusFor(WheelIndex)-50.+ClampedTravelCm);
    return Out;
}

// Active Chaos suspension already heaves, pitches, and rolls the chassis;
// suppress cosmetic camera BodyHeave and BodyLean when active physics runs
// so the visual shell never sinks an extra -8.2 mm into wheels or kerbs.
inline void ResolveCosmeticBodyOffset(bool bActivePhysicalSuspension,double ChaseBodyHeaveCm,
    const FRotator& ChaseBodyLean,double& OutHeaveCm,FRotator& OutLean)
{
    if (bActivePhysicalSuspension)
    {
        OutHeaveCm=0.;
        OutLean=FRotator::ZeroRotator;
    }
    else
    {
        OutHeaveCm=ChaseBodyHeaveCm;
        OutLean=ChaseBodyLean;
    }
}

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
