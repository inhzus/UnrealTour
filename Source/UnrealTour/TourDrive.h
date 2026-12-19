#pragma once
#include "CoreMinimal.h"

namespace TourDrive
{
    // SI units internally. Signed longitudinal demand, lateral slip in radians.
    inline FVector2D ContactForce(double Normal, double Demand, double Slip, bool Asphalt)
    {
        if (Normal <= 1.) return FVector2D::ZeroVector;
        const double Grip = (Asphalt ? 1.34 : .61) * Normal *
            FMath::Clamp(1.0 - .09 * (Normal / 3200.0 - 1.), .73, 1.1);
        // Cubic brush approximation and a shared grip budget for braking and turning.
        const double S = FMath::Clamp(8.0 * Slip, -1., 1.);
        const double Corner = -Grip * (1.-FMath::Pow(1.-FMath::Abs(S),3.)) * FMath::Sign(S);
        const FVector2D Request(Demand, Corner);
        return Request.GetSafeNormal() * FMath::Min(Request.Size(), Grip);
    }

    struct FLap
    {
        double Elapsed=0, Best=0, Last=0, Travel=0, Previous=0;
        int32 Count=0;
        bool bValid=true;
        void Advance(double Dt, double Angle, bool bOnTrack)
        {
            const double Step=FMath::FindDeltaAngleRadians(Previous, Angle);
            Previous=Angle;
            Travel+=Step;
            Elapsed+=Dt;
            bValid &= bOnTrack;
            if (Travel >= 2.*UE_DOUBLE_PI)
            {
                if (bValid)
                {
                    Last=Elapsed;
                    if (Best==0 || Last<Best) Best=Last;
                    ++Count;
                }
                Travel-=2.*UE_DOUBLE_PI;
                Elapsed=0;
                bValid=true;
            }
        }
    };
}
