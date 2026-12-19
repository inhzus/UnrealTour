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
}