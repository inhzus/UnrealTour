#pragma once

#include "CoreMinimal.h"
#include "TourTvDirector.h"
#include "../Track/TourTrackRegistry.h"

namespace TourTvCameraRigs
{
    // Returns the curated FIA-grade broadcast rig database for a known circuit:
    //   - Silverstone GP    : 16 curated rigs
    //   - Spa-Francorchamps : 18 curated rigs
    //   - Suzuka GP         : 16 curated rigs (including UNDERPASS PORTAL & CROSSOVER / 130R)
    //   - Monza GP          : 17 curated rigs (including 3-relay Main Straight, low canopy rigs,
    //                         Sopraelevata OVAL BRIDGE portal, and 4 forest-free infield cranes)
    // Returns an empty array for future circuits so FTourTvDirector activates GenerateProceduralRigs().
    UNREALTOUR_API TArray<FTourTvCameraRig> GetCuratedRigs(TourTrackRegistry::ETourCircuitId CircuitId);
}
