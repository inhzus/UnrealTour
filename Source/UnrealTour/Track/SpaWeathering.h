#pragma once

#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

namespace TourCircuit
{
// Spa P1.1: Build a single batched, zero-collision surface weathering & FIA runoff decal mesh
// (published to LandscapeMesh Section 2 with /Game/Track/Spa/Materials/M_SpaWeathering):
//   - Type 0: Asymmetric heavy-braking lockup skidmarks at Spa's primary braking zones
//             (La Source T1, Les Combes end of Kemmel, Bruxelles/Rivage, Fagnes, Campus, Bus Stop)
//   - Type 1: Apex kerb diagonal black rubber tyre-scuff marks across all 19 Spa corners
//   - Type 2: Gravel-trap exit dust & pebble drag trails spilling onto tarmac edges
//   - Type 3: F1 & Historic Endurance Pit-Lane box oil & carbon brake-dust staining
//   - Type 4: Authentic FIA Spa Belgian red-yellow & slate-white painted runoff stripes
UNREALTOUR_API void BuildSpaWeathering(const FTourCircuitSurvey& Survey, FBatch& OutWeathering);
}
