#pragma once

#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

namespace TourCircuit
{
// Monza Wave 1: Build a single batched, zero-collision surface weathering & FIA runoff decal mesh
// (published to LandscapeMesh Section 2 with /Game/Track/Monza/Materials/M_MonzaWeathering):
//   - Type 0: Asymmetric heavy-braking lockup skidmarks at Rettifilo (340+ kph -> 65 kph),
//             Roggia, Lesmo 1, Lesmo 2, Ascari, and Parabolica
//   - Type 1: Apex kerb diagonal black rubber tyre-scuff marks across all 11 Monza corners
//   - Type 2: Alpine river-gravel exit dust & pebble drag trails onto tarmac edges
//   - Type 3: Main Straight Pit-Lane box oil & carbon brake-dust staining
//   - Type 4: Monza FIA Italian green/red/white runoff chevrons & T1/T4 escape markings
UNREALTOUR_API void BuildMonzaWeathering(const FTourCircuitSurvey& Survey, FBatch& OutWeathering);
}
