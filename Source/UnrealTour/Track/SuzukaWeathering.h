#pragma once

#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

namespace TourCircuit
{
// Suzuka Wave 2: Build a single batched, zero-collision surface weathering & FIA runoff decal mesh
// (published to LandscapeMesh Section 2 with /Game/Track/Suzuka/Materials/M_SuzukaWeathering):
//   - Type 0: Asymmetric heavy-braking lockup skidmarks at Suzuka's primary braking zones
//             (T1 First Curve, T8 Degner 1, T9 Degner 2, T11 Hairpin, T13 Spoon, T16 Casio Triangle)
//   - Type 1: Apex kerb diagonal black rubber tyre-scuff marks across all 18 Suzuka corners
//   - Type 2: Gravel-trap exit dust & Japanese river-pebble drag trails onto tarmac edges
//   - Type 3: Main Straight Pit-Lane box oil & carbon brake-dust staining
//   - Type 4: Authentic Suzuka FIA crimson-white & slate-white painted runoff chevrons + pit-entry chicane
UNREALTOUR_API void BuildSuzukaWeathering(const FTourCircuitSurvey& Survey, FBatch& OutWeathering);
}
