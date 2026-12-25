#pragma once

#include "CircuitMesh.h"

namespace TourCircuit
{
struct FVenueGroundMask;

// P1.1: Build a single batched, zero-collision surface weathering & FIA runoff decal mesh
// (published to LandscapeMesh Section 2 with M_TrackWeathering):
//   - Type 0: Asymmetric heavy-braking lockup skidmarks at Silverstone's 6 primary braking zones
//   - Type 1: Apex kerb diagonal black rubber tyre-scuff marks across all 18 corners
//   - Type 2: Gravel-trap exit dust & pebble drag trails spilling onto tarmac edges
//   - Type 3: Pit-lane box oil & carbon brake-dust staining along Hamilton Straight pit lane
//   - Type 4: Authentic FIA Silverstone anti-slip painted runoff chevrons on verified L55 runoffs
void BuildTrackWeathering(const FLayout& Course, const FVenueGroundMask& Mask, FBatch& OutWeathering);
}
