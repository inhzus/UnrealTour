#pragma once

#include "CoreMinimal.h"
#include "CircuitLayout.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

namespace TourCircuit
{

/**
 * Tile indices inside the compact 1024x1024 BC7 FIA Tarmac Markings Atlas
 * (/Game/Track/PBR/T_PBR_FiaTarmacMarkings, 2 columns x 4 rows, 512x256 per tile).
 */
enum class EFiaTarmacMarkingTile : uint8
{
    DrsZone        = 0, // Row 0, Col 0: FIA DRS activation/detection line + "DRS" stencil
    SafetyCar      = 1, // Row 0, Col 1: FIA Safety Car line 1/2 + "SC" stencil
    PitBlendLine   = 2, // Row 1, Col 0: Continuous + dashed pit entry/exit blend line
    MonzaSlalom    = 3, // Row 1, Col 1: Monza T1 Rettifilo escape-road slalom chevrons & guide bars
    TrackLimitBand = 4, // Row 2, Col 0: Painted FIA track-limit outer band
    PitWorkingLane = 5, // Row 2, Col 1: Pit fast-lane / working-lane boundary stripes
    PitBoxStop     = 6, // Row 3, Col 0: Pit-box "T" stop marker & wheel alignment brackets
    PitSpeed80     = 7, // Row 3, Col 1: Pit-lane 80 km/h speed-limit tarmac stencil ring
};

namespace FiaMarkingMetrics
{
    inline constexpr int32  AtlasCols               = 2;
    inline constexpr int32  AtlasRows               = 4;
    inline constexpr double AtlasPadU               = 0.004; // Half-texel+ mip-safe gutter inside each 512 px tile
    inline constexpr double AtlasPadV               = 0.006; // Mip-safe gutter inside each 256 px tile
    inline constexpr double RoadZLiftCm             = 0.52;  // Clear above carriageway (0 cm) & weathering (+0.42 cm)
    inline constexpr double PitApronZLiftCm         = 0.58;  // Clear above pit lane / venue aprons
    inline constexpr double DrsTransverseLenCm      = 320.0; // Longitudinal footprint of DRS bar + stencil
    inline constexpr double SafetyCarTransverseLenCm = 300.0;
    inline constexpr double PitSpeed80LenCm         = 340.0;
    inline constexpr double PitSpeed80WidthCm       = 260.0;
    inline constexpr double PitBlendWidthCm         = 145.0;
    inline constexpr double PitBlendTileRepeatM     = 6.0;
    inline constexpr double TrackLimitBandWidthCm   = 118.0;
    inline constexpr double TrackLimitRepeatM       = 5.0;
    inline constexpr double PitWorkingLaneWidthCm   = 150.0;
    inline constexpr double PitWorkingRepeatM       = 6.0;
    inline constexpr double PitBoxStopLenCm         = 520.0; // Authentic GT3 pit-box longitudinal length
    inline constexpr double PitBoxStopWidthCm       = 275.0; // Authentic GT3 pit-box lateral width
    inline constexpr double MonzaSlalomWidthCm      = 380.0;
    inline constexpr double MonzaSlalomRepeatM      = 8.0;
} // namespace FiaMarkingMetrics

/** Pure-visual zero-collision FIA painted tarmac markings for Silverstone GP. */
UNREALTOUR_API void BuildSilverstoneFiaMarkings(
    const FLayout& Course,
    FBatch& OutMarkings);

/** Pure-visual zero-collision FIA painted tarmac markings for Circuit de Spa-Francorchamps. */
UNREALTOUR_API void BuildSpaFiaMarkings(
    const FTourCircuitSurvey& Survey,
    FBatch& OutMarkings);

/** Pure-visual zero-collision FIA painted tarmac markings for Suzuka International Racing Course. */
UNREALTOUR_API void BuildSuzukaFiaMarkings(
    const FTourCircuitSurvey& Survey,
    FBatch& OutMarkings);

/** Pure-visual zero-collision FIA painted tarmac markings for Autodromo Nazionale Monza. */
UNREALTOUR_API void BuildMonzaFiaMarkings(
    const FTourCircuitSurvey& Survey,
    FBatch& OutMarkings);

} // namespace TourCircuit
