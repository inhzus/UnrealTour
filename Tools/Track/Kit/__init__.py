"""TrackArchKit — Track 1.0 Procedural Beveled Architecture & FIA Trackside Kitbash Framework.

Provides reusable, industrial-precision beveled architectural primitives, Trim-Sheet UV mapping,
weighted face-area normals, and parameterized FIA motorsport modules ready for Wave 2 rollout
across Silverstone GP, Spa-Francorchamps, Suzuka GP, and Monza GP.
"""

from .ArchMeshBuilder import (
    ArchMeshBuilder,
    BEVEL_CONCRETE_CM,
    BEVEL_STEEL_CM,
    BEVEL_TRIM_CM,
    TRIM_BANDS,
    MeshValidationReport,
)
from .ArchModules import (
    CircuitArchProfile,
    MONZA_ARCH_PROFILE,
    SILVERSTONE_ARCH_PROFILE,
    SPA_ARCH_PROFILE,
    SUZUKA_ARCH_PROFILE,
    build_bridge_girder_bay,
    build_fia_safety_kit,
    build_grandstand_bay,
    build_pit_garage_bay,
    build_spectator_cluster,
)

__all__ = [
    "ArchMeshBuilder",
    "BEVEL_CONCRETE_CM",
    "BEVEL_STEEL_CM",
    "BEVEL_TRIM_CM",
    "TRIM_BANDS",
    "MeshValidationReport",
    "CircuitArchProfile",
    "SILVERSTONE_ARCH_PROFILE",
    "SPA_ARCH_PROFILE",
    "SUZUKA_ARCH_PROFILE",
    "MONZA_ARCH_PROFILE",
    "build_grandstand_bay",
    "build_spectator_cluster",
    "build_pit_garage_bay",
    "build_fia_safety_kit",
    "build_bridge_girder_bay",
]
