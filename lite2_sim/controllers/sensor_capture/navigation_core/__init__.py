"""Portable navigation logic shared by simulation and robot adapters."""

from navigation_core.contracts import (NavigationControlOutput, NavigationDecisionObservation,
                                       NavigationObservation, VelocityCommand)
from navigation_core.depth import DepthObservation
from navigation_core.multimodal import (MultimodalNavigationEncoder,
                                        MultimodalNavigationObservation)
from navigation_core.pure_pursuit import PurePursuitController
from navigation_core.spatial_guard import BodyEnvelope, ObservedVoxelMap, SpatialGuard
from navigation_core.race_stages import RaceStageManager
from navigation_core.grid import OccupancyGrid, wrap_angle
from navigation_core.planner import PlanResult, plan_grid
from navigation_core.execution_adapters import Ros1TwistExecutionAdapter

__all__ = [
    "NavigationObservation",
    "DepthObservation",
    "NavigationDecisionObservation",
    "MultimodalNavigationObservation",
    "MultimodalNavigationEncoder",
    "NavigationControlOutput",
    "PurePursuitController",
    "BodyEnvelope",
    "ObservedVoxelMap",
    "SpatialGuard",
    "RaceStageManager",
    "VelocityCommand",
    "OccupancyGrid",
    "PlanResult",
    "plan_grid",
    "wrap_angle",
    "Ros1TwistExecutionAdapter",
]
