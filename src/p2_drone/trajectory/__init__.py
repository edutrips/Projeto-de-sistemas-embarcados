"""Planejamento matemático determinístico; nenhuma interface com equipamento."""

from p2_drone.trajectory.generator import (
    Acceleration3D,
    SegmentKind,
    TrajectoryPlan,
    TrajectorySample,
    TrajectorySegment,
    generate_square_trajectory,
)

__all__ = [
    "Acceleration3D",
    "SegmentKind",
    "TrajectoryPlan",
    "TrajectorySample",
    "TrajectorySegment",
    "generate_square_trajectory",
]
