"""Visualização opcional dos planos e registros, sem dependência gráfica no import."""

from p2_drone.visualization.playback import (
    PLAYBACK_SPEEDS,
    PlaybackController,
    PlaybackData,
    PlaybackSample,
    VisualizationError,
    data_from_run,
    load_csv,
)
from p2_drone.visualization.plotting import create_figure, save_figure, show_player

__all__ = [
    "PLAYBACK_SPEEDS", "PlaybackController", "PlaybackData", "PlaybackSample",
    "VisualizationError", "create_figure", "data_from_run", "load_csv",
    "save_figure", "show_player",
]
