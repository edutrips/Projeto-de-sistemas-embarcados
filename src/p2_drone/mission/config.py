"""Limites operacionais propostos, separados dos perfis geométricos existentes."""
from dataclasses import dataclass
from pathlib import Path
import yaml
from p2_drone.core.config import _UniqueSafeLoader
from p2_drone.core.types import finite_number


@dataclass(frozen=True)
class MissionConfig:
    monitoring_frequency_hz: float = 10.0
    telemetry_max_age_s: float = 0.25
    telemetry_failure_timeout_s: float = 2.0
    preflight_timeout_s: float = 5.0
    takeoff_timeout_s: float = 30.0
    transit_timeout_s: float = 30.0
    hover_timeout_s: float = 180.0
    landing_timeout_s: float = 60.0
    abort_timeout_s: float = 60.0
    global_timeout_s: float = 900.0

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            if finite_number(getattr(self, name), name) <= 0:
                raise ValueError(f"mission.{name}: deve ser positivo e finito")
        if self.telemetry_failure_timeout_s < self.telemetry_max_age_s:
            raise ValueError("timeout de perda deve ser >= idade máxima de telemetria")


def load_mission_config(path: str | Path) -> MissionConfig:
    try:
        with Path(path).open(encoding='utf-8') as stream:
            data = yaml.load(stream, Loader=_UniqueSafeLoader)
        if not isinstance(data, dict) or set(data) != set(MissionConfig.__dataclass_fields__):
            raise ValueError('campos de configuração de missão ausentes ou desconhecidos')
        return MissionConfig(**data)
    except (OSError, UnicodeError, yaml.YAMLError, ValueError) as exc:
        raise ValueError(f'{path}: {exc}') from exc
