"""Configuração e validação explícita do modelo cinemático de simulação."""

from dataclasses import dataclass
from math import hypot
from pathlib import Path

import yaml

from p2_drone.core.types import Position3D, Velocity3D, finite_number, require_type
from p2_drone.trajectory import Acceleration3D


class SimulationConfigError(ValueError):
    """Configuração do simulador ausente ou incoerente."""


@dataclass(frozen=True)
class PerturbationConfig:
    enabled: bool
    external_acceleration_mps2: Acceleration3D
    position_noise_std_m: float
    velocity_noise_std_mps: float
    seed: int

    def __post_init__(self) -> None:
        if type(self.enabled) is not bool:
            raise ValueError("perturbations.enabled: esperado booleano")
        require_type(self.external_acceleration_mps2, Acceleration3D,
                     "external_acceleration_mps2")
        finite_number(self.position_noise_std_m, "position_noise_std_m", minimum=0)
        finite_number(self.velocity_noise_std_mps, "velocity_noise_std_mps", minimum=0)
        if type(self.seed) is not int or self.seed < 0:
            raise ValueError("perturbations.seed: esperado inteiro não negativo")


@dataclass(frozen=True)
class SimulationConfig:
    time_step_s: float
    record_frequency_hz: float
    position_gain_per_s: float
    max_horizontal_speed_mps: float
    max_vertical_speed_mps: float
    max_acceleration_mps2: float
    initial_position_m: Position3D
    initial_velocity_mps: Velocity3D
    perturbations: PerturbationConfig

    def __post_init__(self) -> None:
        for name in (
            "time_step_s", "record_frequency_hz", "position_gain_per_s",
            "max_horizontal_speed_mps", "max_vertical_speed_mps",
            "max_acceleration_mps2",
        ):
            if finite_number(getattr(self, name), name) <= 0:
                raise ValueError(f"{name}: deve ser positivo")
        require_type(self.initial_position_m, Position3D, "initial_position_m")
        require_type(self.initial_velocity_mps, Velocity3D, "initial_velocity_mps")
        require_type(self.perturbations, PerturbationConfig, "perturbations")
        if self.initial_position_m.z < 0:
            raise ValueError("initial_position_m.z não pode ficar abaixo do solo")
        if self.initial_position_m.z == 0 and self.initial_velocity_mps.z < 0:
            raise ValueError("velocidade inicial aponta abaixo do plano do solo")
        horizontal_speed = hypot(self.initial_velocity_mps.x, self.initial_velocity_mps.y)
        if horizontal_speed > self.max_horizontal_speed_mps + 1e-12:
            raise ValueError("velocidade horizontal inicial ultrapassa o limite")
        if abs(self.initial_velocity_mps.z) > self.max_vertical_speed_mps + 1e-12:
            raise ValueError("velocidade vertical inicial ultrapassa o limite")


def _mapping(value: object, expected: set[str], name: str) -> dict:
    if not isinstance(value, dict) or set(value) != expected:
        raise SimulationConfigError(
            f"{name}: campos obrigatórios: {', '.join(sorted(expected))}"
        )
    return value


def _vector(value: object, name: str, vector_type: type):
    if not isinstance(value, list) or len(value) != 3:
        raise SimulationConfigError(f"{name}: esperado vetor [x, y, z]")
    try:
        return vector_type(*value)
    except (ValueError, TypeError, OverflowError) as exc:
        raise SimulationConfigError(f"{name}: {exc}") from exc


def parse_simulation_config(data: object) -> SimulationConfig:
    try:
        root_keys = {
            "schema_version", "time_step_s", "record_frequency_hz",
            "position_gain_per_s", "max_horizontal_speed_mps",
            "max_vertical_speed_mps", "max_acceleration_mps2",
            "initial_position_m", "initial_velocity_mps", "perturbations",
        }
        root = _mapping(data, root_keys, "simulation")
        if type(root["schema_version"]) is not int or root["schema_version"] != 1:
            raise SimulationConfigError("schema_version: esperado inteiro 1")
        perturbation_keys = {
            "enabled", "external_acceleration_mps2", "position_noise_std_m",
            "velocity_noise_std_mps", "seed",
        }
        perturbations = _mapping(root["perturbations"], perturbation_keys, "perturbations")
        return SimulationConfig(
            time_step_s=root["time_step_s"],
            record_frequency_hz=root["record_frequency_hz"],
            position_gain_per_s=root["position_gain_per_s"],
            max_horizontal_speed_mps=root["max_horizontal_speed_mps"],
            max_vertical_speed_mps=root["max_vertical_speed_mps"],
            max_acceleration_mps2=root["max_acceleration_mps2"],
            initial_position_m=_vector(root["initial_position_m"], "initial_position_m", Position3D),
            initial_velocity_mps=_vector(root["initial_velocity_mps"], "initial_velocity_mps", Velocity3D),
            perturbations=PerturbationConfig(
                enabled=perturbations["enabled"],
                external_acceleration_mps2=_vector(
                    perturbations["external_acceleration_mps2"],
                    "perturbations.external_acceleration_mps2", Acceleration3D,
                ),
                position_noise_std_m=perturbations["position_noise_std_m"],
                velocity_noise_std_mps=perturbations["velocity_noise_std_mps"],
                seed=perturbations["seed"],
            ),
        )
    except (ValueError, TypeError, OverflowError) as exc:
        raise SimulationConfigError(str(exc)) from exc


def load_simulation_config(path: str | Path) -> SimulationConfig:
    try:
        with Path(path).open(encoding="utf-8") as stream:
            return parse_simulation_config(yaml.safe_load(stream))
    except (OSError, UnicodeError, yaml.YAMLError, ValueError, RecursionError) as exc:
        raise SimulationConfigError(f"{path}: {exc}") from exc
