"""Esquema estrito da Questão 1; sem interpretação de comandos ou código YAML."""

from dataclasses import dataclass
from math import isclose
from pathlib import Path

import yaml

from p2_drone.core.types import Position3D, finite_number, nonempty, require_type


class ConfigError(ValueError):
    """Arquivo ilegível ou configuração incompatível com o contrato da Questão 1."""


class _UniqueSafeLoader(yaml.SafeLoader):
    """Não aceitar chaves repetidas que ocultariam parâmetros de missão."""

    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        mapping = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if not isinstance(key, str):
                raise ConfigError("chaves YAML devem ser texto")
            if key in mapping:
                raise ConfigError(f"chave YAML duplicada: {key}")
            mapping[key] = self.construct_object(value_node, deep=deep)
        return mapping


def _mapping(value: object, keys: set[str], name: str) -> dict:
    if not isinstance(value, dict) or set(value) != keys:
        raise ConfigError(f"{name}: campos obrigatórios e únicos: {', '.join(sorted(keys))}")
    return value


@dataclass(frozen=True)
class VerificationConfig:
    status: str
    horizontal_tolerance_m: float
    altitude_tolerance_m: float
    hover_max_speed_mps: float
    touchdown_max_vertical_speed_mps: float
    minimum_log_rate_hz: float
    maximum_sample_gap_s: float

    def __post_init__(self) -> None:
        if self.status != "engineering_proposal":
            raise ValueError("verification.status: somente engineering_proposal nesta etapa")
        for name in self.__dataclass_fields__:
            if name != "status" and finite_number(getattr(self, name), name) <= 0:
                raise ValueError(f"{name}: deve ser positivo")
        if self.maximum_sample_gap_s < 1 / self.minimum_log_rate_hz:
            raise ValueError("intervalo máximo menor que o período nominal de registro")


@dataclass(frozen=True)
class PlanningConfig:
    """Parâmetros ilustrativos do perfil matemático, sem aprovação para voo."""

    sample_frequency_hz: float
    takeoff_duration_s: float
    horizontal_move_duration_s: float
    landing_duration_s: float

    def __post_init__(self) -> None:
        for name in self.__dataclass_fields__:
            if finite_number(getattr(self, name), name) <= 0:
                raise ValueError(f"planning.{name}: deve ser positivo")


@dataclass(frozen=True)
class SquareConfig:
    profile: str
    profile_type: str
    altitude_m: float
    edge_length_m: float
    vertices: tuple[Position3D, ...]  # Ordem canônica A, B, C, D.
    route: tuple[str, ...]
    dwell_s: float
    return_vertex: str
    repeat_dwell_on_return: bool
    verification: VerificationConfig
    planning: PlanningConfig

    def __post_init__(self) -> None:
        nonempty(self.profile, "profile")
        if self.profile_type not in ("official", "development"):
            raise ValueError("profile_type: esperado official ou development")
        for name in ("altitude_m", "edge_length_m", "dwell_s"):
            finite_number(getattr(self, name), name, minimum=0)
        if not isclose(self.altitude_m, 1.8, rel_tol=0, abs_tol=1e-9):
            raise ValueError("Questão 1 exige altitude nominal de 1.80 m")
        if not isclose(self.edge_length_m, 1.5, rel_tol=0, abs_tol=1e-9):
            raise ValueError("Questão 1 exige arestas de 1.50 m")
        if self.profile_type == "official" and self.dwell_s < 60:
            raise ValueError("perfil official exige pelo menos 60 s por vértice")
        if self.profile_type == "development" and not isclose(
            self.dwell_s, 5.0, rel_tol=0, abs_tol=1e-9
        ):
            raise ValueError("perfil development desta etapa exige exatamente 5 s por vértice")
        require_type(self.vertices, tuple, "vertices")
        if len(self.vertices) != 4:
            raise ValueError("vertices: esperados A, B, C e D")
        expected = ((0, 0), (self.edge_length_m, 0),
                    (self.edge_length_m, self.edge_length_m), (0, self.edge_length_m))
        for vertex, (x, y) in zip(self.vertices, expected):
            require_type(vertex, Position3D, "vertex")
            if not all(isclose(a, b, rel_tol=0, abs_tol=1e-9)
                       for a, b in zip((vertex.x, vertex.y, vertex.z), (x, y, self.altitude_m))):
                raise ValueError("vértices incompatíveis com o quadrado local A/B/C/D")
        if self.route not in (("A", "B", "C", "D", "A"), ("A", "D", "C", "B", "A")):
            raise ValueError("route: esperado A-B-C-D-A ou A-D-C-B-A")
        if self.return_vertex != "A" or self.repeat_dwell_on_return is not False:
            raise ValueError("retorno deve ser a A, sem segunda permanência obrigatória")
        require_type(self.verification, VerificationConfig, "verification")
        require_type(self.planning, PlanningConfig, "planning")
        v = self.verification
        if v.horizontal_tolerance_m >= self.edge_length_m / 2:
            raise ValueError("tolerância horizontal deve ser menor que meia aresta")
        if v.altitude_tolerance_m >= self.altitude_m:
            raise ValueError("tolerância de altitude deve ser menor que a altitude")
        if v.maximum_sample_gap_s >= self.dwell_s:
            raise ValueError("lacuna máxima deve ser menor que a permanência")


def parse_square_config(data: object) -> SquareConfig:
    """Valida forma, unidades SI e coerência; nenhuma conversão implícita."""
    try:
        fields = set(SquareConfig.__dataclass_fields__) - {"verification", "planning"}
        root = _mapping(data, fields | {"schema_version", "reference_frame", "units",
                                        "verification", "planning"}, "config")
        if type(root["schema_version"]) is not int or root["schema_version"] != 1:
            raise ConfigError("schema_version: esperado inteiro 1")
        if root["reference_frame"] != "local_z_up":
            raise ConfigError("reference_frame: esperado local_z_up")
        units = {"position": "m", "velocity": "m/s", "angle": "rad", "time": "s", "frequency": "Hz"}
        if root["units"] != units:
            raise ConfigError(f"units: esperado {units}")
        raw_vertices = _mapping(root["vertices"], {"A", "B", "C", "D"}, "vertices")
        vertices = []
        for name in "ABCD":
            point = raw_vertices[name]
            if not isinstance(point, list) or len(point) != 3:
                raise ConfigError(f"vertices.{name}: esperado [x, y, z] em metros")
            vertices.append(Position3D(*point))
        if not isinstance(root["route"], list):
            raise ConfigError("route: esperada lista de vértices")
        raw_verification = _mapping(root["verification"], set(VerificationConfig.__dataclass_fields__), "verification")
        raw_planning = _mapping(root["planning"], set(PlanningConfig.__dataclass_fields__), "planning")
        kwargs = {key: root[key] for key in fields}
        kwargs.update(vertices=tuple(vertices), route=tuple(root["route"]),
                      verification=VerificationConfig(**raw_verification),
                      planning=PlanningConfig(**raw_planning))
        return SquareConfig(**kwargs)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ConfigError(str(exc)) from exc


def load_square_config(path: str | Path) -> SquareConfig:
    try:
        with Path(path).open(encoding="utf-8") as stream:
            return parse_square_config(yaml.load(stream, Loader=_UniqueSafeLoader))
    except (OSError, UnicodeError, yaml.YAMLError, ValueError, RecursionError) as exc:
        raise ConfigError(f"{path}: {exc}") from exc
