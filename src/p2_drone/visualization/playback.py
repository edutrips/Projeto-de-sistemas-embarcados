"""Dados imutáveis e relógio de apresentação para registros de trajetória."""

from bisect import bisect_right
from dataclasses import dataclass, field
from math import isfinite
from pathlib import Path
import csv


PLAYBACK_SPEEDS = (0.5, 1.0, 2.0, 5.0, 10.0, 20.0)
Vector = tuple[float | None, float | None, float | None]


class VisualizationError(ValueError):
    """Entrada de visualização inválida ou dependência gráfica ausente."""


def _number(value: object, name: str) -> float:
    if type(value) not in (int, float) or not isfinite(float(value)):
        raise VisualizationError(f"{name}: esperado número finito")
    return float(value)


@dataclass(frozen=True)
class PlaybackSample:
    timestamp_s: float
    segment_id: str | None
    reference_position_m: Vector
    true_position_m: Vector
    observed_position_m: Vector
    reference_velocity_mps: Vector
    true_velocity_mps: Vector
    horizontal_error_m: float | None
    vertical_error_m: float | None
    position_error_m: float | None

    def __post_init__(self) -> None:
        _number(self.timestamp_s, "timestamp_s")
        if self.timestamp_s < 0:
            raise VisualizationError("timestamp_s: não pode ser negativo")
        for name in ("reference_position_m", "true_position_m", "observed_position_m",
                     "reference_velocity_mps", "true_velocity_mps"):
            vector = getattr(self, name)
            if not isinstance(vector, tuple) or len(vector) != 3:
                raise VisualizationError(f"{name}: esperado vetor 3D ou campos indisponíveis")
            for component in vector:
                if component is not None:
                    _number(component, name)
        for name in ("horizontal_error_m", "vertical_error_m", "position_error_m"):
            value = getattr(self, name)
            if value is not None and _number(value, name) < 0:
                raise VisualizationError(f"{name}: erro não pode ser negativo")


@dataclass(frozen=True)
class PlaybackData:
    profile_id: str
    profile_type: str
    samples: tuple[PlaybackSample, ...]
    summary_metrics: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.samples:
            raise VisualizationError("o registro não contém amostras")
        prior = -1.0
        for sample in self.samples:
            if sample.timestamp_s <= prior:
                raise VisualizationError("timestamp_s deve ser estritamente crescente")
            prior = sample.timestamp_s

    @property
    def duration_s(self) -> float:
        return self.samples[-1].timestamp_s

    @property
    def timestamps(self) -> tuple[float, ...]:
        return tuple(sample.timestamp_s for sample in self.samples)


def _optional_float(row: dict[str, str | None], key: str) -> float | None:
    value = row.get(key)
    if value is None or value.strip() == "":
        return None
    try:
        return _number(float(value), key)
    except (TypeError, ValueError, OverflowError) as exc:
        if isinstance(exc, VisualizationError):
            raise
        raise VisualizationError(f"{key}: valor CSV inválido") from exc


def _vector(row: dict[str, str | None], keys: tuple[str, str, str]) -> Vector:
    return tuple(_optional_float(row, key) for key in keys)  # type: ignore[return-value]


def load_csv(path: str | Path) -> PlaybackData:
    """Lê SIM-01B e CSV nominal SIM-01A sem preencher campos ausentes com zero."""
    try:
        with Path(path).open(newline="", encoding="utf-8-sig") as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames
            if not fields or len(fields) != len(set(fields)):
                raise VisualizationError("cabeçalho CSV ausente ou com colunas duplicadas")
            if "timestamp_s" not in fields:
                raise VisualizationError("CSV precisa da coluna timestamp_s")
            samples: list[PlaybackSample] = []
            profile_ids: set[str] = set()
            profile_types: set[str] = set()
            previous = -1.0
            for row_number, row in enumerate(reader, start=2):
                if None in row:
                    raise VisualizationError(f"linha {row_number}: número de colunas incompatível")
                timestamp_text = row.get("timestamp_s")
                if timestamp_text is None or not timestamp_text.strip():
                    raise VisualizationError(f"linha {row_number}: timestamp_s ausente")
                try:
                    timestamp = _number(float(timestamp_text), f"linha {row_number} timestamp_s")
                except (TypeError, ValueError, OverflowError) as exc:
                    if isinstance(exc, VisualizationError):
                        raise
                    raise VisualizationError(f"linha {row_number}: timestamp_s inválido") from exc
                if timestamp <= previous:
                    raise VisualizationError("timestamp_s deve ser estritamente crescente")
                previous = timestamp
                profile_id = (row.get("profile_id") or "").strip()
                profile_type = (row.get("profile_type") or "").strip()
                if profile_id:
                    profile_ids.add(profile_id)
                if profile_type:
                    profile_types.add(profile_type)
                ref_keys = tuple(f"reference_{axis}_m" for axis in "xyz")
                if not any(key in fields for key in ref_keys) and all(
                    f"{axis}_m" in fields for axis in "xyz"
                ):
                    ref_keys = tuple(f"{axis}_m" for axis in "xyz")
                ref_velocity_keys = tuple(f"reference_v{axis}_mps" for axis in "xyz")
                if not any(key in fields for key in ref_velocity_keys) and all(
                    f"v{axis}_mps" in fields for axis in "xyz"
                ):
                    ref_velocity_keys = tuple(f"v{axis}_mps" for axis in "xyz")
                samples.append(PlaybackSample(
                    timestamp_s=timestamp,
                    segment_id=(row.get("segment_id") or row.get("segment_kind") or "").strip() or None,
                    reference_position_m=_vector(row, ref_keys),
                    true_position_m=_vector(row, tuple(f"true_{axis}_m" for axis in "xyz")),
                    observed_position_m=_vector(row, tuple(f"observed_{axis}_m" for axis in "xyz")),
                    reference_velocity_mps=_vector(row, ref_velocity_keys),
                    true_velocity_mps=_vector(row, tuple(f"true_v{axis}_mps" for axis in "xyz")),
                    horizontal_error_m=_optional_float(row, "horizontal_error_m"),
                    vertical_error_m=_optional_float(row, "vertical_error_m"),
                    position_error_m=_optional_float(row, "position_error_m"),
                ))
    except OSError as exc:
        raise VisualizationError(f"não foi possível ler {path}: {exc}") from exc
    except (UnicodeError, csv.Error) as exc:
        raise VisualizationError(f"CSV ilegível: {exc}") from exc
    if len(profile_ids) > 1 or len(profile_types) > 1:
        raise VisualizationError("CSV mistura identificadores ou tipos de perfil")
    return PlaybackData(
        profile_id=next(iter(profile_ids), "indisponível"),
        profile_type=next(iter(profile_types), "indisponível"),
        samples=tuple(samples),
    )


def data_from_run(run) -> PlaybackData:
    """Adapta o resultado SIM-01B para leitura sem alterar seus objetos."""
    samples = tuple(PlaybackSample(
        timestamp_s=frame.simulation_time_s,
        segment_id=frame.reference.segment_id,
        reference_position_m=tuple(getattr(frame.reference.position, axis) for axis in "xyz"),
        true_position_m=tuple(getattr(frame.true_state.position, axis) for axis in "xyz"),
        observed_position_m=tuple(getattr(frame.observed.position.value, axis) for axis in "xyz"),
        reference_velocity_mps=tuple(getattr(frame.reference.velocity, axis) for axis in "xyz"),
        true_velocity_mps=tuple(getattr(frame.true_state.velocity, axis) for axis in "xyz"),
        horizontal_error_m=frame.horizontal_error_m,
        vertical_error_m=frame.vertical_error_m,
        position_error_m=frame.position_error_m,
    ) for frame in run.samples)
    metrics = run.metrics
    summary = (
        (f"RMSE 3D {metrics.position_rmse_m:.6g} m | "
         f"máx. erro XY {metrics.maximum_horizontal_error_m:.6g} m | "
         f"máx. erro Z {metrics.maximum_vertical_error_m:.6g} m"),
        (f"máx. rapidez XY {metrics.maximum_horizontal_speed_mps:.6g} m/s | "
         f"máx. rapidez Z {metrics.maximum_vertical_speed_mps:.6g} m/s | "
         f"máx. aceleração {metrics.maximum_acceleration_mps2:.6g} m/s² | "
         f"erro final {metrics.final_position_error_m:.6g} m"),
    )
    return PlaybackData(run.profile_id, run.profile_type, samples, summary)


def _interpolate(left: Vector, right: Vector, ratio: float) -> Vector:
    return tuple(
        a + (b - a) * ratio if a is not None and b is not None else None
        for a, b in zip(left, right)
    )  # type: ignore[return-value]


@dataclass
class PlaybackController:
    """Relógio de apresentação; os dados e timestamps da simulação são imutáveis."""

    data: PlaybackData
    speed: float = 5.0
    time_s: float = 0.0
    playing: bool = False
    _timestamps: tuple[float, ...] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self._timestamps = self.data.timestamps
        self.set_speed(self.speed)
        self.seek(self.time_s)

    def set_speed(self, speed: float) -> None:
        candidate = _number(speed, "speed")
        if candidate not in PLAYBACK_SPEEDS:
            raise VisualizationError(f"speed deve ser uma destas opções: {PLAYBACK_SPEEDS}")
        self.speed = candidate

    def seek(self, time_s: float) -> None:
        candidate = _number(time_s, "time_s")
        if not 0 <= candidate <= self.data.duration_s:
            raise VisualizationError(f"time_s deve estar entre 0 e {self.data.duration_s:g}")
        self.time_s = candidate

    def play(self) -> None:
        if self.time_s < self.data.duration_s:
            self.playing = True

    def pause(self) -> None:
        self.playing = False

    def reset(self) -> None:
        self.pause()
        self.time_s = 0.0

    def advance(self, elapsed_wall_s: float) -> float:
        elapsed = _number(elapsed_wall_s, "elapsed_wall_s")
        if elapsed < 0:
            raise VisualizationError("elapsed_wall_s não pode ser negativo")
        if self.playing:
            self.time_s = min(self.data.duration_s, self.time_s + elapsed * self.speed)
            if self.time_s >= self.data.duration_s:
                self.playing = False
        return self.time_s

    def sample_at(self, time_s: float | None = None) -> PlaybackSample:
        instant = self.time_s if time_s is None else _number(time_s, "time_s")
        if not 0 <= instant <= self.data.duration_s:
            raise VisualizationError("instante fora do intervalo do registro")
        times = self._timestamps
        index = bisect_right(times, instant)
        if index == 0:
            return self.data.samples[0]
        if index >= len(times):
            return self.data.samples[-1]
        left, right = self.data.samples[index - 1], self.data.samples[index]
        ratio = (instant - left.timestamp_s) / (right.timestamp_s - left.timestamp_s)
        return PlaybackSample(
            timestamp_s=instant,
            segment_id=left.segment_id if ratio < 1 else right.segment_id,
            reference_position_m=_interpolate(left.reference_position_m, right.reference_position_m, ratio),
            true_position_m=_interpolate(left.true_position_m, right.true_position_m, ratio),
            observed_position_m=_interpolate(left.observed_position_m, right.observed_position_m, ratio),
            reference_velocity_mps=_interpolate(left.reference_velocity_mps, right.reference_velocity_mps, ratio),
            true_velocity_mps=_interpolate(left.true_velocity_mps, right.true_velocity_mps, ratio),
            horizontal_error_m=_linear_optional(left.horizontal_error_m, right.horizontal_error_m, ratio),
            vertical_error_m=_linear_optional(left.vertical_error_m, right.vertical_error_m, ratio),
            position_error_m=_linear_optional(left.position_error_m, right.position_error_m, ratio),
        )


def _linear_optional(left: float | None, right: float | None, ratio: float) -> float | None:
    if left is None or right is None:
        return None
    return left + (right - left) * ratio
