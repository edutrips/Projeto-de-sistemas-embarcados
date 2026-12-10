"""Referência nominal de posição, velocidade e aceleração por perfil quintico."""

from bisect import bisect_left
from dataclasses import dataclass
from enum import Enum
from math import hypot, isclose

from p2_drone.core.config import SquareConfig
from p2_drone.core.types import (
    Position3D,
    Timestamp,
    Velocity3D,
    finite_number,
    nonempty,
    require_type,
)


@dataclass(frozen=True)
class Acceleration3D:
    """Aceleração cartesiana em m/s² no referencial local comum."""

    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "z"):
            finite_number(getattr(self, name), f"acceleration.{name}")


class SegmentKind(Enum):
    TAKEOFF = "takeoff"
    HOVER = "hover"
    TRANSLATE = "translate"
    LAND = "land"


@dataclass(frozen=True)
class TrajectorySample:
    """Referência nominal. Timestamp é relativo à época identificada do plano."""

    timestamp: Timestamp
    segment_id: str
    kind: SegmentKind
    position: Position3D
    velocity: Velocity3D
    acceleration: Acceleration3D
    nominal_dwell: bool = False

    def __post_init__(self) -> None:
        require_type(self.timestamp, Timestamp, "timestamp")
        nonempty(self.segment_id, "segment_id")
        require_type(self.kind, SegmentKind, "kind")
        require_type(self.position, Position3D, "position")
        require_type(self.velocity, Velocity3D, "velocity")
        require_type(self.acceleration, Acceleration3D, "acceleration")
        if type(self.nominal_dwell) is not bool:
            raise ValueError("nominal_dwell: esperado booleano")
        if self.nominal_dwell != (self.kind is SegmentKind.HOVER):
            raise ValueError("somente segmento HOVER pode marcar permanência nominal")


@dataclass(frozen=True)
class TrajectorySegment:
    """Segmento com perfil 10u³−15u⁴+6u⁵ nos deslocamentos."""

    segment_id: str
    kind: SegmentKind
    start: Position3D
    end: Position3D
    duration_s: float
    vertex: str | None = None

    def __post_init__(self) -> None:
        nonempty(self.segment_id, "segment_id")
        require_type(self.kind, SegmentKind, "kind")
        require_type(self.start, Position3D, "start")
        require_type(self.end, Position3D, "end")
        finite_number(self.duration_s, "duration_s", minimum=0)
        if self.duration_s <= 0:
            raise ValueError("duration_s: deve ser positivo")
        if self.duration_s * self.duration_s == 0:
            raise ValueError("duration_s abaixo da resolução numérica para aceleração")
        if self.kind is SegmentKind.HOVER:
            if self.start != self.end:
                raise ValueError("HOVER: posições inicial/final devem ser iguais")
            if not isinstance(self.vertex, str) or self.vertex not in "ABCD":
                raise ValueError("HOVER: vértice A, B, C ou D obrigatório")
        elif self.vertex is not None:
            raise ValueError("vertex é reservado a segmentos HOVER")
        if self.kind is SegmentKind.TAKEOFF and (
            not isclose(self.start.x, self.end.x, abs_tol=1e-12)
            or not isclose(self.start.y, self.end.y, abs_tol=1e-12)
            or self.end.z <= self.start.z
        ):
            raise ValueError("TAKEOFF: deve subir verticalmente")
        if self.kind is SegmentKind.LAND and (
            not isclose(self.start.x, self.end.x, abs_tol=1e-12)
            or not isclose(self.start.y, self.end.y, abs_tol=1e-12)
            or self.end.z >= self.start.z
        ):
            raise ValueError("LAND: deve descer verticalmente")

    def evaluate(self, elapsed_s: float) -> tuple[Position3D, Velocity3D, Acceleration3D]:
        """Avalia analiticamente em [0, duração], incluindo extremidades."""
        t = finite_number(elapsed_s, "elapsed_s", minimum=0)
        if t > self.duration_s:
            raise ValueError("elapsed_s não pode ultrapassar a duração do segmento")
        if self.kind is SegmentKind.HOVER:
            zero = Velocity3D(0.0, 0.0, 0.0)
            return self.start, zero, Acceleration3D(0.0, 0.0, 0.0)

        u = t / self.duration_s
        u2, u3 = u * u, u * u * u
        u4, u5 = u3 * u, u3 * u2
        blend = 10 * u3 - 15 * u4 + 6 * u5
        blend_rate = 30 * u2 - 60 * u3 + 30 * u4
        blend_acceleration = 60 * u - 180 * u2 + 120 * u3
        delta = (self.end.x - self.start.x, self.end.y - self.start.y,
                 self.end.z - self.start.z)
        start = (self.start.x, self.start.y, self.start.z)
        position = Position3D(*(p0 + dp * blend for p0, dp in zip(start, delta)))
        velocity = Velocity3D(*(dp * blend_rate / self.duration_s for dp in delta))
        acceleration = Acceleration3D(
            *(dp * blend_acceleration / (self.duration_s * self.duration_s) for dp in delta)
        )
        return position, velocity, acceleration


@dataclass(frozen=True)
class TrajectoryPlan:
    segments: tuple[TrajectorySegment, ...]
    samples: tuple[TrajectorySample, ...]
    sample_frequency_hz: float

    def __post_init__(self) -> None:
        require_type(self.segments, tuple, "segments")
        require_type(self.samples, tuple, "samples")
        if not self.segments or not self.samples:
            raise ValueError("plano precisa de segmentos e amostras")
        finite_number(self.sample_frequency_hz, "sample_frequency_hz", minimum=0)
        if self.sample_frequency_hz <= 0:
            raise ValueError("sample_frequency_hz deve ser positivo")
        previous = -1.0
        for sample in self.samples:
            require_type(sample, TrajectorySample, "sample")
            if sample.timestamp.seconds <= previous:
                raise ValueError("timestamps devem ser estritamente crescentes")
            previous = sample.timestamp.seconds

    @property
    def duration_s(self) -> float:
        return sum(segment.duration_s for segment in self.segments)

    @property
    def horizontal_distance_m(self) -> float:
        return sum(
            hypot(segment.end.x - segment.start.x, segment.end.y - segment.start.y)
            for segment in self.segments
        )

    @property
    def nominal_hover_duration_s(self) -> float:
        return sum(s.duration_s for s in self.segments if s.kind is SegmentKind.HOVER)

    @property
    def nominal_hover_segments(self) -> int:
        return sum(s.kind is SegmentKind.HOVER for s in self.segments)

    def reference_at(self, elapsed_s: float) -> TrajectorySample:
        """Avalia a referência analítica em um instante, sem discretização prévia."""
        instant = finite_number(elapsed_s, "elapsed_s", minimum=0)
        boundaries: list[float] = []
        total = 0.0
        for segment in self.segments:
            total += segment.duration_s
            boundaries.append(total)
        if instant > total:
            raise ValueError("elapsed_s ultrapassa a duração da trajetória")
        segment_index = min(bisect_left(boundaries, instant), len(self.segments) - 1)
        segment_start = 0.0 if segment_index == 0 else boundaries[segment_index - 1]
        segment = self.segments[segment_index]
        local_time = min(max(instant - segment_start, 0.0), segment.duration_s)
        position, velocity, acceleration = segment.evaluate(local_time)
        return TrajectorySample(
            timestamp=Timestamp(instant, self.samples[0].timestamp.clock_id),
            segment_id=segment.segment_id,
            kind=segment.kind,
            position=position,
            velocity=velocity,
            acceleration=acceleration,
            nominal_dwell=segment.kind is SegmentKind.HOVER,
        )


def _build_segments(config: SquareConfig) -> tuple[TrajectorySegment, ...]:
    planning = config.planning
    origin = Position3D(0.0, 0.0, 0.0)
    vertices = dict(zip("ABCD", config.vertices))
    ordered_route = config.route
    result = [TrajectorySegment(
        "takeoff", SegmentKind.TAKEOFF, origin, vertices["A"],
        planning.takeoff_duration_s,
    )]

    for index, vertex_name in enumerate(ordered_route[:-1]):
        vertex = vertices[vertex_name]
        result.append(TrajectorySegment(
            f"hover_{vertex_name}", SegmentKind.HOVER, vertex, vertex,
            config.dwell_s, vertex=vertex_name,
        ))
        next_name = ordered_route[index + 1]
        result.append(TrajectorySegment(
            f"move_{vertex_name}{next_name}", SegmentKind.TRANSLATE,
            vertex, vertices[next_name], planning.horizontal_move_duration_s,
        ))
    result.append(TrajectorySegment(
        "land", SegmentKind.LAND, vertices["A"], origin,
        planning.landing_duration_s,
    ))
    return tuple(result)


def _sample_times(duration_s: float, frequency_hz: float,
                  boundaries: tuple[float, ...]) -> tuple[float, ...]:
    """Grade global + fronteiras; coalescer valores numericamente coincidentes."""
    period = 1.0 / frequency_hz
    count = int(duration_s * frequency_hz)
    candidates = [index * period for index in range(count + 1)]
    candidates.extend(boundaries)
    candidates.sort()
    result: list[float] = []
    for instant in candidates:
        instant = min(instant, duration_s)
        if not result or not isclose(instant, result[-1], rel_tol=1e-12, abs_tol=1e-12):
            result.append(instant)
    if not isclose(result[-1], duration_s, rel_tol=1e-12, abs_tol=1e-12):
        result.append(duration_s)
    else:
        result[-1] = duration_s
    return tuple(result)


def generate_square_trajectory(
    config: SquareConfig,
    *,
    frequency_hz: float | None = None,
    clock_id: str | None = None,
) -> TrajectoryPlan:
    """Gera referência nominal completa, independente de simulador ou backend."""
    require_type(config, SquareConfig, "config")
    frequency = config.planning.sample_frequency_hz if frequency_hz is None else frequency_hz
    frequency = finite_number(frequency, "frequency_hz", minimum=0)
    if frequency <= 0:
        raise ValueError("frequency_hz deve ser positivo")
    sample_clock = clock_id or f"trajectory:{config.profile}"
    nonempty(sample_clock, "clock_id")

    segments = _build_segments(config)
    boundaries: list[float] = []
    total = 0.0
    for segment in segments:
        next_total = total + segment.duration_s
        if next_total <= total:
            raise ValueError("duração menor que a resolução temporal representável")
        total = next_total
        boundaries.append(total)
    if total * frequency > 10_000_000:
        raise ValueError("frequência gera mais de 10.000.000 amostras; reduza --frequency")
    boundary_tuple = tuple(boundaries)
    sample_times = _sample_times(total, frequency, boundary_tuple)

    # Cria uma amostra inicial provisória para fixar o domínio temporal do plano;
    # reference_at reutiliza o mesmo avaliador analítico na amostragem e simulação.
    samples = [TrajectorySample(
        timestamp=Timestamp(0.0, sample_clock), segment_id=segments[0].segment_id,
        kind=segments[0].kind, position=segments[0].start,
        velocity=Velocity3D(0, 0, 0), acceleration=Acceleration3D(0, 0, 0),
    )]
    provisional = TrajectoryPlan(segments, tuple(samples), frequency)
    samples = [provisional.reference_at(instant) for instant in sample_times]
    return TrajectoryPlan(tuple(segments), tuple(samples), frequency)
