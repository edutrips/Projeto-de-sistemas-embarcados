"""Contratos no referencial local: X/Y horizontais, Z para cima; m, m/s, rad, s."""

from dataclasses import dataclass, field
from enum import Enum
from math import isfinite
from typing import Generic, TypeVar


def finite_number(value: object, name: str, *, minimum: float | None = None) -> float:
    """Rejeita strings, booleanos, NaN e infinitos, sem coerção silenciosa."""
    if type(value) not in (int, float):
        raise ValueError(f"{name}: esperado número finito")
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name}: número fora do intervalo") from exc
    if not isfinite(number) or (minimum is not None and number < minimum):
        raise ValueError(f"{name}: valor não finito ou abaixo de {minimum}")
    return number


def require_type(value: object, expected: type, name: str) -> None:
    if not isinstance(value, expected):
        raise ValueError(f"{name}: esperado {expected.__name__}")


def nonempty(value: object, name: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name}: texto não vazio obrigatório")


@dataclass(frozen=True)
class Position3D:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "z"):
            finite_number(getattr(self, name), name)


@dataclass(frozen=True)
class Velocity3D:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "z"):
            finite_number(getattr(self, name), name)


@dataclass(frozen=True)
class Yaw:
    """Radianos; zero em +X, positivo de +X para +Y. Não normalizado."""

    radians: float

    def __post_init__(self) -> None:
        finite_number(self.radians, "yaw")


@dataclass(frozen=True)
class Timestamp:
    """Segundos numa época identificada; nunca subtrair épocas diferentes."""

    seconds: float
    clock_id: str

    def __post_init__(self) -> None:
        finite_number(self.seconds, "timestamp", minimum=0)
        nonempty(self.clock_id, "clock_id")


class DataQuality(Enum):
    UNAVAILABLE = "unavailable"
    INVALID = "invalid"
    VALID = "valid"


T = TypeVar("T")


@dataclass(frozen=True)
class Measurement(Generic[T]):
    value: T | None = None
    quality: DataQuality = DataQuality.UNAVAILABLE
    reason: str | None = None

    def __post_init__(self) -> None:
        require_type(self.quality, DataQuality, "quality")
        if self.quality is DataQuality.VALID and self.value is None:
            raise ValueError("medição válida precisa de valor")
        if self.quality is DataQuality.UNAVAILABLE and self.value is not None:
            raise ValueError("medição indisponível não pode conter valor")
        if self.quality is DataQuality.INVALID:
            nonempty(self.reason, "motivo da invalidade")
        elif self.reason is not None:
            nonempty(self.reason, "reason")


class ConnectionState(Enum):
    DISCONNECTED = "disconnected"
    CONNECTING = "connecting"
    CONNECTED = "connected"
    LOST = "lost"


class FlightState(Enum):
    UNKNOWN = "unknown"
    GROUNDED = "grounded"
    TAKING_OFF = "taking_off"
    AIRBORNE = "airborne"
    LANDING = "landing"


class MissionState(Enum):
    IDLE = "idle"
    READY = "ready"
    RUNNING = "running"
    COMPLETED = "completed"
    INTERRUPTED = "interrupted"
    FAILED = "failed"


@dataclass(frozen=True)
class Telemetry:
    """Qualidade por campo; recebido_em não substitui o instante da fonte."""

    received_at: Timestamp
    source_timestamp: Timestamp | None = None
    position: Measurement[Position3D] = field(default_factory=Measurement)
    velocity: Measurement[Velocity3D] = field(default_factory=Measurement)
    yaw: Measurement[Yaw] = field(default_factory=Measurement)
    connection: ConnectionState = ConnectionState.DISCONNECTED
    flight_state: FlightState = FlightState.UNKNOWN

    def __post_init__(self) -> None:
        require_type(self.received_at, Timestamp, "received_at")
        if self.source_timestamp is not None:
            require_type(self.source_timestamp, Timestamp, "source_timestamp")
        for name, expected in (("position", Position3D), ("velocity", Velocity3D), ("yaw", Yaw)):
            measurement = getattr(self, name)
            require_type(measurement, Measurement, name)
            if measurement.value is not None:
                require_type(measurement.value, expected, name)
        require_type(self.connection, ConnectionState, "connection")
        require_type(self.flight_state, FlightState, "flight_state")


class Capability(Enum):
    TELEMETRY = "telemetry"
    POSITION_MEASUREMENT = "position_measurement"
    VELOCITY_MEASUREMENT = "velocity_measurement"
    YAW_MEASUREMENT = "yaw_measurement"
    TAKEOFF = "takeoff"
    POSITION_TARGET = "position_target"
    VELOCITY_TARGET = "velocity_target"
    LAND = "land"
    SAFE_INTERRUPT = "safe_interrupt"


@dataclass(frozen=True)
class BackendCapabilities:
    supported: frozenset[Capability] = frozenset()

    def __post_init__(self) -> None:
        require_type(self.supported, frozenset, "supported")
        for capability in self.supported:
            require_type(capability, Capability, "capability")

    def supports(self, capability: Capability) -> bool:
        return capability in self.supported


class CommandStatus(Enum):
    ACCEPTED = "accepted"  # Recebido; execução ainda não confirmada.
    COMPLETED = "completed"  # Confirmação explícita, nunca inferida do envio.
    REJECTED = "rejected"
    UNSUPPORTED = "unsupported"
    FAILED = "failed"


@dataclass(frozen=True)
class CommandResult:
    command: str
    status: CommandStatus
    detail: str

    def __post_init__(self) -> None:
        nonempty(self.command, "command")
        require_type(self.status, CommandStatus, "status")
        nonempty(self.detail, "detail")


@dataclass(frozen=True)
class Readiness:
    ready: bool
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if type(self.ready) is not bool:
            raise ValueError("ready: esperado booleano")
        require_type(self.reasons, tuple, "reasons")
        if self.ready == bool(self.reasons):
            raise ValueError("pronto exige motivos vazios; não pronto exige motivo")
        for reason in self.reasons:
            nonempty(reason, "reason")


class FaultSeverity(Enum):
    WARNING = "warning"
    ERROR = "error"
    CRITICAL = "critical"


@dataclass(frozen=True)
class FaultEvent:
    code: str
    message: str
    timestamp: Timestamp
    severity: FaultSeverity = FaultSeverity.ERROR

    def __post_init__(self) -> None:
        nonempty(self.code, "code")
        nonempty(self.message, "message")
        require_type(self.timestamp, Timestamp, "timestamp")
        require_type(self.severity, FaultSeverity, "severity")


@dataclass(frozen=True)
class PositionTarget:
    position: Position3D

    def __post_init__(self) -> None:
        require_type(self.position, Position3D, "position")


@dataclass(frozen=True)
class VelocityTarget:
    velocity: Velocity3D

    def __post_init__(self) -> None:
        require_type(self.velocity, Velocity3D, "velocity")


MovementRequest = PositionTarget | VelocityTarget
