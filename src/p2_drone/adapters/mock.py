"""Backend inerte: não simula dinâmica, não abre rede, não acessa hardware."""

from p2_drone.core.clock import Clock, MonotonicClock
from p2_drone.core.types import (
    BackendCapabilities, Capability, CommandResult, CommandStatus,
    ConnectionState, MovementRequest, Readiness, Telemetry,
)


class MockBackend:
    def __init__(self, clock: Clock | None = None) -> None:
        self._clock = clock if clock is not None else MonotonicClock()
        self._connection = ConnectionState.DISCONNECTED

    def connect(self) -> CommandResult:
        self._connection = ConnectionState.CONNECTED
        return CommandResult("connect", CommandStatus.COMPLETED, "Conexão somente em memória")

    def disconnect(self) -> CommandResult:
        self._connection = ConnectionState.DISCONNECTED
        return CommandResult("disconnect", CommandStatus.COMPLETED, "Desconectado em memória")

    def capabilities(self) -> BackendCapabilities:
        return BackendCapabilities(frozenset({Capability.TELEMETRY}))

    def read_telemetry(self) -> Telemetry:
        return Telemetry(received_at=self._clock.now(), connection=self._connection)

    def check_readiness(self) -> Readiness:
        reasons = ["Backend de teste sem capacidade de voo nem medições físicas"]
        if self._connection is not ConnectionState.CONNECTED:
            reasons.append("Backend desconectado")
        return Readiness(False, tuple(reasons))

    @staticmethod
    def _unsupported(command: str) -> CommandResult:
        return CommandResult(command, CommandStatus.UNSUPPORTED, "Backend inerte: operação não suportada")

    def request_takeoff(self, altitude_m: float) -> CommandResult:
        return self._unsupported("takeoff")

    def request_movement(self, request: MovementRequest) -> CommandResult:
        return self._unsupported("movement")

    def request_land(self) -> CommandResult:
        return self._unsupported("land")

    def request_safe_interrupt(self, reason: str) -> CommandResult:
        return self._unsupported("safe_interrupt")
