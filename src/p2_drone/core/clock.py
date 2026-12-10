"""Tempo de referência injetável, sem espera real nos testes."""

from time import monotonic
from typing import Protocol, runtime_checkable

from p2_drone.core.types import Timestamp, finite_number, nonempty


@runtime_checkable
class Clock(Protocol):
    def now(self) -> Timestamp: ...


class MonotonicClock:
    def now(self) -> Timestamp:
        return Timestamp(monotonic(), "host-monotonic")


class ManualClock:
    def __init__(self, start: float = 0.0, clock_id: str = "manual") -> None:
        self._seconds = finite_number(start, "start", minimum=0)
        nonempty(clock_id, "clock_id")
        self._clock_id = clock_id

    def now(self) -> Timestamp:
        return Timestamp(self._seconds, self._clock_id)

    def advance(self, seconds: float) -> None:
        delta = finite_number(seconds, "advance", minimum=0)
        self._seconds = finite_number(self._seconds + delta, "clock", minimum=0)


class MissionTimer:
    """Tempo decorrido desde a criação; não verifica continuidade do pairado."""

    def __init__(self, clock: Clock) -> None:
        self._clock = clock
        self._start = clock.now()
        self._last = self._start

    def elapsed(self) -> float:
        now = self._clock.now()
        if now.clock_id != self._start.clock_id or now.seconds < self._last.seconds:
            raise ValueError("relógio mudou de época ou retrocedeu")
        self._last = now
        return now.seconds - self._start.seconds
