"""Qualidade temporal e permanência contínua a partir de observações apenas."""
from dataclasses import dataclass
from math import hypot
from p2_drone.core.types import ConnectionState, DataQuality, Position3D, Telemetry, Timestamp
from p2_drone.core.config import VerificationConfig


@dataclass(frozen=True)
class ObservationCheck:
    valid: bool
    reason: str
    age_s: float | None
    sample_time_s: float | None
    fatal: bool = False
    gap: bool = False


class TelemetryGuard:
    def __init__(self, maximum_age_s: float, maximum_gap_s: float):
        self.maximum_age_s = maximum_age_s
        self.maximum_gap_s = maximum_gap_s
        self.last_sample_s: float | None = None

    def check(self, telemetry: Telemetry, now: Timestamp) -> ObservationCheck:
        stamp = telemetry.source_timestamp
        received = telemetry.received_at
        if stamp is None:
            return ObservationCheck(False, 'source_timestamp_unavailable', None, None)
        if stamp.clock_id != now.clock_id or received.clock_id != now.clock_id:
            return ObservationCheck(False, 'timestamp_domain_changed', None, None, fatal=True)
        age = now.seconds - stamp.seconds
        receive_age = now.seconds - received.seconds
        if age < -1e-9 or receive_age < -1e-9 or received.seconds + 1e-9 < stamp.seconds:
            return ObservationCheck(False, 'timestamp_future', age, stamp.seconds, fatal=True)
        if self.last_sample_s is not None and stamp.seconds < self.last_sample_s:
            return ObservationCheck(False, 'timestamp_backwards', age, stamp.seconds, fatal=True)
        if self.last_sample_s is not None and stamp.seconds == self.last_sample_s:
            return ObservationCheck(False, 'timestamp_repeated', age, stamp.seconds)
        gap = self.last_sample_s is not None and stamp.seconds - self.last_sample_s > self.maximum_gap_s + 1e-9
        self.last_sample_s = stamp.seconds
        if age > self.maximum_age_s + 1e-9 or receive_age > self.maximum_age_s + 1e-9:
            return ObservationCheck(False, 'telemetry_stale', age, stamp.seconds, gap=gap)
        if telemetry.connection is not ConnectionState.CONNECTED:
            return ObservationCheck(False, 'telemetry_disconnected', age, stamp.seconds, gap=gap)
        for field in (telemetry.position, telemetry.velocity):
            if field.quality is not DataQuality.VALID or field.value is None:
                return ObservationCheck(False, 'telemetry_invalid_or_unavailable', age, stamp.seconds, gap=gap)
        return ObservationCheck(True, 'telemetry_gap' if gap else 'valid', age, stamp.seconds, gap=gap)


@dataclass(frozen=True)
class ToleranceCheck:
    horizontal_error_m: float
    vertical_error_m: float
    speed_mps: float
    within: bool


def tolerance_check(telemetry: Telemetry, target: Position3D, config: VerificationConfig) -> ToleranceCheck:
    position, velocity = telemetry.position.value, telemetry.velocity.value
    if position is None or velocity is None:
        raise ValueError('tolerance_check exige observações válidas')
    horizontal = hypot(position.x - target.x, position.y - target.y)
    vertical = abs(position.z - target.z)
    speed = hypot(velocity.x, velocity.y, velocity.z)
    return ToleranceCheck(horizontal, vertical, speed,
                          horizontal <= config.horizontal_tolerance_m
                          and vertical <= config.altitude_tolerance_m
                          and speed <= config.hover_max_speed_mps)


class ContinuousHover:
    def __init__(self):
        self.first_s: float | None = None
        self.last_s: float | None = None
        self.duration_s = 0.0
        self.resets = 0
        self.maximum_horizontal_error_m: float | None = None
        self.maximum_vertical_error_m: float | None = None

    def reset(self):
        if self.first_s is not None:
            self.resets += 1
        self.first_s = self.last_s = None
        self.duration_s = 0.0

    def update(self, observation: ObservationCheck, conditions: ToleranceCheck | None):
        if conditions is not None:
            self.maximum_horizontal_error_m = (conditions.horizontal_error_m if self.maximum_horizontal_error_m is None
                else max(self.maximum_horizontal_error_m, conditions.horizontal_error_m))
            self.maximum_vertical_error_m = (conditions.vertical_error_m if self.maximum_vertical_error_m is None
                else max(self.maximum_vertical_error_m, conditions.vertical_error_m))
        if observation.gap:
            self.reset()
        if not observation.valid or conditions is None or not conditions.within:
            self.reset()
            return
        instant = observation.sample_time_s
        if self.last_s is not None and instant <= self.last_s:
            self.reset()
            return
        if self.first_s is None:
            self.first_s = instant
        self.last_s = instant
        self.duration_s = instant - self.first_s
