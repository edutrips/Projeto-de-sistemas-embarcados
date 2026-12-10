"""FSM Q1 independente do backend; decisões somente por observações e confirmações."""
from dataclasses import dataclass
from enum import Enum
from math import hypot
from p2_drone.core.clock import Clock
from p2_drone.core.config import SquareConfig
from p2_drone.core.types import Capability, CommandStatus, FlightState, Position3D, Telemetry, Velocity3D
from p2_drone.mission.config import MissionConfig
from p2_drone.mission.interfaces import BackendStatus, MissionBackend
from p2_drone.mission.monitor import ContinuousHover, ObservationCheck, TelemetryGuard, ToleranceCheck, tolerance_check
from p2_drone.trajectory import Acceleration3D, SegmentKind, TrajectorySample, TrajectorySegment


class MissionPhase(Enum):
    IDLE = 'IDLE'
    PREFLIGHT = 'PREFLIGHT'
    TAKEOFF = 'TAKEOFF'
    HOVER = 'HOVER'
    TRANSIT = 'TRANSIT'
    RETURN = 'RETURN'
    LANDING = 'LANDING'
    COMPLETED = 'COMPLETED'
    ABORTING = 'ABORTING'
    ABORTED = 'ABORTED'
    FAILED = 'FAILED'


TERMINAL = frozenset({MissionPhase.COMPLETED, MissionPhase.ABORTED, MissionPhase.FAILED})


@dataclass(frozen=True)
class MissionEvent:
    timestamp_s: float
    category: str
    code: str
    previous_state: str
    state: str
    vertex: str
    detail: str


@dataclass(frozen=True)
class MissionSample:
    timestamp_s: float
    state: str
    vertex: str
    reference: TrajectorySample | None
    observed: Telemetry | None
    observation: ObservationCheck | None
    conditions: ToleranceCheck | None
    hover_duration_s: float
    status: BackendStatus | None
    events: tuple[MissionEvent, ...]


class MissionController:
    def __init__(self, profile: SquareConfig, config: MissionConfig, backend: MissionBackend, clock: Clock):
        if not isinstance(profile, SquareConfig) or not isinstance(config, MissionConfig):
            raise ValueError('configurações da missão inválidas')
        profile.__post_init__()
        config.__post_init__()
        verification = profile.verification
        if config.monitoring_frequency_hz < verification.minimum_log_rate_hz:
            raise ValueError('frequência de monitoramento menor que a mínima do perfil')
        if 1 / config.monitoring_frequency_hz > verification.maximum_sample_gap_s:
            raise ValueError('período de monitoramento maior que lacuna permitida')
        self.profile, self.config, self.backend, self.clock = profile, config, backend, clock
        self.phase = MissionPhase.IDLE
        self.vertex_index = 0
        self.entered_at = self.started_at = clock.now().seconds
        self.clock_id = clock.now().clock_id
        self._last_now = self.started_at
        self._events_read = 0
        self._lost_since = None
        self._last_problem = None
        self._abort_failure = False
        self._segment = None
        self._last_telemetry = None
        self.reference = None
        self.events: list[MissionEvent] = []
        self.failures: list[str] = []
        self.visited: list[str] = []
        self.hovers: dict[str, float] = {}
        self.hover_monitors: list[ContinuousHover] = []
        self.hover = ContinuousHover()
        self.takeoff_confirmed = self.return_confirmed = self.landing_confirmed = False
        self.precontact_vertical_velocity_mps = None
        self.guard = TelemetryGuard(config.telemetry_max_age_s, verification.maximum_sample_gap_s)

    @property
    def terminal(self):
        return self.phase in TERMINAL

    @property
    def vertex(self):
        return self.profile.route[min(self.vertex_index, 4)]

    def _event(self, category, code, detail='', previous=None):
        self.events.append(MissionEvent(self.clock.now().seconds, category, code,
            (previous or self.phase).value, self.phase.value, self.vertex, detail))

    def _transition(self, phase, reason):
        previous = self.phase
        self.phase = phase
        self.entered_at = self.clock.now().seconds
        self._event('transition', reason, previous=previous)

    def start(self):
        if self.phase is not MissionPhase.IDLE:
            raise ValueError('missão já iniciada')
        self.started_at = self.clock.now().seconds
        self._transition(MissionPhase.PREFLIGHT, 'start_requested')
        self._issue('connect', self.backend.connect)

    def _issue(self, name, function):
        try:
            result = function()
            self._event('command', name, f'{result.status.value}: {result.detail}')
            if result.status not in (CommandStatus.ACCEPTED, CommandStatus.COMPLETED):
                raise RuntimeError(f'{name}: {result.status.value}: {result.detail}')
            return True
        except (RuntimeError, ValueError, OSError, AttributeError) as exc:
            self._abort(f'backend_command_failed:{name}:{exc}', failure=True)
            return False

    def _abort(self, reason, *, failure):
        if self.terminal or self.phase is MissionPhase.ABORTING:
            return
        if self.phase is MissionPhase.HOVER:
            self.hover.reset()
        self.failures.append(reason)
        self._abort_failure = failure
        self._event('fault', reason, 'terminal' if failure else 'operator_interruption')
        self._transition(MissionPhase.ABORTING, reason)
        try:
            result = self.backend.request_safe_interrupt(reason)
            self._event('command', 'safe_interrupt', f'{result.status.value}: {result.detail}')
            if result.status not in (CommandStatus.ACCEPTED, CommandStatus.COMPLETED):
                self._event('fault', 'abort_action_unavailable_or_rejected', result.detail)
                self._transition(MissionPhase.FAILED, 'abort_action_unavailable_or_rejected')
        except (RuntimeError, ValueError, OSError, AttributeError) as exc:
            self._event('fault', 'abort_backend_failed', str(exc))
            self._transition(MissionPhase.FAILED, 'abort_backend_failed')

    def cancel(self, reason='operator_cancelled'):
        self._abort(reason, failure=False)

    def backend_failed(self, reason):
        self._abort(f'backend_failed:{reason}', failure=True)

    def _status_fresh(self, status, now):
        return (status.timestamp.clock_id == now.clock_id
                and -1e-9 <= now.seconds - status.timestamp.seconds <= self.config.telemetry_max_age_s + 1e-9)

    def _enter_motion(self, phase, start, end, duration, kind):
        self._transition(phase, f'{phase.value.lower()}_requested')
        self._segment = TrajectorySegment(f'{phase.value.lower()}_{self.vertex}', kind, start, end, duration)

    def _enter_hover(self):
        self.visited.append(self.vertex)
        self.hover = ContinuousHover()
        self.hover_monitors.append(self.hover)
        self._transition(MissionPhase.HOVER, 'arrival_confirmed')

    def _reference_now(self, now):
        if self.phase is MissionPhase.HOVER:
            target = dict(zip('ABCD', self.profile.vertices))[self.vertex]
            return TrajectorySample(now, f'hover_{self.vertex}', SegmentKind.HOVER,
                target, Velocity3D(0, 0, 0), Acceleration3D(0, 0, 0), True)
        segment = self._segment
        elapsed = min(max(now.seconds - self.entered_at, 0), segment.duration_s)
        position, velocity, acceleration = segment.evaluate(elapsed)
        return TrajectorySample(now, segment.segment_id, segment.kind, position, velocity, acceleration)

    def tick(self):
        """Uma decisão por nova amostra; o agendador externo controla a cadência."""
        if self.terminal:
            return None
        now = self.clock.now()
        telemetry = status = observation = conditions = None
        if self.phase is MissionPhase.ABORTING and now.seconds - self.entered_at >= self.config.abort_timeout_s:
            self._event('fault', 'abort_confirmation_timeout', 'safe action inconclusive')
            self._transition(MissionPhase.FAILED, 'abort_confirmation_timeout')
        if now.clock_id != self.clock_id or now.seconds < self._last_now:
            self._abort('mission_clock_changed_or_backwards', failure=True)
            self._transition(MissionPhase.FAILED, 'clock_unusable')
        self._last_now = now.seconds
        try:
            if not self.terminal:
                telemetry = self.backend.read_telemetry()
                status = self.backend.mission_status()
                self._last_telemetry = telemetry
                observation = self.guard.check(telemetry, now)
                self._process(now, telemetry, status, observation)
                if observation.valid and self.phase not in (MissionPhase.PREFLIGHT, MissionPhase.IDLE, MissionPhase.ABORTING) and not self.terminal:
                    target = (Position3D(0, 0, 0) if self.phase is MissionPhase.LANDING
                              else dict(zip('ABCD', self.profile.vertices))[self.vertex])
                    conditions = tolerance_check(telemetry, target, self.profile.verification)
        except (RuntimeError, ValueError, OSError, AttributeError) as exc:
            self._abort(f'backend_read_failed:{exc}', failure=True)
        if not self.terminal and self.phase not in (MissionPhase.PREFLIGHT, MissionPhase.ABORTING, MissionPhase.IDLE):
            if observation is not None and observation.valid:
                self.reference = self._reference_now(now)
            if self.reference is not None:
                self._issue('reference', lambda: self.backend.send_reference(self.reference))
        events = tuple(self.events[self._events_read:])
        self._events_read = len(self.events)
        return MissionSample(now.seconds, self.phase.value, self.vertex, self.reference,
            telemetry, observation, conditions, self.hover.duration_s if self.phase is MissionPhase.HOVER else 0,
            status, events)

    def _process(self, now, telemetry, status, observation):
        elapsed = now.seconds - self.entered_at
        if self.phase is MissionPhase.ABORTING:
            if (self._status_fresh(status, now) and status.safe_interrupt_confirmed is True):
                self._transition(MissionPhase.FAILED if self._abort_failure else MissionPhase.ABORTED,
                                 'safe_interrupt_confirmed')
            elif elapsed >= self.config.abort_timeout_s:
                self._event('fault', 'abort_confirmation_timeout', 'safe action inconclusive')
                self._transition(MissionPhase.FAILED, 'abort_confirmation_timeout')
            return
        if now.seconds - self.started_at >= self.config.global_timeout_s:
            self._abort('global_timeout', failure=True)
            return
        limits = {
            MissionPhase.PREFLIGHT: self.config.preflight_timeout_s,
            MissionPhase.TAKEOFF: self.config.takeoff_timeout_s,
            MissionPhase.TRANSIT: self.config.transit_timeout_s,
            MissionPhase.RETURN: self.config.transit_timeout_s,
            MissionPhase.HOVER: self.config.hover_timeout_s,
            MissionPhase.LANDING: self.config.landing_timeout_s,
        }
        if elapsed >= limits.get(self.phase, float('inf')):
            reason = ('landing_timeout_inconclusive' if self.phase is MissionPhase.LANDING
                      else f'{self.phase.value.lower()}_timeout')
            self._abort(reason, failure=True)
            return
        if observation.fatal:
            self._abort(observation.reason, failure=True)
            return
        if observation.gap:
            self._event('fault', 'telemetry_gap', 'recoverable; hover interval restarted')
        if not observation.valid:
            prior_resets = self.hover.resets
            if self.phase is MissionPhase.HOVER:
                self.hover.reset()
            if self.phase is MissionPhase.HOVER and self.hover.resets > prior_resets:
                self._event('hover_reset', observation.reason)
            if self._lost_since is None:
                self._lost_since = now.seconds
            if self._last_problem != observation.reason:
                self._event('fault', observation.reason, 'recoverable until telemetry timeout')
            self._last_problem = observation.reason
            if now.seconds - self._lost_since >= self.config.telemetry_failure_timeout_s:
                self._abort('telemetry_timeout', failure=True)
            return
        self._lost_since = None
        self._last_problem = None
        if self.phase is MissionPhase.PREFLIGHT:
            required = {Capability.TELEMETRY, Capability.POSITION_MEASUREMENT,
                        Capability.VELOCITY_MEASUREMENT, Capability.POSITION_TARGET,
                        Capability.TAKEOFF, Capability.LAND, Capability.SAFE_INTERRUPT}
            if not required <= self.backend.capabilities().supported:
                self._abort('preflight_capabilities_missing', failure=True)
                return
            if not self.backend.check_readiness().ready:
                return
            if (not self._status_fresh(status, now) or status.reference_frame != 'local_z_up'
                    or status.height_reference != 'ground_plane_z0'):
                self._abort('preflight_coordinate_reference_unknown', failure=True)
                return
            initial = tolerance_check(telemetry, Position3D(0, 0, 0), self.profile.verification)
            if (not initial.within or status.landed is not True
                    or telemetry.flight_state is not FlightState.GROUNDED):
                self._abort('preflight_initial_state_incompatible', failure=True)
                return
            self._enter_motion(MissionPhase.TAKEOFF, Position3D(0, 0, 0), self.profile.vertices[0],
                               self.profile.planning.takeoff_duration_s, SegmentKind.TAKEOFF)
            self._issue('takeoff', lambda: self.backend.request_takeoff(self.profile.altitude_m))
            return
        target = (Position3D(0, 0, 0) if self.phase is MissionPhase.LANDING
                  else dict(zip('ABCD', self.profile.vertices))[self.vertex])
        conditions = tolerance_check(telemetry, target, self.profile.verification)
        if self.phase is MissionPhase.HOVER:
            old_resets = self.hover.resets
            self.hover.update(observation, conditions)
            if self.hover.resets > old_resets:
                self._event('hover_reset', 'hover_condition_interrupted')
            if self.hover.duration_s >= self.profile.dwell_s:
                self.hovers[self.vertex] = self.hover.duration_s
                self._event('hover_complete', self.vertex,
                            f'continuous_s={self.hover.duration_s:.12g}; resets={self.hover.resets}')
                origin = target
                self.vertex_index += 1
                destination = dict(zip('ABCD', self.profile.vertices))[self.vertex]
                self._enter_motion(MissionPhase.RETURN if self.vertex_index == 4 else MissionPhase.TRANSIT,
                                   origin, destination, self.profile.planning.horizontal_move_duration_s,
                                   SegmentKind.TRANSLATE)
            return
        if self.phase is MissionPhase.LANDING:
            stamp = status.contact_timestamp
            contact_current = (stamp is not None and stamp.clock_id == now.clock_id
                               and self.entered_at <= stamp.seconds <= now.seconds)
            if self._status_fresh(status, now) and status.contact is True and contact_current:
                self.precontact_vertical_velocity_mps = status.precontact_vertical_velocity_mps
                if status.precontact_vertical_velocity_mps is not None and abs(status.precontact_vertical_velocity_mps) > self.profile.verification.touchdown_max_vertical_speed_mps:
                    self._abort('touchdown_vertical_speed_exceeded', failure=True)
                    return
                if (status.landed is True and status.precontact_vertical_velocity_mps is not None
                        and conditions.within and telemetry.flight_state is FlightState.GROUNDED
                        and self.takeoff_confirmed and self.return_confirmed and len(self.hovers) == 4):
                    self.landing_confirmed = True
                    self._transition(MissionPhase.COMPLETED, 'landing_confirmed_kinematic')
            return
        if conditions.within and elapsed >= self._segment.duration_s:
            if self.phase is MissionPhase.TAKEOFF:
                self.takeoff_confirmed = True
                self._enter_hover()
            elif self.phase is MissionPhase.TRANSIT:
                self._enter_hover()
            elif self.phase is MissionPhase.RETURN:
                self.return_confirmed = True
                self._enter_motion(MissionPhase.LANDING, target,
                    Position3D(0, 0, 0), self.profile.planning.landing_duration_s, SegmentKind.LAND)
                self._issue('land', self.backend.request_land)
