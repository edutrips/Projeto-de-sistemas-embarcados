"""Backend cinemático incremental: planta SIM-01B, sem transporte ou hardware."""
from dataclasses import replace
from random import Random
from p2_drone.core.clock import ManualClock
from p2_drone.core.types import (
    BackendCapabilities, Capability, CommandResult, CommandStatus, ConnectionState,
    FlightState, Position3D, PositionTarget, Readiness, Timestamp, Velocity3D,
    finite_number,
)
from p2_drone.mission.interfaces import BackendStatus
from p2_drone.simulation.config import SimulationConfig
from p2_drone.simulation.model import GroundContact, KinematicModel, KinematicState
from p2_drone.simulation.runner import _observe
from p2_drone.trajectory import Acceleration3D, SegmentKind, TrajectorySample, TrajectorySegment


class KinematicBackend:
    """Observações e status são a porta de missão; truth só existe no diagnóstico.

    Evidência de contato vem de um sensor virtual ideal do plano z=0, identificado
    como cinemático. Não representa sensor DJI nem comprova pouso físico seguro.
    """
    def __init__(self, config: SimulationConfig, clock: ManualClock | None = None):
        self.config = config
        self.clock = clock if clock is not None else ManualClock(clock_id='mission-kinematic')
        self._state = KinematicState(self.clock.now().seconds, config.initial_position_m,
                                     config.initial_velocity_mps, Acceleration3D(0, 0, 0))
        self._rng = Random(config.perturbations.seed)
        self._connected = False
        self._airborne = config.initial_position_m.z > 0
        self._landed = config.initial_position_m.z == 0
        self._contact = False
        self._contact_timestamp = None
        self._precontact_velocity = None
        self._interrupt = None
        self._interrupt_start = None
        self._reference = self._hold(config.initial_position_m)
        self._observed = self._observe()

    def _observe(self):
        telemetry = _observe(self._state, self.clock.now().clock_id, self._rng, self.config)
        return replace(telemetry, connection=ConnectionState.CONNECTED if self._connected else ConnectionState.DISCONNECTED,
                       flight_state=FlightState.GROUNDED if self._landed else FlightState.AIRBORNE)

    def _hold(self, position):
        return TrajectorySample(self.clock.now(), 'backend_hold', SegmentKind.HOVER,
                                position, Velocity3D(0, 0, 0), Acceleration3D(0, 0, 0), True)

    def connect(self):
        self._connected = True
        self._observed = self._observe()
        return CommandResult('connect', CommandStatus.COMPLETED, 'Backend cinemático local conectado')

    def disconnect(self):
        self._connected = False
        return CommandResult('disconnect', CommandStatus.COMPLETED, 'Desconectado')

    def capabilities(self):
        return BackendCapabilities(frozenset({Capability.TELEMETRY, Capability.POSITION_MEASUREMENT,
            Capability.VELOCITY_MEASUREMENT, Capability.POSITION_TARGET, Capability.TAKEOFF,
            Capability.LAND, Capability.SAFE_INTERRUPT}))

    def read_telemetry(self):
        return self._observed

    def check_readiness(self):
        reasons = () if self._connected else ('Backend desconectado',)
        return Readiness(not reasons, reasons)

    def request_takeoff(self, altitude_m):
        if not self._connected:
            return CommandResult('takeoff', CommandStatus.REJECTED, 'Desconectado')
        if finite_number(altitude_m, 'altitude_m') <= 0:
            return CommandResult('takeoff', CommandStatus.REJECTED, 'Altitude inválida')
        self._contact = False
        self._contact_timestamp = self._precontact_velocity = None
        self._landed = False
        return CommandResult('takeoff', CommandStatus.ACCEPTED, 'Pedido aceito; referências necessárias')

    def request_movement(self, request):
        if not isinstance(request, PositionTarget):
            return CommandResult('movement', CommandStatus.UNSUPPORTED, 'Somente alvo de posição')
        return self.send_reference(self._hold(request.position))

    def send_reference(self, reference):
        if not self._connected or self._interrupt_start is not None:
            return CommandResult('reference', CommandStatus.REJECTED, 'Desconectado ou abortando')
        if reference.timestamp.clock_id != self.clock.now().clock_id:
            return CommandResult('reference', CommandStatus.REJECTED, 'Relógio incompatível')
        self._reference = reference
        return CommandResult('reference', CommandStatus.ACCEPTED, 'Referência cinemática recebida')

    def request_land(self):
        if not self._connected:
            return CommandResult('land', CommandStatus.REJECTED, 'Desconectado')
        return CommandResult('land', CommandStatus.ACCEPTED, 'Pouso solicitado; aguardar sensor virtual')

    def request_safe_interrupt(self, reason):
        self._interrupt_start = self.clock.now().seconds
        observed = self.read_telemetry().position.value
        # A ação local usa a última observação, e não fornece estado verdadeiro à FSM.
        if observed is None:
            return CommandResult('safe_interrupt', CommandStatus.FAILED, 'Posição indisponível')
        if observed.z > 0:
            self._interrupt = TrajectorySegment('abort_land', SegmentKind.LAND, observed,
                Position3D(observed.x, observed.y, 0), max(5.0, observed.z * 20))
        else:
            self._reference = self._hold(Position3D(observed.x, observed.y, 0))
        return CommandResult('safe_interrupt', CommandStatus.ACCEPTED, reason)

    def mission_status(self):
        return BackendStatus(self.clock.now(), 'local_z_up', 'ground_plane_z0',
            self._landed, self._contact, self._contact_timestamp, self._precontact_velocity,
            self._interrupt_start is not None and self._landed,
            'kinematic_virtual_contact_sensor')

    def diagnostic_state(self):
        """Reservado ao registrador externo; não faz parte de MissionBackend."""
        return self._state

    def advance(self, duration_s):
        remaining = finite_number(duration_s, 'duration_s', minimum=0)
        target_time = self.clock.now().seconds + remaining
        while remaining > 1e-12:
            dt = min(self.config.time_step_s, remaining)
            reference = self._reference
            if self._interrupt is not None:
                elapsed = min(self._interrupt.duration_s, self.clock.now().seconds - self._interrupt_start)
                position, velocity, acceleration = self._interrupt.evaluate(elapsed)
                reference = TrajectorySample(self.clock.now(), 'abort_land', SegmentKind.LAND,
                                             position, velocity, acceleration)
            command = KinematicModel.command_acceleration(self._observed, reference, dt, self.config)
            disturbance = (self.config.perturbations.external_acceleration_mps2
                           if self.config.perturbations.enabled else Acceleration3D(0, 0, 0))
            step = KinematicModel.integrate(self._state, command, disturbance, dt, self.config)
            self.clock.advance(dt)
            self._state = replace(step.state, time_s=self.clock.now().seconds)
            if self._state.position.z > 0:
                self._airborne = True
                self._landed = False
            if step.ground_contact is GroundContact.IMPACT:
                self._contact = True
                self._landed = True
                self._contact_timestamp = self.clock.now()
                self._precontact_velocity = step.precontact_vertical_velocity_mps
            self._observed = self._observe()
            remaining = target_time - self.clock.now().seconds
