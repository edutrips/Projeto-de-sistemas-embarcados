"""MissionBackend PX4: lógica testável sem importar ROS ou emitir comandos físicos."""
from collections import deque
from math import hypot
import threading
import time
from p2_drone.core.clock import MonotonicClock
from p2_drone.core.types import (BackendCapabilities, Capability, CommandResult, CommandStatus,
    ConnectionState, DataQuality, FlightState, Measurement, Position3D, PositionTarget,
    Readiness, Telemetry, Timestamp, Velocity3D, finite_number)
from p2_drone.mission.interfaces import BackendStatus
from p2_drone.trajectory import Acceleration3D, SegmentKind, TrajectorySample
from .coordinates import LocalOrigin, reset_signature


class PX4Backend:
    """Chamadas não bloqueantes; service() executado pelo timer ROS a 20 Hz.

    A preparação Offboard precede a FSM. ACKs precisam corresponder ao comando
    pendente e à identidade desta aplicação; estado observado confirma execução.
    """
    def __init__(self, transport, *, clock=None, wall_time=time.time, authorized=False,
                 sitl_evidence=None, source_clock_guard_s=.02):
        self.transport = transport
        self.clock = clock or MonotonicClock()
        self.wall_time = wall_time
        self.wall_offset = wall_time() - self.clock.now().seconds
        # DDS timesync may lead realtime slightly (observed +3.2 ms in SITL).
        # A constant conservative shift makes ages older, never newer. It cancels
        # in source-time differences, so it grants no extra hover duration.
        self.source_clock_guard_s = finite_number(source_clock_guard_s, 'source_clock_guard_s', minimum=0)
        self.authorized = authorized
        self.sitl_evidence = sitl_evidence
        self.lock = threading.RLock()
        self.messages, self.received, self.source = {}, {}, {}
        self.position_history = deque(maxlen=100)
        self.events, self.raw = [], []
        self.origin = None
        self.reference = None
        self.reference_received = None
        self.stage = 'IDLE'
        self.stage_started = self.clock.now().seconds
        self.pending = None
        self.failure = None
        self.landing = self.aborting = self.airborne_seen = False
        self.contact_time = self.precontact_velocity = None
        self.last_contact = None
        self.heartbeat_times = []
        self.initial_readiness_reasons = None
        self.auto_land_confirmed = False
        self.connected = False
        self.transport.receiver = self.receive

    def stamp(self, raw):
        return Timestamp(raw / 1e6 - self.wall_offset - self.source_clock_guard_s,
                         self.clock.now().clock_id)

    def event(self, code, **detail):
        self.events.append(dict(timestamp_s=self.clock.now().seconds, code=code, **detail))

    def receive(self, key, message):
        with self.lock:
            now = self.clock.now()
            try:
                stamp = self.stamp(message.timestamp_sample if key == 'position' else message.timestamp)
            except ValueError:
                self.failure = 'source_clock_unusable'
                return
            previous = self.source.get(key)
            if previous and stamp.seconds < previous.seconds:
                self.failure = 'source_clock_backwards'
            if key == 'position' and self.origin and reset_signature(message) != self.origin.resets:
                self.failure = 'estimator_reference_reset'
            self.messages[key], self.received[key], self.source[key] = message, now, stamp
            raw = dict(topic=key, received_monotonic_s=now.seconds,
                       px4_ros_timestamp_us=message.timestamp, normalized_source_s=stamp.seconds,
                       source_clock_guard_s=self.source_clock_guard_s)
            for name in ('timestamp_sample', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'xy_valid',
                         'z_valid', 'v_xy_valid', 'v_z_valid', 'arming_state', 'nav_state',
                         'pre_flight_checks_pass', 'failsafe', 'landed', 'ground_contact',
                         'estimated_offset', 'remote_timestamp', 'round_trip_time'):
                if hasattr(message, name):
                    raw[name] = getattr(message, name)
            if 'sync' in self.messages:
                raw['px4_boot_estimate_us'] = message.timestamp + self.messages['sync'].estimated_offset
            self.raw.append(raw)
            if key == 'position':
                if message.v_z_valid:
                    self.position_history.append((stamp.seconds, -message.vz))
            elif key == 'land':
                if not message.landed:
                    self.airborne_seen = True
                if message.ground_contact and self.last_contact is False and self.airborne_seen:
                    self.contact_time = stamp
                    candidates = [(t, v) for t, v in self.position_history
                                  if 0 < stamp.seconds - t <= .25]
                    self.precontact_velocity = candidates[-1][1] if candidates else None
                    self.event('contact_rising', precontact_vz=self.precontact_velocity,
                               sample_s=candidates[-1][0] if candidates else None)
                self.last_contact = message.ground_contact
            elif key == 'ack':
                self.event('command_ack', command=message.command, result=message.result,
                           target_system=message.target_system, target_component=message.target_component)
                if (self.pending and message.command == self.pending['command']
                        and message.target_system == 245 and message.target_component == 191
                        and message.timestamp > self.pending['ack_watermark_us']
                        and now.seconds >= self.pending['sent']
                        and now.seconds - self.pending['sent'] <= 5
                        and self.fresh('ack', .25)):
                    self.pending['result'] = message.result
                    if message.result not in (0, 5):
                        self.failure = f'command_rejected:{message.command}:{message.result}'
            if (self.stage == 'AUTO_LAND' and self.acknowledged()
                    and self.messages.get('status') is not None
                    and self.messages['status'].nav_state == 18 and not self.auto_land_confirmed):
                self.auto_land_confirmed = True
                self.event('auto_land_mode_confirmed')

    def fresh(self, key, maximum_age):
        now = self.clock.now().seconds
        return (key in self.source and key in self.received
                and 0 <= now - self.received[key].seconds <= maximum_age
                and -.002 <= now - self.source[key].seconds <= maximum_age)

    def telemetry_valid(self):
        if not self.fresh('position', .25):
            return False
        m = self.messages['position']
        try:
            for field in ('x', 'y', 'z', 'vx', 'vy', 'vz'):
                finite_number(getattr(m, field), field)
        except ValueError:
            return False
        return all((m.xy_valid, m.z_valid, m.v_xy_valid, m.v_z_valid))

    def link_valid(self):
        return self.telemetry_valid() and self.fresh('status', 1.5) and self.fresh('land', 1.5)

    def connect(self):
        self.connected = True
        return CommandResult('connect', CommandStatus.COMPLETED, 'ROS transport conectado')

    def disconnect(self):
        self.connected = False
        self.stage = 'CLOSED'
        self.reference = None
        return CommandResult('disconnect', CommandStatus.COMPLETED, 'publicação encerrada')

    def capabilities(self):
        return BackendCapabilities(frozenset({Capability.TELEMETRY, Capability.POSITION_MEASUREMENT,
            Capability.VELOCITY_MEASUREMENT, Capability.POSITION_TARGET, Capability.TAKEOFF,
            Capability.LAND, Capability.SAFE_INTERRUPT}))

    def read_telemetry(self):
        if 'position' not in self.messages:
            return Telemetry(self.clock.now(), connection=ConnectionState.CONNECTING)
        m = self.messages['position']
        position = velocity = Measurement()
        reason = self.failure or ('origin_unavailable' if self.origin is None else None)
        try:
            if self.origin:
                value = self.origin.from_ned(Position3D(m.x, m.y, m.z))
                position = Measurement(value, DataQuality.VALID if m.xy_valid and m.z_valid and not reason
                                       else DataQuality.INVALID, reason or (None if m.xy_valid and m.z_valid else 'estimator_position_invalid'))
            v = LocalOrigin.velocity(Velocity3D(m.vx, m.vy, m.vz))
            velocity = Measurement(v, DataQuality.VALID if m.v_xy_valid and m.v_z_valid and not reason
                                   else DataQuality.INVALID, reason or (None if m.v_xy_valid and m.v_z_valid else 'estimator_velocity_invalid'))
        except ValueError:
            position = velocity = Measurement(None, DataQuality.INVALID, 'nonfinite_estimator')
        land = self.messages.get('land')
        state = (FlightState.UNKNOWN if not self.fresh('land', 1.5) else
                 FlightState.GROUNDED if land.landed else
                 FlightState.LANDING if self.landing or self.aborting else FlightState.AIRBORNE)
        return Telemetry(self.received['position'], self.source['position'], position, velocity,
            connection=ConnectionState.CONNECTED if self.connected and self.link_valid() else ConnectionState.LOST,
            flight_state=state)

    def initial_reasons(self):
        reasons = []
        if not self.link_valid():
            return ['telemetria ausente/inválida/atrasada']
        m, s, land = (self.messages[k] for k in ('position', 'status', 'land'))
        if not land.landed or not land.ground_contact or s.arming_state != 1:
            reasons.append('veículo deve estar pousado e desarmado')
        if not s.pre_flight_checks_pass or s.failsafe:
            reasons.append('preflight PX4 não aprovado ou failsafe ativo (ver QGroundControl)')
        if hypot(m.vx, m.vy, m.vz) > .1:
            reasons.append('veículo não estabilizado')
        if not self.fresh('sync', 2):
            reasons.append('sincronização DDS indisponível')
        return reasons

    def capture_origin(self):
        reasons = self.initial_reasons()
        self.initial_readiness_reasons = list(reasons)
        if reasons:
            raise RuntimeError('; '.join(reasons))
        m = self.messages['position']
        self.origin = LocalOrigin(Position3D(m.x, m.y, m.z), reset_signature(m))
        self.event('origin_captured', north=m.x, east=m.y, resting_base_down=m.z,
                   reference='virtual_foot_point_at_rest; base_link_height_offset_removed')

    def check_readiness(self):
        reasons = []
        if self.stage != 'ACTIVE':
            reasons.append('Offboard/armamento ainda não confirmados')
        if not self.link_valid() or self.failure:
            reasons.append(self.failure or 'telemetria inválida')
        return Readiness(not reasons, tuple(reasons))

    def hold(self, position):
        return TrajectorySample(self.clock.now(), 'px4_hold', SegmentKind.HOVER,
            position, Velocity3D(0, 0, 0), Acceleration3D(0, 0, 0), True)

    def prepare(self):
        if not self.authorized or not self.sitl_evidence:
            raise RuntimeError('voo exige --allow-sitl-flight e ambiente SITL verificado')
        # After auto-disarm PX4 can restore the previous Offboard selection.
        # Select its ordinary idle loiter mode on the ground before rechecking
        # preflight; never bypass the checks or send an arming command here.
        if self.link_valid():
            s, land, m = (self.messages[k] for k in ('status', 'land', 'position'))
            if (s.nav_state == 14 and s.arming_state == 1 and land.landed
                    and land.ground_contact and not s.failsafe
                    and not getattr(s, 'gcs_connection_lost', True)
                    and hypot(m.vx, m.vy, m.vz) <= .1 and self.fresh('sync', 2)):
                self.stage = 'IDLE_MODE_PENDING'
                self.stage_started = self.clock.now().seconds
                self.command(176, param1=1.0, param2=4.0, param3=3.0)
                self.event('idle_loiter_requested')
                return
        self._begin_prestream()

    def _begin_prestream(self):
        self.capture_origin()
        self.reference = self.hold(Position3D(0, 0, 0))
        self.reference_received = self.clock.now().seconds
        self.stage = 'PRESTREAM'
        self.stage_started = self.clock.now().seconds
        self.event('prestream_started')

    def command(self, command, **params):
        if not self.authorized or not self.sitl_evidence:
            raise RuntimeError('comando de voo não autorizado')
        status = self.messages['status']
        now = self.clock.now().seconds
        previous_ack = self.messages.get('ack')
        self.pending = dict(command=command, sent=now, result=None,
                            ack_watermark_us=previous_ack.timestamp if previous_ack else 0)
        self.transport.publish('command', timestamp=int(self.wall_time() * 1e6),
            command=command, target_system=status.system_id, target_component=status.component_id,
            source_system=245, source_component=191, from_external=True, **params)
        self.event('command_sent', command=command, params=params)

    def acknowledged(self):
        return self.pending is not None and self.pending['result'] == 0

    def request_takeoff(self, altitude_m):
        finite_number(altitude_m, 'altitude_m', minimum=.1)
        if self.stage != 'ACTIVE' or not self.link_valid() or self.failure:
            return CommandResult('takeoff', CommandStatus.REJECTED, 'Offboard/armamento indisponível')
        self.contact_time = self.precontact_velocity = None
        self.event('takeoff_reference_requested', altitude_m=altitude_m)
        return CommandResult('takeoff', CommandStatus.ACCEPTED, 'usar trajetória suave Offboard')

    def request_movement(self, request):
        if not isinstance(request, PositionTarget):
            return CommandResult('movement', CommandStatus.UNSUPPORTED, 'somente posição')
        return self.send_reference(self.hold(request.position))

    def send_reference(self, reference):
        if self.aborting or self.failure or reference.timestamp.clock_id != self.clock.now().clock_id:
            return CommandResult('reference', CommandStatus.REJECTED, self.failure or 'aborto/domínio inválido')
        if self.stage == 'AUTO_LAND':
            return CommandResult('reference', CommandStatus.ACCEPTED, 'pouso delegado; referência não publicada')
        if self.stage != 'ACTIVE':
            return CommandResult('reference', CommandStatus.REJECTED, 'Offboard não ativo')
        self.reference, self.reference_received = reference, self.clock.now().seconds
        return CommandResult('reference', CommandStatus.ACCEPTED, 'referência recebida pelo adaptador')

    def request_land(self):
        self.landing = True
        self.event('controlled_descent_requested')
        return CommandResult('land', CommandStatus.ACCEPTED, 'descida Offboard; AUTO_LAND abaixo de 0.15 m')

    def request_safe_interrupt(self, reason):
        self.aborting = True
        self.reference = None
        self.event('abort_requested', reason=reason)
        if not self.link_valid():
            self.stage = 'STOPPED'
            return CommandResult('safe_interrupt', CommandStatus.FAILED, 'sem comunicação; failsafe PX4, ação não confirmada')
        if self.messages['land'].landed and self.messages['status'].arming_state == 1:
            self.stage = 'STOPPED'
            return CommandResult('safe_interrupt', CommandStatus.COMPLETED, 'pousado e desarmado observados')
        self.stage = 'AUTO_LAND'
        self.command(21)  # MAV_CMD_NAV_LAND: sem referências Offboard simultâneas.
        return CommandResult('safe_interrupt', CommandStatus.ACCEPTED, 'AUTO_LAND solicitado; confirmação pendente')

    def mission_status(self):
        land = self.messages.get('land') if self.fresh('land', 1.5) else None
        status = self.messages.get('status') if self.fresh('status', 1.5) else None
        # Snapshot composto: posição <=250 ms; flags lentos possuem seus próprios TTLs.
        stamp = self.source.get('position', self.clock.now())
        return BackendStatus(stamp, 'local_z_up' if self.origin else None,
            'ground_plane_z0' if self.origin else None, land.landed if land else None,
            land.ground_contact if land else None, self.contact_time, self.precontact_velocity,
            bool(self.link_valid() and land and status and land.landed and status.arming_state == 1) if self.aborting else None,
            'px4_land_detector; precontact=last_estimator_sample_before_detector_edge')

    def service(self):
        with self.lock:
            try:
                self._service()
            except Exception as exc:
                self.failure = f'publication_or_service_failed:{exc}'
                self.stage = 'STOPPED'
                self.reference = None
                self.event('backend_failure', reason=self.failure)

    def _service(self):
        now = self.clock.now().seconds
        if self.stage in ('IDLE', 'STOPPED', 'CLOSED'):
            return
        if abs(self.wall_time() - self.wall_offset - now) > .1:
            self.failure = 'host_wall_clock_jump'
        if self.pending and self.pending['result'] not in (0,) and now - self.pending['sent'] > 5:
            self.failure = 'command_ack_timeout'
        if not self.link_valid():
            self.failure = self.failure or 'communication_watchdog'
        if self.failure:
            self.reference = None
            # Try LAND only with fresh status/position; otherwise cease heartbeat.
            if not self.aborting:
                self.request_safe_interrupt(self.failure)
            return
        if self.stage == 'IDLE_MODE_PENDING':
            status = self.messages['status']
            if self.acknowledged() and status.nav_state == 4 and status.pre_flight_checks_pass:
                self.event('idle_loiter_confirmed')
                self._begin_prestream()
            elif now - self.stage_started > 10:
                self.failure = 'idle_mode_preflight_timeout'
            return
        if self.stage == 'AUTO_LAND':
            return
        if self.heartbeat_times and now - self.heartbeat_times[-1] > .25:
            if self.stage == 'PRESTREAM':
                self.stage_started = now  # exige fluxo contínuo por pelo menos 2 s
            else:
                self.failure = 'heartbeat_watchdog'
                self.request_safe_interrupt(self.failure)
                return
        status = self.messages['status']
        if self.stage == 'ACTIVE' and (status.nav_state != 14 or status.arming_state != 2 or status.failsafe):
            self.failure = 'offboard_or_arming_lost'
            self.request_safe_interrupt(self.failure)
            return
        if self.stage == 'ACTIVE' and now - self.reference_received > .5:
            self.failure = 'reference_watchdog'
            self.request_safe_interrupt(self.failure)
            return
        if self.stage == 'PRESTREAM' and now - self.stage_started >= 2.1:
            self.command(176, param1=1.0, param2=6.0)
            self.stage = 'MODE_PENDING'
        elif self.stage == 'MODE_PENDING' and self.acknowledged() and status.nav_state == 14:
            self.event('offboard_confirmed')
            self.command(400, param1=1.0)  # param2 permanece 0: nunca force arm.
            self.stage = 'ARM_PENDING'
        elif self.stage == 'ARM_PENDING' and self.acknowledged() and status.arming_state == 2:
            self.stage = 'ACTIVE'
            self.reference_received = now
            self.event('arming_confirmed')
        if self.stage in ('MODE_PENDING', 'ARM_PENDING') and now - self.stage_started > 15:
            self.failure = 'offboard_setup_timeout'
            return
        if self.landing and self.stage == 'ACTIVE':
            p = self.read_telemetry().position.value
            if p is not None and p.z <= .15 and self.reference.position.z <= .10:
                self.stage = 'AUTO_LAND'
                self.reference = None
                self.command(21)
                self.event('auto_land_handoff')
                return
        self.transport.publish('heartbeat', timestamp=int(self.wall_time() * 1e6), position=True)
        # Pré-publicação em repouso; após entrada em Offboard, referências de voo.
        if self.stage in ('PRESTREAM', 'MODE_PENDING', 'ARM_PENDING', 'ACTIVE'):
            r = self.reference
            position = self.origin.to_ned(r.position)
            velocity = self.origin.velocity(r.velocity)
            acceleration = self.origin.acceleration(r.acceleration)
            self.transport.publish('reference', timestamp=int(self.wall_time() * 1e6),
                position=[float(position.x), float(position.y), float(position.z)],
                velocity=[float(velocity.x), float(velocity.y), float(velocity.z)],
                acceleration=[float(acceleration.x), float(acceleration.y), float(acceleration.z)],
                jerk=[float('nan')] * 3, yaw=self._yaw_setpoint(),
                yawspeed=self._yawspeed_setpoint())
        self.heartbeat_times.append(now)

    def _yaw_setpoint(self):
        """Q1 keeps observed heading; the Q2 specialization may supply bounded yaw."""
        return float(self.messages['position'].heading)

    def _yawspeed_setpoint(self):
        return float('nan')
