"""Agendamento em tempo real; smoke reutiliza adaptador, quintico e monitor Q1."""
from dataclasses import asdict
import json
from math import isfinite
from pathlib import Path
import signal
import time
from p2_drone.core.config import load_square_config
from p2_drone.core.types import Position3D, finite_number
from p2_drone.mission.config import MissionConfig, load_mission_config
from p2_drone.mission.controller import MissionController, MissionSample
from p2_drone.mission.monitor import ContinuousHover, TelemetryGuard, tolerance_check
from p2_drone.mission.runner import MissionRun, write_mission_csv
from p2_drone.trajectory import SegmentKind, TrajectorySample, TrajectorySegment
from .backend import PX4Backend
from .transport import RosTransport, inspect_sitl


def clean_json(value):
    if isinstance(value, float) and not isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: clean_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean_json(v) for v in value]
    return value


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(clean_json(value), ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def observe(backend, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if backend.transport.error:
            raise RuntimeError(backend.transport.error)
        time.sleep(.05)


def report(backend, transport, environment):
    positions = [m for m in backend.raw if m['topic'] == 'position']
    # Ignore the discovery backlog when measuring the steady observation window.
    if positions:
        beginning = positions[0]['received_monotonic_s'] + .5
        positions = [m for m in positions if m['received_monotonic_s'] >= beginning]
    stamps = [p['received_monotonic_s'] for p in positions]
    gaps = [b-a for a, b in zip(stamps, stamps[1:])]
    heartbeat = backend.heartbeat_times
    status = backend.messages.get('status')
    land = backend.messages.get('land')
    return dict(environment=environment, interfaces=transport.endpoint_report,
        clock='host-monotonic; PX4 DDS epoch converted using fixed realtime-minus-monotonic offset',
        source_clock_guard_s=backend.source_clock_guard_s,
        simulation_clock='ROS /clock absent; realtime execution; pause/stale telemetry interrupts hover',
        telemetry_count=len(stamps), telemetry_frequency_hz=(len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps)>1 else None,
        maximum_telemetry_gap_s=max(gaps, default=None),
        heartbeat_frequency_hz=(len(heartbeat)-1)/(heartbeat[-1]-heartbeat[0]) if len(heartbeat)>1 else None,
        maximum_heartbeat_gap_s=max((b-a for a,b in zip(heartbeat,heartbeat[1:])), default=None),
        origin=asdict(backend.origin) if backend.origin else None,
        initial_readiness_reasons=backend.initial_readiness_reasons,
        current_readiness_reasons=backend.initial_reasons(),
        auto_land_mode_confirmed=backend.auto_land_confirmed,
        final_disarmed=status.arming_state == 1 if status and backend.fresh('status', 1.5) else None,
        final_landed=land.landed if land and backend.fresh('land', 1.5) else None,
        final_nav_state=status.nav_state if status else None,
        precontact_vertical_velocity_mps=backend.precontact_velocity,
        failure=backend.failure, events=backend.events)


def prepare(backend, cancelled):
    with backend.lock:
        backend.prepare()
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        with backend.lock:
            if cancelled[0]:
                raise RuntimeError('operator_interrupt')
            if backend.failure:
                raise RuntimeError(backend.failure)
            if backend.stage == 'ACTIVE':
                return
        time.sleep(.02)
    raise RuntimeError('Offboard/armamento não confirmado no prazo')


def supervise_stop(backend, reason):
    with backend.lock:
        backend.request_safe_interrupt(reason)
    end = time.monotonic() + 60
    while time.monotonic() < end:
        with backend.lock:
            if backend.mission_status().safe_interrupt_confirmed:
                return True
            if not backend.link_valid():
                return False
        time.sleep(.1)
    return False


def run_square(backend, profile, config, cancelled, cancel_after=None):
    controller = MissionController(profile, config, backend, backend.clock)
    records = []
    start = time.monotonic()
    cpu_started = time.process_time()
    with backend.lock:
        controller.start()
    due = start
    while not controller.terminal:
        with backend.lock:
            if cancelled[0] or (cancel_after is not None and time.monotonic()-start >= cancel_after):
                controller.cancel('operator_interrupt')
            if backend.failure or backend.transport.error:
                controller.backend_failed(backend.failure or backend.transport.error)
            record = controller.tick()
            if record:
                records.append(record)
        due += 1 / config.monitoring_frequency_hz
        time.sleep(max(0, due-time.monotonic()))
    if not backend.mission_status().landed:
        supervise_stop(backend, 'terminal_mission')
    else:
        # Auto-disarm is supervised separately from the mission's contact criterion.
        end = time.monotonic() + 10
        while time.monotonic() < end and backend.messages['status'].arming_state != 1:
            time.sleep(.1)
    monitors = controller.hover_monitors
    return MissionRun(profile.profile, profile.profile_type, controller.phase.value,
        time.monotonic()-start, time.process_time()-cpu_started, tuple(controller.visited),
        tuple(controller.hovers.items()), sum(h.resets for h in monitors),
        max((h.maximum_horizontal_error_m for h in monitors if h.maximum_horizontal_error_m is not None), default=None),
        max((h.maximum_vertical_error_m for h in monitors if h.maximum_vertical_error_m is not None), default=None),
        controller.return_confirmed, controller.landing_confirmed, controller.precontact_vertical_velocity_mps,
        tuple(controller.failures), tuple(records), tuple(controller.events), (), None,
        {'profile': asdict(profile), 'mission': asdict(config), 'backend': 'px4_sitl'})


def run_smoke(backend, altitude, verification, cancelled):
    target, origin = Position3D(0, 0, altitude), Position3D(0, 0, 0)
    segment = TrajectorySegment('smoke_takeoff', SegmentKind.TAKEOFF, origin, target, 12)
    hover = ContinuousHover()
    guard = TelemetryGuard(.25, verification.maximum_sample_gap_s)
    phase = 'TAKEOFF'
    started = entered = time.monotonic()
    cpu_started = time.process_time()
    records = []
    result = 'FAILED'
    faults = []
    landed = False
    outcome = backend.request_takeoff(altitude)
    if outcome.status.value not in ('accepted', 'completed'):
        raise RuntimeError(outcome.detail)
    due = started
    while time.monotonic()-started < 100:
        with backend.lock:
            now = backend.clock.now()
            if cancelled[0] or backend.failure or backend.transport.error:
                faults.append('operator_interrupt' if cancelled[0] else backend.failure or backend.transport.error)
                break
            telemetry = backend.read_telemetry()
            observation = guard.check(telemetry, now)
            if not observation.valid:
                hover.reset()
                faults.append(observation.reason)
                break
            conditions = tolerance_check(telemetry, origin if phase == 'LANDING' else target, verification)
            elapsed = time.monotonic() - entered
            if phase == 'TAKEOFF' and elapsed >= 12 and conditions.within:
                phase, entered = 'HOVER', time.monotonic()
                backend.event('smoke_arrival_confirmed')
            if phase == 'HOVER':
                hover.update(observation, conditions)
                if hover.duration_s >= 3:
                    backend.event('smoke_hover_complete', continuous_s=hover.duration_s)
                    phase, entered = 'LANDING', time.monotonic()
                    segment = TrajectorySegment('smoke_land', SegmentKind.LAND, target, origin, 30)
                    backend.request_land()
            elapsed = time.monotonic() - entered
            if phase == 'HOVER':
                reference = backend.hold(target)
            else:
                p, v, a = segment.evaluate(min(elapsed, segment.duration_s))
                reference = TrajectorySample(now, segment.segment_id, segment.kind, p, v, a)
            outcome = backend.send_reference(reference)
            if outcome.status.value not in ('accepted', 'completed'):
                faults.append(outcome.detail)
                break
            status = backend.mission_status()
            records.append(MissionSample(now.seconds, phase, 'SMOKE', reference, telemetry,
                observation, conditions, hover.duration_s if phase == 'HOVER' else 0, status, ()))
            if (phase == 'LANDING' and status.landed and backend.airborne_seen
                    and backend.fresh('status', 1.5) and backend.messages['status'].arming_state == 1):
                landed = True
                result = 'COMPLETED'
                backend.event('smoke_landed_disarmed')
                break
            if phase == 'TAKEOFF' and elapsed > 30:
                faults.append('takeoff_timeout')
                break
        due += .1
        time.sleep(max(0, due-time.monotonic()))
    if result != 'COMPLETED':
        faults = faults or ['smoke_timeout']
        confirmed = supervise_stop(backend, faults[-1])
        if cancelled[0] and confirmed:
            result = 'ABORTED'
    return MissionRun(f'PX4-smoke-{altitude:g}m', 'smoke_not_academic', result,
        time.monotonic()-started, time.process_time()-cpu_started, (), (('SMOKE', hover.duration_s),),
        hover.resets, hover.maximum_horizontal_error_m, hover.maximum_vertical_error_m,
        False, landed, backend.precontact_velocity, tuple(faults), tuple(records), (), (), None,
        {'target_altitude_m': altitude, 'hover_required_s': 3, 'verification': asdict(verification)})


def run_cli(args):
    is_flight = args.command != 'diagnose'
    if is_flight and not args.allow_sitl_flight:
        raise ValueError('--allow-sitl-flight obrigatório')
    if args.command == 'px4-smoke':
        finite_number(args.altitude, 'altitude', minimum=.3)
        if args.altitude > 2:
            raise ValueError('smoke limitado a 2 m')
    profile = None
    if args.command == 'mission':
        profile = load_square_config(args.config)
        if args.cancel_after is not None:
            finite_number(args.cancel_after, 'cancel_after', minimum=0)
        config = load_mission_config(args.mission_config) if args.mission_config else MissionConfig()
    environment = inspect_sitl()
    transport = RosTransport()
    backend = PX4Backend(transport, authorized=is_flight, sitl_evidence=environment)
    cancelled = [False]
    previous_handlers = {}
    output = args.output or ('logs/px4_mission.csv' if is_flight else 'logs/px4_diagnose.json')
    run = None
    error = None
    try:
        transport.discover()
        backend.connect()
        transport.start(backend.service)
        observe(backend, 5)
        if not is_flight:
            evidence = report(backend, transport, environment)
            write_json(output, evidence)
            print(json.dumps(clean_json(evidence), ensure_ascii=False, indent=2))
            return 0 if backend.link_valid() else 1
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[sig] = signal.signal(sig, lambda *_: cancelled.__setitem__(0, True))
        prepare(backend, cancelled)
        if args.command == 'px4-smoke':
            # Apenas tolerâncias; geometria/permanências acadêmicas não são modificadas.
            defaults = Path(__file__).resolve().parents[4] / 'configs/square_dev.yaml'
            verification = load_square_config(defaults).verification
            run = run_smoke(backend, args.altitude, verification, cancelled)
        else:
            run = run_square(backend, profile, config, cancelled, args.cancel_after)
    except (Exception, KeyboardInterrupt) as exc:
        error = str(exc) or 'operator_interrupt'
        backend.event('execution_error', reason=error)
        if backend.stage not in ('IDLE', 'CLOSED'):
            supervise_stop(backend, error)
    finally:
        for sig, previous in previous_handlers.items():
            signal.signal(sig, previous)
        with backend.lock:
            evidence = report(backend, transport, environment)
            raw_records = tuple(backend.raw)
            backend.disconnect()
        transport.close()
        if not is_flight and error:
            evidence["execution_error"] = error
            write_json(output, evidence)
        if is_flight:
            evidence['execution_error'] = error
            evidence['result'] = run.result if run else 'NOT_STARTED'
            if run:
                write_mission_csv(output, run, evidence='px4_sitl_observed')
                evidence['maximum_altitude_m'] = max((s.observed.position.value.z for s in run.samples
                    if s.observed and s.observed.position.value), default=None)
                evidence['hover_seconds'] = dict(run.hovers)
                evidence['maximum_hover_horizontal_error_m'] = run.maximum_hover_horizontal_error_m
                evidence['maximum_hover_vertical_error_m'] = run.maximum_hover_vertical_error_m
            write_json(str(output)+'.px4.json', evidence)
            raw_path = Path(str(output)+'.telemetry.jsonl')
            raw_path.parent.mkdir(parents=True, exist_ok=True)
            with raw_path.open('w') as stream:
                for row in raw_records:
                    stream.write(json.dumps(clean_json(row), allow_nan=False)+'\n')
    print(json.dumps(clean_json(evidence), ensure_ascii=False, indent=2))
    if error:
        print(f'Execução bloqueada/falhou: {error}')
        return 1
    return 0 if run.result == 'COMPLETED' and evidence['final_disarmed'] else 130 if run.result == 'ABORTED' else 1
