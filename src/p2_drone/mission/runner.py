"""Agendador cinemático e registros; ground truth fica fora do controlador."""
import csv
import json
from dataclasses import asdict, dataclass, fields as dataclass_fields
from pathlib import Path
from time import perf_counter
from p2_drone.core.types import finite_number
from p2_drone.mission.config import MissionConfig
from p2_drone.mission.controller import MissionController
from p2_drone.simulation.backend import KinematicBackend


@dataclass(frozen=True)
class MissionRun:
    profile_id: str
    profile_type: str
    result: str
    duration_s: float
    computation_time_s: float
    visited: tuple[str, ...]
    hovers: tuple[tuple[str, float], ...]
    hover_resets: int
    maximum_hover_horizontal_error_m: float | None
    maximum_hover_vertical_error_m: float | None
    return_confirmed: bool
    landing_confirmed: bool
    precontact_vertical_velocity_mps: float | None
    failures: tuple[str, ...]
    samples: tuple
    events: tuple
    truth_samples: tuple
    seed: int
    parameters: dict


def run_kinematic_mission(profile, simulation_config, config: MissionConfig | None = None,
                          *, backend=None, cancel_after_s: float | None = None):
    config = config if config is not None else MissionConfig()
    if cancel_after_s is not None:
        finite_number(cancel_after_s, 'cancel_after_s', minimum=0)
    backend = backend if backend is not None else KinematicBackend(simulation_config)
    controller = MissionController(profile, config, backend, backend.clock)
    started = perf_counter()
    start_time = backend.clock.now().seconds
    controller.start()
    records, truths = [], []
    index = 0
    while not controller.terminal:
        if cancel_after_s is not None and backend.clock.now().seconds - start_time >= cancel_after_s:
            controller.cancel()
        try:
            record = controller.tick()
            if record is not None:
                records.append(record)
                truths.append(backend.diagnostic_state())
            if controller.terminal:
                break
            index += 1
            next_time = start_time + index / config.monitoring_frequency_hz
            backend.advance(max(0, next_time - backend.clock.now().seconds))
        except KeyboardInterrupt:
            controller.cancel('operator_keyboard_interrupt')
        except (RuntimeError, ValueError, OSError) as exc:
            controller.backend_failed(str(exc))
            # A broken plant must not prevent deterministic timeout of abort ACK.
            target = start_time + (index + 1) / config.monitoring_frequency_hz
            backend.clock.advance(max(1 / config.monitoring_frequency_hz,
                                      target - backend.clock.now().seconds))
    monitors = controller.hover_monitors
    faults = tuple(dict.fromkeys(event.code for event in controller.events if event.category == 'fault'))
    return MissionRun(profile.profile, profile.profile_type, controller.phase.value,
        backend.clock.now().seconds - start_time, perf_counter() - started,
        tuple(controller.visited), tuple(controller.hovers.items()), sum(h.resets for h in monitors),
        max((h.maximum_horizontal_error_m for h in monitors if h.maximum_horizontal_error_m is not None), default=None),
        max((h.maximum_vertical_error_m for h in monitors if h.maximum_vertical_error_m is not None), default=None),
        controller.return_confirmed, controller.landing_confirmed,
        controller.precontact_vertical_velocity_mps, faults, tuple(records),
        tuple(controller.events), tuple(truths), simulation_config.perturbations.seed,
        {'profile': asdict(profile), 'mission': asdict(config), 'simulation': asdict(simulation_config)})


def write_mission_csv(path: str | Path, run: MissionRun, *, evidence='kinematic_observed'):
    """CSV principal observado; dois sidecars para eventos e avaliação independente."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = ['profile_id', 'profile_type', 'evidence', 'timestamp_s', 'state', 'vertex',
              'segment_id', 'telemetry_valid', 'telemetry_age_s', 'telemetry_reason',
              'horizontal_error_m', 'vertical_error_m', 'speed_3d_mps', 'within_tolerance',
              'continuous_hover_s', 'contact', 'landed', 'precontact_vertical_velocity_mps',
              'contact_timestamp_s', 'backend_evidence_source', 'source_timestamp_s', 'clock_id',
              'result', 'events']
    fields += [f'{prefix}_{axis}_{unit}' for prefix, unit in
               [('reference', 'm'), ('observed', 'm'), ('observed_v', 'mps')] for axis in 'xyz']
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for sample in run.samples:
            observation, conditions, status = sample.observation, sample.conditions, sample.status
            row = dict(profile_id=run.profile_id, profile_type=run.profile_type,
                evidence=evidence, timestamp_s=f'{sample.timestamp_s:.12g}',
                state=sample.state, vertex=sample.vertex,
                segment_id=sample.reference.segment_id if sample.reference else '',
                telemetry_valid=observation.valid if observation else False,
                telemetry_age_s=observation.age_s if observation else None,
                telemetry_reason=observation.reason if observation else 'backend_unavailable',
                horizontal_error_m=conditions.horizontal_error_m if conditions else None,
                vertical_error_m=conditions.vertical_error_m if conditions else None,
                speed_3d_mps=conditions.speed_mps if conditions else None,
                within_tolerance=conditions.within if conditions else None,
                continuous_hover_s=sample.hover_duration_s,
                contact=status.contact if status else None, landed=status.landed if status else None,
                precontact_vertical_velocity_mps=status.precontact_vertical_velocity_mps if status else None,
                contact_timestamp_s=status.contact_timestamp.seconds if status and status.contact_timestamp else None,
                backend_evidence_source=status.evidence_source if status else 'unavailable',
                source_timestamp_s=sample.observed.source_timestamp.seconds if sample.observed and sample.observed.source_timestamp else None,
                clock_id=sample.observed.received_at.clock_id if sample.observed else None,
                result=run.result if sample is run.samples[-1] else '',
                events=' | '.join(f'{e.category}:{e.code}:{e.detail}' for e in sample.events))
            vectors = [('reference', sample.reference.position if sample.reference else None, 'm'),
                       ('observed', sample.observed.position.value if sample.observed else None, 'm'),
                       ('observed_v', sample.observed.velocity.value if sample.observed else None, 'mps')]
            for prefix, vector, unit in vectors:
                for axis in 'xyz':
                    row[f'{prefix}_{axis}_{unit}'] = getattr(vector, axis) if vector is not None else None
            writer.writerow(row)
    with Path(str(path) + '.events.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['timestamp_s', 'category', 'code', 'previous_state', 'state', 'vertex', 'detail'])
        for event in run.events:
            writer.writerow([event.timestamp_s, event.category, event.code, event.previous_state,
                             event.state, event.vertex, event.detail])
    with Path(str(path) + '.truth.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['profile_id', 'evidence', 'timestamp_s', 'x_m', 'y_m', 'z_m',
                         'vx_mps', 'vy_mps', 'vz_mps', 'ax_mps2', 'ay_mps2', 'az_mps2'])
        for state in run.truth_samples:
            writer.writerow([run.profile_id, 'ground_truth_evaluation_only', state.time_s,
                             state.position.x, state.position.y, state.position.z,
                             state.velocity.x, state.velocity.y, state.velocity.z,
                             state.acceleration.x, state.acceleration.y, state.acceleration.z])
    summary = {field.name: getattr(run, field.name) for field in dataclass_fields(run)
               if field.name not in ('samples', 'events', 'truth_samples')}
    with Path(str(path) + '.summary.json').open('w', encoding='utf-8') as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
