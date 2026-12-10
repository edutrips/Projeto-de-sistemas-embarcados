"""Execução acelerada por relógio lógico, observações e métricas do ground truth."""

from dataclasses import dataclass, replace
from math import ceil, hypot, sqrt
from random import Random
from time import perf_counter

from p2_drone.core.clock import ManualClock
from p2_drone.core.types import (
    ConnectionState,
    DataQuality,
    FlightState,
    Measurement,
    Position3D,
    Telemetry,
    Timestamp,
    Velocity3D,
    finite_number,
    require_type,
)
from p2_drone.simulation.config import SimulationConfig
from p2_drone.simulation.model import (
    GroundContact,
    KinematicModel,
    KinematicState,
)
from p2_drone.trajectory import Acceleration3D, TrajectoryPlan, TrajectorySample


@dataclass(frozen=True)
class SimulationFrame:
    """Uma amostra de avaliação; somente `observed` cruza a interface de controle."""

    profile_id: str
    simulation_time_s: float
    reference: TrajectorySample
    true_state: KinematicState
    observed: Telemetry
    ground_contact: GroundContact = GroundContact.NONE

    def __post_init__(self) -> None:
        if not self.profile_id:
            raise ValueError("profile_id obrigatório")
        finite_number(self.simulation_time_s, "simulation_time_s", minimum=0)
        require_type(self.true_state, KinematicState, "true_state")
        require_type(self.observed, Telemetry, "observed")
        require_type(self.ground_contact, GroundContact, "ground_contact")
        if self.observed.received_at.seconds != self.simulation_time_s:
            raise ValueError("timestamp da telemetria deve coincidir com o tempo lógico")

    @property
    def horizontal_error_m(self) -> float:
        return hypot(self.reference.position.x - self.true_state.position.x,
                     self.reference.position.y - self.true_state.position.y)

    @property
    def vertical_error_m(self) -> float:
        return abs(self.reference.position.z - self.true_state.position.z)

    @property
    def position_error_m(self) -> float:
        return hypot(self.horizontal_error_m, self.vertical_error_m)


@dataclass(frozen=True)
class SimulationMetrics:
    source: str
    position_rmse_m: float
    maximum_horizontal_error_m: float
    maximum_vertical_error_m: float
    maximum_horizontal_speed_mps: float
    maximum_vertical_speed_mps: float
    maximum_acceleration_mps2: float
    final_position_error_m: float
    ground_contact_events: int


@dataclass(frozen=True)
class SimulationRun:
    profile_id: str
    profile_type: str
    simulated_duration_s: float
    computation_time_s: float
    samples: tuple[SimulationFrame, ...]
    metrics: SimulationMetrics
    seed: int
    perturbations_enabled: bool


def _observe(state: KinematicState, clock_id: str, rng: Random,
             config: SimulationConfig) -> Telemetry:
    perturbations = config.perturbations
    position_sigma = perturbations.position_noise_std_m if perturbations.enabled else 0.0
    velocity_sigma = perturbations.velocity_noise_std_mps if perturbations.enabled else 0.0
    observed_position = Position3D(
        state.position.x + rng.gauss(0.0, position_sigma),
        state.position.y + rng.gauss(0.0, position_sigma),
        state.position.z + rng.gauss(0.0, position_sigma),
    )
    observed_velocity = Velocity3D(
        state.velocity.x + rng.gauss(0.0, velocity_sigma),
        state.velocity.y + rng.gauss(0.0, velocity_sigma),
        state.velocity.z + rng.gauss(0.0, velocity_sigma),
    )
    timestamp = Timestamp(state.time_s, clock_id)
    return Telemetry(
        received_at=timestamp,
        source_timestamp=timestamp,
        position=Measurement(observed_position, DataQuality.VALID),
        velocity=Measurement(observed_velocity, DataQuality.VALID),
        # O simulador não representa yaw nem estado de voo de uma aeronave real.
        connection=ConnectionState.CONNECTED,
        flight_state=FlightState.UNKNOWN,
    )


def _metrics(samples: tuple[SimulationFrame, ...], *, maximum_horizontal_speed: float,
             maximum_vertical_speed: float, maximum_acceleration: float,
             contact_events: int) -> SimulationMetrics:
    errors = [frame.position_error_m for frame in samples]
    squared_error_mean = sum(error * error for error in errors) / len(errors)
    return SimulationMetrics(
        source="ground_truth",
        position_rmse_m=sqrt(squared_error_mean),
        maximum_horizontal_error_m=max(frame.horizontal_error_m for frame in samples),
        maximum_vertical_error_m=max(frame.vertical_error_m for frame in samples),
        maximum_horizontal_speed_mps=maximum_horizontal_speed,
        maximum_vertical_speed_mps=maximum_vertical_speed,
        maximum_acceleration_mps2=maximum_acceleration,
        final_position_error_m=samples[-1].position_error_m,
        ground_contact_events=contact_events,
    )


def run_simulation(plan: TrajectoryPlan, config: SimulationConfig, *,
                   profile_id: str, profile_type: str) -> SimulationRun:
    """Executa toda a referência sem sleep; tempo computacional é só informativo."""
    require_type(plan, TrajectoryPlan, "plan")
    require_type(config, SimulationConfig, "config")
    if not profile_id:
        raise ValueError("profile_id obrigatório")
    if profile_type not in ("official", "development"):
        raise ValueError("profile_type deve ser official ou development")
    duration = plan.duration_s
    estimated_steps = ceil(duration / config.time_step_s) + ceil(
        duration * config.record_frequency_hz
    ) + 2
    if estimated_steps > 20_000_000:
        raise ValueError("simulação excede 20.000.000 passos/amostras")

    started = perf_counter()
    clock = ManualClock(0.0, clock_id=f"simulation:{profile_id}")
    rng = Random(config.perturbations.seed)
    state = KinematicState(
        time_s=0.0,
        position=config.initial_position_m,
        velocity=config.initial_velocity_mps,
        acceleration=Acceleration3D(0.0, 0.0, 0.0),
    )
    feedback = _observe(state, clock.now().clock_id, rng, config)
    frames: list[SimulationFrame] = [SimulationFrame(
        profile_id=profile_id,
        simulation_time_s=0.0,
        reference=plan.reference_at(0.0),
        true_state=state,
        observed=feedback,
    )]
    sample_index = 1
    next_record_time = sample_index / config.record_frequency_hz
    pending_contact = GroundContact.NONE
    maximum_horizontal_speed = hypot(state.velocity.x, state.velocity.y)
    maximum_vertical_speed = abs(state.velocity.z)
    maximum_acceleration = 0.0
    contact_events = 0

    while state.time_s < duration and not abs(state.time_s - duration) < 1e-12:
        step_target = min(duration, next_record_time)
        remaining = step_target - state.time_s
        if remaining <= 0:
            # Um timestamp de registro já coincidiu com o passo anterior.
            frame_contact = pending_contact
            pending_contact = GroundContact.NONE
            frames.append(SimulationFrame(
                profile_id, state.time_s, plan.reference_at(state.time_s),
                state, feedback, frame_contact,
            ))
            sample_index += 1
            next_record_time = sample_index / config.record_frequency_hz
            continue
        dt = min(config.time_step_s, remaining)
        reference = plan.reference_at(state.time_s)
        command = KinematicModel.command_acceleration(feedback, reference, dt, config)
        disturbance = (config.perturbations.external_acceleration_mps2
                       if config.perturbations.enabled
                       else Acceleration3D(0.0, 0.0, 0.0))
        result = KinematicModel.integrate(state, command, disturbance, dt, config)
        maximum_horizontal_speed = max(
            maximum_horizontal_speed, hypot(result.state.velocity.x, result.state.velocity.y)
        )
        maximum_vertical_speed = max(maximum_vertical_speed, abs(result.state.velocity.z))
        maximum_acceleration = max(
            maximum_acceleration,
            hypot(result.applied_acceleration.x, result.applied_acceleration.y,
                  result.applied_acceleration.z),
        )
        contact_events += result.ground_contact is not GroundContact.NONE
        clock.advance(dt)
        logical_time = clock.now().seconds
        # Snap event timestamps to the exact scheduled boundary, avoiding
        # cumulative floating point drift in records and the final endpoint.
        if abs(logical_time - step_target) <= 1e-12:
            logical_time = step_target
        state = replace(result.state, time_s=logical_time)
        if result.ground_contact is not GroundContact.NONE:
            pending_contact = result.ground_contact
        feedback = _observe(state, clock.now().clock_id, rng, config)

        at_record_time = (logical_time >= next_record_time
                          or abs(logical_time - next_record_time) <= 1e-12)
        at_final_time = logical_time >= duration or abs(logical_time - duration) <= 1e-12
        if at_record_time or at_final_time:
            frame_contact = pending_contact
            pending_contact = GroundContact.NONE
            frames.append(SimulationFrame(
                profile_id=profile_id,
                simulation_time_s=logical_time,
                reference=plan.reference_at(logical_time),
                true_state=state,
                observed=feedback,
                ground_contact=frame_contact,
            ))
            if at_record_time:
                sample_index += 1
                next_record_time = sample_index / config.record_frequency_hz

    frame_tuple = tuple(frames)
    return SimulationRun(
        profile_id=profile_id,
        profile_type=profile_type,
        simulated_duration_s=duration,
        computation_time_s=perf_counter() - started,
        samples=frame_tuple,
        metrics=_metrics(
            frame_tuple, maximum_horizontal_speed=maximum_horizontal_speed,
            maximum_vertical_speed=maximum_vertical_speed,
            maximum_acceleration=maximum_acceleration, contact_events=contact_events,
        ),
        seed=config.perturbations.seed,
        perturbations_enabled=config.perturbations.enabled,
    )
