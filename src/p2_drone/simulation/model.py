"""Controlador de referência e planta cinemática Euler/trapézio.

O controlador recebe exclusivamente posição/velocidade observadas. A planta usa
o estado interno verdadeiro apenas para integrar e aplicar limites do atuador.
"""

from dataclasses import dataclass
from enum import Enum
from math import hypot

from p2_drone.core.types import (
    ConnectionState,
    DataQuality,
    Measurement,
    Position3D,
    Telemetry,
    Timestamp,
    Velocity3D,
    finite_number,
    require_type,
)
from p2_drone.simulation.config import SimulationConfig
from p2_drone.trajectory import Acceleration3D, TrajectorySample


@dataclass(frozen=True)
class KinematicState:
    """Estado verdadeiro interno do modelo; tempo em segundos de simulação."""

    time_s: float
    position: Position3D
    velocity: Velocity3D
    acceleration: Acceleration3D

    def __post_init__(self) -> None:
        finite_number(self.time_s, "time_s", minimum=0)
        require_type(self.position, Position3D, "position")
        require_type(self.velocity, Velocity3D, "velocity")
        require_type(self.acceleration, Acceleration3D, "acceleration")
        if self.position.z < 0:
            raise ValueError("estado verdadeiro não pode ficar abaixo do solo")


class GroundContact(Enum):
    NONE = "none"
    IMPACT = "impact"
    RESTING_CONSTRAINT = "resting_constraint"


@dataclass(frozen=True)
class ModelStep:
    state: KinematicState
    applied_acceleration: Acceleration3D
    ground_contact: GroundContact
    precontact_vertical_velocity_mps: float | None = None


class KinematicModel:
    """Lei de acompanhamento P e integração cinemática sem aerodinâmica."""

    @staticmethod
    def _limit_horizontal(velocity: Velocity3D, maximum: float) -> tuple[float, float]:
        speed = hypot(velocity.x, velocity.y)
        if speed <= maximum:
            return velocity.x, velocity.y
        scale = maximum / speed
        return velocity.x * scale, velocity.y * scale

    @staticmethod
    def _limit_acceleration(acceleration: Acceleration3D, maximum: float) -> Acceleration3D:
        magnitude = hypot(acceleration.x, acceleration.y, acceleration.z)
        if magnitude <= maximum:
            return acceleration
        scale = maximum / magnitude
        return Acceleration3D(acceleration.x * scale, acceleration.y * scale,
                              acceleration.z * scale)

    @classmethod
    def command_acceleration(
        cls,
        observed: Telemetry,
        reference: TrajectorySample,
        dt: float,
        config: SimulationConfig,
    ) -> Acceleration3D:
        """Calcula o pedido usando apenas telemetria observada e referência."""
        require_type(observed, Telemetry, "observed")
        require_type(reference, TrajectorySample, "reference")
        step = finite_number(dt, "dt", minimum=0)
        if step <= 0:
            raise ValueError("dt deve ser positivo")
        if observed.position.quality is not DataQuality.VALID or observed.position.value is None:
            raise ValueError("posição observada indisponível ou inválida para controle")
        if observed.velocity.quality is not DataQuality.VALID or observed.velocity.value is None:
            raise ValueError("velocidade observada indisponível ou inválida para controle")

        position = observed.position.value
        measured_velocity = observed.velocity.value
        desired = Velocity3D(
            reference.velocity.x + config.position_gain_per_s * (reference.position.x - position.x),
            reference.velocity.y + config.position_gain_per_s * (reference.position.y - position.y),
            reference.velocity.z + config.position_gain_per_s * (reference.position.z - position.z),
        )
        vx, vy = cls._limit_horizontal(desired, config.max_horizontal_speed_mps)
        vz = max(-config.max_vertical_speed_mps,
                 min(config.max_vertical_speed_mps, desired.z))
        requested = Acceleration3D(
            (vx - measured_velocity.x) / step,
            (vy - measured_velocity.y) / step,
            (vz - measured_velocity.z) / step,
        )
        return cls._limit_acceleration(requested, config.max_acceleration_mps2)

    @staticmethod
    def _velocity_feasible(velocity: Velocity3D, config: SimulationConfig) -> bool:
        return (
            hypot(velocity.x, velocity.y) <= config.max_horizontal_speed_mps + 1e-12
            and abs(velocity.z) <= config.max_vertical_speed_mps + 1e-12
        )

    @classmethod
    def integrate(
        cls,
        state: KinematicState,
        command_acceleration: Acceleration3D,
        disturbance_acceleration: Acceleration3D,
        dt: float,
        config: SimulationConfig,
    ) -> ModelStep:
        """Atualiza v por Euler e p pelo trapézio, com saturações explícitas."""
        require_type(state, KinematicState, "state")
        require_type(command_acceleration, Acceleration3D, "command_acceleration")
        require_type(disturbance_acceleration, Acceleration3D, "disturbance_acceleration")
        step = finite_number(dt, "dt", minimum=0)
        if step <= 0:
            raise ValueError("dt deve ser positivo")

        total_acceleration = cls._limit_acceleration(
            Acceleration3D(
                command_acceleration.x + disturbance_acceleration.x,
                command_acceleration.y + disturbance_acceleration.y,
                command_acceleration.z + disturbance_acceleration.z,
            ),
            config.max_acceleration_mps2,
        )
        # Escale o vetor de aceleração solicitado para que a integração Euler
        # permaneça simultaneamente dentro dos limites horizontal e vertical.
        current = state.velocity

        def velocity_at(scale: float) -> Velocity3D:
            return Velocity3D(
                current.x + total_acceleration.x * step * scale,
                current.y + total_acceleration.y * step * scale,
                current.z + total_acceleration.z * step * scale,
            )

        if not cls._velocity_feasible(velocity_at(1.0), config):
            low, high = 0.0, 1.0
            for _ in range(60):
                middle = (low + high) / 2
                if cls._velocity_feasible(velocity_at(middle), config):
                    low = middle
                else:
                    high = middle
            applied = Acceleration3D(total_acceleration.x * low,
                                      total_acceleration.y * low,
                                      total_acceleration.z * low)
        else:
            applied = total_acceleration

        next_velocity = Velocity3D(
            current.x + applied.x * step,
            current.y + applied.y * step,
            current.z + applied.z * step,
        )
        old_position = state.position
        next_x = old_position.x + (current.x + next_velocity.x) * step / 2
        next_y = old_position.y + (current.y + next_velocity.y) * step / 2
        unconstrained_z = old_position.z + (current.z + next_velocity.z) * step / 2
        contact = GroundContact.NONE
        precontact_velocity = None
        next_z = unconstrained_z
        if unconstrained_z < 0 or (unconstrained_z == 0 and next_velocity.z < 0):
            precontact_velocity = next_velocity.z
            next_z = 0.0
            next_velocity = Velocity3D(next_velocity.x, next_velocity.y, 0.0)
            contact = (GroundContact.IMPACT if old_position.z > 0
                       else GroundContact.RESTING_CONSTRAINT)

        next_state = KinematicState(
            time_s=state.time_s + step,
            position=Position3D(next_x, next_y, next_z),
            velocity=next_velocity,
            # Contato discreto é registrado à parte; este campo registra a
            # aceleração limitada aplicada antes da restrição do plano do solo.
            acceleration=applied,
        )
        return ModelStep(next_state, applied, contact, precontact_velocity)
