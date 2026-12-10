"""Extensão mínima do DroneBackend para referências e evidência de pouso."""
from dataclasses import dataclass
from typing import Protocol, runtime_checkable
from p2_drone.core.interfaces import DroneBackend
from p2_drone.core.types import CommandResult, Timestamp, finite_number
from p2_drone.trajectory import TrajectorySample


@dataclass(frozen=True)
class BackendStatus:
    timestamp: Timestamp
    reference_frame: str | None = None
    height_reference: str | None = None
    landed: bool | None = None
    contact: bool | None = None
    contact_timestamp: Timestamp | None = None
    precontact_vertical_velocity_mps: float | None = None
    safe_interrupt_confirmed: bool | None = None
    evidence_source: str = 'unavailable'

    def __post_init__(self):
        if not isinstance(self.timestamp, Timestamp):
            raise ValueError('BackendStatus requer Timestamp')
        for name in ('landed', 'contact', 'safe_interrupt_confirmed'):
            if getattr(self, name) is not None and type(getattr(self, name)) is not bool:
                raise ValueError(f'{name} deve ser booleano ou None')
        if self.contact_timestamp is not None and not isinstance(self.contact_timestamp, Timestamp):
            raise ValueError('contact_timestamp deve ser Timestamp ou None')
        if self.precontact_vertical_velocity_mps is not None:
            finite_number(self.precontact_vertical_velocity_mps, 'precontact_vertical_velocity_mps')


@runtime_checkable
class MissionBackend(DroneBackend, Protocol):
    """Referências no relógio/referencial local Z positivo para cima do consumidor; ACK não confirma chegada.

    O adaptador deve normalizar timestamps e declarar contato/pouso disponíveis.
    Não há método de leitura de ground truth nesta porta.
    """
    def send_reference(self, reference: TrajectorySample) -> CommandResult: ...
    def mission_status(self) -> BackendStatus: ...
