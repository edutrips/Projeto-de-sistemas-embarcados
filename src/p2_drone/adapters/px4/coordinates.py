"""X=North, Y=East, Z=Up; origem no ponto virtual dos pés em repouso."""
from dataclasses import dataclass
from p2_drone.core.types import Position3D, Velocity3D
from p2_drone.trajectory import Acceleration3D


@dataclass(frozen=True)
class LocalOrigin:
    ned: Position3D
    resets: tuple

    def to_ned(self, position):
        return Position3D(self.ned.x + position.x, self.ned.y + position.y,
                          self.ned.z - position.z)

    def from_ned(self, position):
        return Position3D(position.x - self.ned.x, position.y - self.ned.y,
                          self.ned.z - position.z)

    @staticmethod
    def velocity(vector):
        return Velocity3D(vector.x, vector.y, -vector.z)

    @staticmethod
    def acceleration(vector):
        return Acceleration3D(vector.x, vector.y, -vector.z)


def reset_signature(message):
    return tuple(getattr(message, k) for k in
                 ('xy_reset_counter', 'z_reset_counter', 'vxy_reset_counter',
                  'vz_reset_counter', 'heading_reset_counter', 'ref_timestamp'))
