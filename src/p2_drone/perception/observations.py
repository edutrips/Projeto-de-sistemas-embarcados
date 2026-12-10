"""Transport-independent observation contract. Scores are geometric heuristics."""
from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class BalloonObservation:
    image_stamp_s: float
    received_monotonic_s: float
    processed_monotonic_s: float
    detection_id: str  # Frame-local only; never a persistent balloon identity.
    color: str
    center_px: tuple[float, float]
    bbox_xywh_px: tuple[int, int, int, int]
    apparent_diameter_px: float
    area_px: float
    circularity: float
    geometric_quality: float
    valid: bool
    invalid_reasons: tuple[str, ...]
    position_optical_m: tuple[float, float, float] | None = None
    position_body_flu_m: tuple[float, float, float] | None = None
    bearing_optical_rad: tuple[float, float] | None = None
    camera_center_distance_m: float | None = None
    camera_surface_distance_m: float | None = None
    center_distance_interval_m: tuple[float, float] | None = None
    position_error_bound_m: float | None = None
    clearance_proxy_m: float | None = None
    clearance_proxy_interval_m: tuple[float, float] | None = None
    clearance_certified: bool = False
    uncertainty_model: str = 'engineering bounds under sphere/diameter/pixel assumptions; not calibrated probability'

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class FrameObservations:
    sequence: int
    image_stamp_s: float | None
    received_monotonic_s: float
    processed_monotonic_s: float
    valid_frame: bool
    reasons: tuple[str, ...]
    observations: tuple[BalloonObservation, ...] = ()
    discarded_components: int = 0

    def to_dict(self):
        return asdict(self)
