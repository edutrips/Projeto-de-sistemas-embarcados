"""Strict Q2 mission settings. No target coordinates or runtime safety bypasses."""
from dataclasses import dataclass,fields,replace
from pathlib import Path
import yaml
from p2_drone.core.config import _UniqueSafeLoader
from p2_drone.core.types import finite_number


@dataclass(frozen=True)
class TrackingConfig:
    max_age_s: float = .25
    max_gap_s: float = .20
    pose_skew_s: float = .04
    association_gate_m: float = .45
    ambiguity_margin_m: float = .12
    minimum_quality: float = .70
    maximum_uncertainty_m: float = .50
    confirmations: int = 3
    position_alpha: float = .60


@dataclass(frozen=True)
class ControlConfig:
    camera_translation_body_m: tuple = (.12,.03,.242)
    range_gain: float = .50
    altitude_gain: float = .70
    yaw_gain: float = .90
    max_speed_mps: float = .18
    max_vertical_speed_mps: float = .12
    max_acceleration_mps2: float = .30
    max_yaw_rate_rps: float = .25
    max_yaw_acceleration_rps2: float = .50
    max_step_m: float = .04
    horizon_s: float = .10
    alignment_angle_rad: float = .06
    alignment_vertical_m: float = .06
    alignment_duration_s: float = .50
    hover_speed_mps: float = .08
    minimum_safe_clearance_m: float = .55
    obstacle_margin_m: float = .15
    drone_enclosing_radius_m: float = .60
    balloon_radius_m: float = .25


@dataclass(frozen=True)
class Limits:
    lower_m: tuple = (-4.,-4.,0.)
    upper_m: tuple = (4.,4.,2.5)
    altitude_m: float = 1.2
    minimum_airborne_altitude_m: float = .5
    maximum_displacement_m: float = 4.
    search_yaw_rate_rps: float = .22
    maximum_search_rotation_rad: float = 7.
    retreat_distance_m: float = .45
    preflight_timeout_s: float = 5.
    telemetry_max_age_s: float = .25
    telemetry_failure_s: float = 1.
    search_timeout_s: float = 40.
    approach_timeout_s: float = 60.
    hold_timeout_s: float = 180.
    recovery_timeout_s: float = 3.
    global_timeout_s: float = 600.
    takeoff_timeout_s: float = 25.
    landing_timeout_s: float = 65.
    maximum_tilt_rad: float = .20
    minimum_battery_fraction: float = .20
    takeoff_z_margin_m: float = .03


@dataclass(frozen=True)
class Profile:
    name: str
    clearance_min_m: float
    clearance_max_m: float
    clearance_target_m: float
    hold_s: float

    def __post_init__(self):
        for key in ('clearance_min_m','clearance_max_m','clearance_target_m','hold_s'):
            finite_number(getattr(self,key),key,minimum=0)
        if not self.clearance_min_m<self.clearance_target_m<self.clearance_max_m or self.hold_s<=0:
            raise ValueError('invalid clearance band/duration')
        if self.name not in ('development','official'): raise ValueError('unknown profile')
        if self.name=='official' and (self.clearance_min_m!=0 or self.clearance_max_m!=.05 or self.hold_s!=60):
            raise ValueError('official contract is strictly 0 < clearance <= .05 m for 60 s')


OFFICIAL_FLIGHT_BLOCKERS=(
    'complete_external_envelope_unvalidated','independent_clearance_reference_unvalidated',
    'close_range_uncertainty_unvalidated','target_visibility_at_5cm_unvalidated',
    'control_errors_and_latency_unvalidated','contact_avoidance_margin_unvalidated')


@dataclass(frozen=True)
class BalloonConfig:
    colors: tuple
    target_count: int
    control_hz: float
    tracking: TrackingConfig
    control: ControlConfig
    limits: Limits
    profile: Profile

    def __post_init__(self):
        if not self.colors or len(set(self.colors))!=len(self.colors) or not set(self.colors)<={'red','green','blue'}:
            raise ValueError('invalid target colors')
        if type(self.target_count) is not int or not 1<=self.target_count<=20: raise ValueError('invalid target count')
        if not 5<=finite_number(self.control_hz,'control_hz')<=100: raise ValueError('invalid control rate')
        for obj in (self.tracking,self.control,self.limits):
            for f in fields(obj):
                if f.name in ('lower_m','upper_m','camera_translation_body_m'): continue
                if finite_number(getattr(obj,f.name),f.name)<=0: raise ValueError('limits must be positive')
        if type(self.tracking.confirmations) is not int or self.tracking.confirmations<2: raise ValueError('confirmation count')
        if not 0<self.tracking.minimum_quality<=1 or not 0<self.tracking.position_alpha<=1:
            raise ValueError('quality/alpha out of bounds')
        if len(self.control.camera_translation_body_m)!=3: raise ValueError('camera translation shape')
        for v in self.control.camera_translation_body_m: finite_number(v,'camera translation')
        if self.tracking.ambiguity_margin_m>=self.tracking.association_gate_m: raise ValueError('association margin')
        if self.control.horizon_s<1/self.control_hz or self.tracking.max_gap_s<1/self.control_hz:
            raise ValueError('rates inconsistent')
        lo,hi=self.limits.lower_m,self.limits.upper_m
        if len(lo)!=3 or len(hi)!=3 or any(finite_number(a,'lower')>=finite_number(b,'upper') for a,b in zip(lo,hi)):
            raise ValueError('invalid flight volume')
        if not 0<=lo[2]<self.limits.minimum_airborne_altitude_m<self.limits.altitude_m<hi[2]: raise ValueError('invalid altitude bounds')
        if self.profile.name=='development' and self.profile.clearance_min_m<self.control.minimum_safe_clearance_m:
            raise ValueError('development band crosses minimum safety clearance')
        if not .03<=self.limits.takeoff_z_margin_m<=.10:
            raise ValueError('takeoff Z margin must be within .03 to .10 m')
        if self.profile.name=='official' and self.limits.takeoff_z_margin_m!=.03:
            raise ValueError('takeoff Z relaxation is development only')


def _strict(cls,data):
    if cls is Limits and isinstance(data,dict):
        data=dict(takeoff_z_margin_m=.03,**data) if 'takeoff_z_margin_m' not in data else data
    if not isinstance(data,dict) or set(data)!={f.name for f in fields(cls)}: raise ValueError(f'unknown/missing {cls.__name__} fields')
    return cls(**data)


def load_config(path,profile='development',hold_s=None):
    data=yaml.load(Path(path).read_text(),Loader=_UniqueSafeLoader)
    if not isinstance(data,dict) or set(data)!={'schema_version','colors','target_count','control_hz','tracking','control','limits','profiles'} or type(data['schema_version']) is not int or data['schema_version']!=1:
        raise ValueError('unknown/missing mission fields; target coordinates forbidden')
    if set(data['profiles'])!={'development','official'}: raise ValueError('both profiles required')
    profiles={name:_strict(Profile,dict(name=name,**value)) for name,value in data['profiles'].items()}
    active=profiles[profile]
    if hold_s is not None:
        if profile!='development': raise ValueError('official duration cannot be overridden')
        active=replace(active,hold_s=finite_number(hold_s,'hold_s',minimum=.1))
    return BalloonConfig(tuple(data['colors']),data['target_count'],data['control_hz'],
        _strict(TrackingConfig,data['tracking']),_strict(ControlConfig,data['control']),_strict(Limits,data['limits']),active)
