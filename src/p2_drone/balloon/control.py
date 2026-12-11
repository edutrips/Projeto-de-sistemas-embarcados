"""Bounded proportional visual references, not a competing low-level controller."""
from dataclasses import dataclass
from math import atan2,hypot
from p2_drone.core.types import Position3D,Velocity3D,Yaw,finite_number
from p2_drone.trajectory import Acceleration3D,TrajectorySample,SegmentKind
from .pose import norm,scale,add,sub


@dataclass(frozen=True)
class VisualReference:
    trajectory: TrajectorySample
    heading: Yaw  # PX4 clockwise from North, matching local NEU convention.
    yaw_rate_rps: float | None = None  # Same sign, rad/s; absent explicitly.

    def __post_init__(self):
        if self.yaw_rate_rps is not None:finite_number(self.yaw_rate_rps,'yaw_rate_rps')


def saturate(value,limit): return max(-limit,min(limit,value))


class VisualController:
    def __init__(self,config):
        self.config=config
        self.last_velocity=(0.,0.,0.)
        self.last_yaw_rate=0.

    def stop(self,pose,now):
        # Emergency brake replaces any advancing setpoint immediately. Normal
        # slew limits are subordinate to a vision/safety stop; logged by the FSM.
        self.last_velocity=(0.,0.,0.);self.last_yaw_rate=0.
        return VisualReference(TrajectorySample(now,'q2_brake',SegmentKind.HOVER,pose.position,
            Velocity3D(0,0,0),Acceleration3D(0,0,0),True),Yaw(pose.heading),0.)

    def move(self,pose,body_velocity,yaw_rate,dt,now):
        cfg=self.config
        if not 0<=dt<=.25: raise ValueError('invalid control interval')
        if dt==0:return self.stop(pose,now)
        body=list(body_velocity)
        body[2]=saturate(body[2],cfg.max_vertical_speed_mps)
        length=norm(body)
        speed_limit=min(cfg.max_speed_mps,cfg.max_step_m/cfg.horizon_s)
        if length>speed_limit: body=scale(body,speed_limit/length)
        desired=pose.vector_to_local(body)
        desired=(desired[0],desired[1],saturate(desired[2],cfg.max_vertical_speed_mps))
        delta=sub(desired,self.last_velocity)
        if norm(delta)>cfg.max_acceleration_mps2*dt:
            delta=scale(delta,cfg.max_acceleration_mps2*dt/norm(delta))
        velocity=add(self.last_velocity,delta)
        acceleration=scale(delta,1/dt)
        self.last_velocity=velocity
        rate=saturate(yaw_rate,cfg.max_yaw_rate_rps)
        rate=self.last_yaw_rate+saturate(rate-self.last_yaw_rate,cfg.max_yaw_acceleration_rps2*dt)
        self.last_yaw_rate=rate
        step=scale(velocity,cfg.horizon_s)
        if norm(step)>cfg.max_step_m: step=scale(step,cfg.max_step_m/norm(step))
        target=Position3D(*add((pose.position.x,pose.position.y,pose.position.z),step))
        return VisualReference(TrajectorySample(now,'q2_visual',SegmentKind.TRANSLATE,target,
            Velocity3D(*velocity),Acceleration3D(*acceleration)),Yaw(pose.heading+rate*dt),rate)

    def target(self,track,pose,profile,dt,now,*,advance,observed_speed_mps=0.):
        cfg=self.config
        body=pose.point_to_body(track.position_local_m)
        # Align the optical ray, including the existing physical camera offset.
        camera=cfg.camera_translation_body_m
        angle=atan2(body[1]-camera[1],body[0]-camera[0])
        vertical=body[2]-camera[2]
        obs=track.observation
        if obs.clearance_proxy_m is None or obs.clearance_proxy_interval_m is None:
            raise ValueError('clearance estimate unavailable')
        forward=cfg.range_gain*(obs.clearance_proxy_m-profile.clearance_target_m) if advance else 0.
        # No unplanned reverse: retreat requires its own verified corridor.
        forward=max(0.,forward)
        if abs(angle)>cfg.alignment_angle_rad or abs(vertical)>cfg.alignment_vertical_m:
            forward=0.
        minimum=0. if profile.name=='official' else cfg.minimum_safe_clearance_m
        speed=max(norm(self.last_velocity),observed_speed_mps)
        stopping=speed*speed/(2*cfg.max_acceleration_mps2)
        # Account for camera age and the command horizon, using the full lower bound.
        latency=max(0.,now.seconds-track.last_seen_s)+cfg.horizon_s
        lower=obs.clearance_proxy_interval_m[0]
        budget=lower-minimum-stopping-speed*latency
        forward=min(forward,max(0.,budget/cfg.horizon_s))
        if budget<=0:
            # Slewing an old positive command would continue violating this bound.
            self.last_velocity=(0.,0.,0.)
        return self.move(pose,(forward,0.,cfg.altitude_gain*vertical),-cfg.yaw_gain*angle,dt,now)
