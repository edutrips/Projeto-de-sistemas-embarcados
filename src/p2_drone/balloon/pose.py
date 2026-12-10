"""Observed pose math, SI. Local axes are existing PX4 North/East/Up (NEU).

NEU is left handed. Body FLU is right handed. Heading is clockwise from North,
so body-left maps to negative East at heading=0. No hidden ENU/NED exchange.
"""
from dataclasses import dataclass
from math import cos,sin,atan2,isfinite,sqrt
from collections import deque
from p2_drone.core.types import Timestamp,Position3D,finite_number


def norm(v): return sqrt(sum(a*a for a in v))
def add(a,b): return tuple(x+y for x,y in zip(a,b))
def sub(a,b): return tuple(x-y for x,y in zip(a,b))
def scale(a,s): return tuple(x*s for x in a)
def wrap(a): return atan2(sin(a),cos(a))


@dataclass(frozen=True)
class BodyPose:
    timestamp: Timestamp
    position: Position3D
    heading: float
    roll: float
    pitch: float
    position_error_m: float = .005
    angle_error_rad: float = .003

    def __post_init__(self):
        if not isinstance(self.timestamp,Timestamp) or not isinstance(self.position,Position3D): raise ValueError('observed timestamp/position required')
        for name in ('heading','roll','pitch','position_error_m','angle_error_rad'):
            finite_number(getattr(self,name),name,minimum=0 if 'error' in name else None)

    def vector_to_local(self,v):
        # FLU -> FRD -> NED with observed ZYX attitude -> existing NEU.
        x,y,z=v[0],-v[1],-v[2]
        cr,sr,cp,sp,cy,sy=cos(self.roll),sin(self.roll),cos(self.pitch),sin(self.pitch),cos(self.heading),sin(self.heading)
        y,z=cr*y-sr*z,sr*y+cr*z
        x,z=cp*x+sp*z,-sp*x+cp*z
        return (cy*x-sy*y,sy*x+cy*y,-z)

    def vector_to_body(self,v):
        axes=[self.vector_to_local(axis) for axis in ((1,0,0),(0,1,0),(0,0,1))]
        return tuple(sum(a*b for a,b in zip(v,axis)) for axis in axes)

    def point_to_local(self,v): return add((self.position.x,self.position.y,self.position.z),self.vector_to_local(v))
    def point_to_body(self,v): return self.vector_to_body(sub(v,(self.position.x,self.position.y,self.position.z)))


class PoseBuffer:
    """Interpolate only inside observed pose brackets, no extrapolation or truth."""
    def __init__(self,capacity=250,maximum_gap_s=.10):
        self.samples=deque(maxlen=capacity)
        self.maximum_gap_s=maximum_gap_s

    def push(self,pose):
        if self.samples and (pose.timestamp.clock_id!=self.samples[-1].timestamp.clock_id or pose.timestamp.seconds<=self.samples[-1].timestamp.seconds):
            raise ValueError('pose epoch/backwards/repeated')
        self.samples.append(pose)

    def at(self,stamp):
        for p in self.samples:
            # One-nanosecond numerical equality only, never a sensor extrapolation.
            if p.timestamp.clock_id==stamp.clock_id and abs(p.timestamp.seconds-stamp.seconds)<=1e-9: return p
        for a,b in zip(self.samples,list(self.samples)[1:]):
            if a.timestamp.clock_id!=stamp.clock_id or not a.timestamp.seconds<stamp.seconds<b.timestamp.seconds: continue
            dt=b.timestamp.seconds-a.timestamp.seconds
            if dt>self.maximum_gap_s: return None
            u=(stamp.seconds-a.timestamp.seconds)/dt
            pos=add(scale((a.position.x,a.position.y,a.position.z),1-u),scale((b.position.x,b.position.y,b.position.z),u))
            angles=[getattr(a,k)+u*wrap(getattr(b,k)-getattr(a,k)) for k in ('heading','roll','pitch')]
            return BodyPose(stamp,Position3D(*pos),*angles,max(a.position_error_m,b.position_error_m),max(a.angle_error_rad,b.angle_error_rad))
        return None
