"""PX4 Hamilton wxyz FRD->NED attitude; validated unit quaternions, SI."""
from math import acos, asin, atan2, cos, sin, sqrt, isfinite


def unit(q):
    if len(q) != 4 or not all(isfinite(v) for v in q): raise ValueError('invalid_quaternion')
    n = sqrt(sum(v*v for v in q))
    if abs(n-1) > .001: raise ValueError('nonunit_quaternion')
    return tuple(float(v)/n for v in q)


def euler(q):
    w,x,y,z = unit(q)
    return (atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
            asin(max(-1,min(1,2*(w*y-z*x)))),
            atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def slerp(a,b,u):
    a,b = unit(a),unit(b)
    dot = sum(x*y for x,y in zip(a,b))
    if dot < 0: b=tuple(-v for v in b); dot=-dot
    if dot > .9995: return unit(tuple((1-u)*x+u*y for x,y in zip(a,b)))
    angle=acos(max(-1,min(1,dot)))
    return tuple((sin((1-u)*angle)*x+sin(u*angle)*y)/sin(angle) for x,y in zip(a,b))


class ObservedPoseBuffer:
    """Atomic estimator odometry p/q, linear p + shortest-arc SLERP, no extrapolation."""
    def __init__(self, clock_id='gazebo-q2', maximum_gap_s=.10):
        from collections import deque
        self.samples=deque(maxlen=300); self.clock_id=clock_id; self.maximum_gap_s=maximum_gap_s
        self.reset_counter=None; self.failure=None; self.brackets=[]

    def push(self, stamp, position, q, reset_counter):
        if self.reset_counter is not None and reset_counter != self.reset_counter:
            self.failure='odometry_estimator_reset'; raise ValueError(self.failure)
        q=unit(q)
        if not all(isfinite(v) for v in position): raise ValueError('invalid_odometry_position')
        if self.samples and stamp <= self.samples[-1][0]: raise ValueError('odometry_repeated_or_regressive')
        self.reset_counter=reset_counter
        self.samples.append((stamp,tuple(position),q))

    def at(self, stamp):
        from .pose import BodyPose
        from p2_drone.core.types import Position3D
        if self.failure or stamp.clock_id!=self.clock_id:return None
        for a,b in zip(self.samples,list(self.samples)[1:]):
            if a[0]-1e-9<=stamp.seconds<=b[0]+1e-9:
                gap=b[0]-a[0]
                if gap>self.maximum_gap_s:return None
                u=max(0,min(1,(stamp.seconds-a[0])/gap))
                position=tuple((1-u)*x+u*y for x,y in zip(a[1],b[1]))
                roll,pitch,yaw=euler(slerp(a[2],b[2],u))
                self.brackets.append(gap)
                # Engineering relative-pose allowances, NOT covariance guarantees.
                return BodyPose(stamp,Position3D(*position),yaw,roll,pitch,.03,.03)
        return None
