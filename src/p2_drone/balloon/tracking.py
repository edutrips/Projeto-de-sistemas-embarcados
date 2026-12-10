"""Conservative one-to-one association in observed local coordinates; no truth."""
from dataclasses import dataclass,field
from enum import Enum
from math import isfinite
from p2_drone.core.types import Timestamp
from p2_drone.perception.observations import FrameObservations,BalloonObservation
from .pose import BodyPose,norm,sub,add,scale


class TrackState(Enum):
    CANDIDATE='CANDIDATE'
    CONFIRMED='CONFIRMED'
    SELECTED='SELECTED'
    LOST='TEMPORARILY_LOST'
    VISITED='VISITED'
    AMBIGUOUS='INVALID_OR_AMBIGUOUS'


@dataclass(frozen=True)
class VisualPacket:
    frame: FrameObservations
    timestamp: Timestamp  # Validated image source mapping, never receipt substituted for source.
    pose: BodyPose
    clock_mapping_validated: bool = False


@dataclass
class Track:
    identity: str
    color: str
    position_local_m: tuple
    uncertainty_m: float
    last_seen_s: float
    hits: int
    observation: BalloonObservation
    state: TrackState = TrackState.CANDIDATE
    history: list = field(default_factory=list)
    visited: bool = False


class Tracker:
    def __init__(self,config):
        self.config=config
        self.tracks={}
        self.last_stamp=None
        self.last_sequence=None
        self.selected=None
        self.ambiguous=False
        self.reason='no_frame'
        self.current=set()
        self.accepted_frame=False
        self.frame_gap=False

    def update(self,packet,now):
        cfg=self.config
        self.current=set();self.ambiguous=False;self.accepted_frame=False;self.frame_gap=False
        t=packet.timestamp
        self.reason='valid'
        if not packet.clock_mapping_validated or t.clock_id!=now.clock_id or packet.pose.timestamp.clock_id!=now.clock_id:
            self.reason='image_pose_clock_unvalidated'
        elif not -1e-9<=now.seconds-t.seconds<=cfg.max_age_s+1e-9: self.reason='image_stale_or_future'
        elif abs(t.seconds-packet.pose.timestamp.seconds)>cfg.pose_skew_s: self.reason='pose_image_skew'
        elif self.last_stamp is not None and (t.seconds<=self.last_stamp or packet.frame.sequence<=self.last_sequence): self.reason='repeated_or_regressive_frame'
        elif not packet.frame.valid_frame: self.reason='invalid_frame'
        if self.reason!='valid':
            self._miss_all()
            return False
        self.frame_gap=self.last_stamp is not None and t.seconds-self.last_stamp>cfg.max_gap_s+1e-9
        self.last_stamp=t.seconds;self.last_sequence=packet.frame.sequence;self.accepted_frame=True
        candidates=[]
        for obs in packet.frame.observations:
            if (not obs.valid or obs.position_body_flu_m is None or obs.position_error_bound_m is None
                    or obs.geometric_quality<cfg.minimum_quality or not isfinite(obs.position_error_bound_m)
                    or not 0<=obs.position_error_bound_m<=cfg.maximum_uncertainty_m
                    or obs.image_stamp_s!=packet.frame.image_stamp_s): continue
            if len(obs.position_body_flu_m)!=3 or not all(isfinite(x) for x in obs.position_body_flu_m): continue
            position=packet.pose.point_to_local(obs.position_body_flu_m)
            error=obs.position_error_bound_m+packet.pose.position_error_m+norm(obs.position_body_flu_m)*packet.pose.angle_error_rad
            if error>cfg.maximum_uncertainty_m: continue
            candidates.append((obs,position,error))
        candidates.sort(key=lambda item:(item[0].color,item[1],item[0].detection_id))
        old=list(self.tracks.values())
        costs={(i,tr.identity):norm(sub(pos,tr.position_local_m)) for i,(obs,pos,error) in enumerate(candidates) for tr in old
               if obs.color==tr.color and norm(sub(pos,tr.position_local_m))<=cfg.association_gate_m+error+tr.uncertainty_m}
        blocked_obs=set();blocked_tracks=set()
        # Ambiguity tested in BOTH directions before any assignment.
        for i in range(len(candidates)):
            options=sorted((d,key) for (j,key),d in costs.items() if j==i)
            if len(options)>1 and options[1][0]-options[0][0]<max(cfg.ambiguity_margin_m,candidates[i][2]+max(self.tracks[key].uncertainty_m for _,key in options)):
                blocked_obs.add(i);blocked_tracks.update(key for _,key in options)
        for tr in old:
            options=sorted((d,i) for (i,key),d in costs.items() if key==tr.identity)
            if len(options)>1 and options[1][0]-options[0][0]<max(cfg.ambiguity_margin_m,tr.uncertainty_m+max(candidates[i][2] for _,i in options)):
                blocked_tracks.add(tr.identity);blocked_obs.update(i for _,i in options)
        used=set()
        for i,(obs,pos,error) in enumerate(candidates):
            if i in blocked_obs: continue
            options=sorted((d,key) for (j,key),d in costs.items() if j==i and key not in blocked_tracks)
            if options:
                _,key=options[0]
                reverse=min((d,j) for (j,k),d in costs.items() if k==key)
                if reverse[1]!=i or key in used:
                    blocked_obs.add(i);blocked_tracks.add(key);continue
                tr=self.tracks[key]
                tr.hits=tr.hits+1 if tr.state not in (TrackState.LOST,TrackState.AMBIGUOUS) else 1
                tr.position_local_m=add(scale(tr.position_local_m,1-cfg.position_alpha),scale(pos,cfg.position_alpha))
                tr.uncertainty_m=error
                tr.last_seen_s=t.seconds;tr.observation=obs
            else:
                # Never invent a new identity for a possibly rediscovered lost/visited target.
                if any(tr.color==obs.color and (tr.visited or not any(k==tr.identity and j not in blocked_obs for (j,k) in costs)) for tr in old):
                    blocked_obs.add(i);continue
                key=f'balloon-{len(self.tracks)+1:04d}'
                tr=Track(key,obs.color,pos,error,t.seconds,1,obs)
                self.tracks[key]=tr
            used.add(key);self.current.add(key)
            tr.history.append((t.seconds,pos));tr.history=tr.history[-8:]
            tr.state=(TrackState.VISITED if tr.visited else TrackState.SELECTED if key==self.selected and tr.hits>=cfg.confirmations
                      else TrackState.CONFIRMED if tr.hits>=cfg.confirmations else TrackState.CANDIDATE)
        for tr in old:
            if tr.identity in blocked_tracks: tr.state=TrackState.AMBIGUOUS
            elif tr.identity not in used and not tr.visited: tr.state=TrackState.LOST
        self.ambiguous=bool(blocked_obs or blocked_tracks)
        if self.ambiguous: self.reason='identity_ambiguous'
        return True

    def _miss_all(self):
        for tr in self.tracks.values():
            if not tr.visited: tr.state=TrackState.LOST

    def select(self,identity):
        tr=self.tracks[identity]
        if tr.visited or tr.state!=TrackState.CONFIRMED or identity not in self.current:
            raise ValueError('target not eligible')
        self.selected=identity;tr.state=TrackState.SELECTED

    def complete(self,identity):
        if identity!=self.selected or self.tracks[identity].visited: raise ValueError('duplicate/unselected completion')
        self.tracks[identity].visited=True;self.tracks[identity].state=TrackState.VISITED

    def snapshot(self):
        return [dict(identity=t.identity,color=t.color,state=t.state.value,position_local_m=t.position_local_m,
                     uncertainty_m=t.uncertainty_m,last_seen_s=t.last_seen_s,hits=t.hits,visited=t.visited,
                     detection_id=t.observation.detection_id,clearance_interval_m=t.observation.clearance_proxy_interval_m) for t in self.tracks.values()]
