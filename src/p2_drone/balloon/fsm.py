"""Observed-data-only Q2 FSM. Execution and ground truth live outside this module."""
from dataclasses import dataclass,asdict,replace
from enum import Enum
from math import hypot,isfinite
from p2_drone.core.types import CommandStatus,DataQuality,FlightState,Position3D
from p2_drone.mission.monitor import ContinuousHover,ObservationCheck,ToleranceCheck,TelemetryGuard
from p2_drone.trajectory import TrajectorySegment,TrajectorySample,SegmentKind
from .config import OFFICIAL_FLIGHT_BLOCKERS
from .control import VisualController
from .pose import BodyPose,norm,sub,wrap
from .tracking import Tracker,TrackState


class Phase(Enum):
    IDLE='IDLE'
    PREFLIGHT='PREFLIGHT'
    TAKEOFF='TAKEOFF'
    SEARCH='SEARCH'
    SELECT_TARGET='SELECT_TARGET'
    ALIGN='ALIGN'
    APPROACH='APPROACH'
    HOLD='HOLD'
    RECOVER='RECOVER'
    RETREAT='RETREAT'
    NEXT_TARGET='NEXT_TARGET'
    LAND='LAND'
    COMPLETED='COMPLETED'
    ABORT='ABORT'
    ABORTED='ABORTED'
    FAILED='FAILED'


@dataclass(frozen=True)
class SafetyContext:
    controlled_volume_verified: bool = False
    landing_corridor_verified: bool = False
    retreat_corridor_verified: bool = False
    level_attitude_verified: bool = False  # Or supply full observed BodyPose explicitly.
    collision: bool | None = None
    battery_fraction: float | None = None
    communication_ok: bool = True


@dataclass(frozen=True)
class Event:
    timestamp_s: float
    category: str
    code: str
    previous_state: str
    state: str
    target_id: str | None
    detail: str = ''


def hold_authorized(observation,profile):
    band=observation.clearance_proxy_interval_m
    if not observation.valid or band is None or len(band)!=2 or not all(isfinite(x) for x in band): return False
    if band[0]>band[1]: return False
    if profile.name=='official':
        return observation.clearance_certified and 0<band[0]<=band[1]<=.05
    return profile.clearance_min_m<=band[0]<=band[1]<=profile.clearance_max_m


class BalloonMission:
    def __init__(self,config,backend,clock,*,official_logic_test=False):
        self.config,self.backend,self.clock=config,backend,clock
        self.official_logic_test=official_logic_test
        self.phase=Phase.IDLE
        self.tracker=Tracker(config.tracking)
        self.control=VisualController(config.control)
        self.telemetry_guard=TelemetryGuard(config.limits.telemetry_max_age_s,.15)
        self.hover=ContinuousHover()
        self.events=[];self.visits=[];self.failures=[]
        self.entered_s=self.started_s=self.last_now_s=clock.now().seconds
        self.clock_id=clock.now().clock_id
        self.reference=None;self.target_id=None;self.pending_visit=None;self.last_valid_pose=None
        self.align_since=None;self.lost_since=None;self.telemetry_lost_since=None
        self.last_problem=None;self.last_heading=None;self.search_rotation=0.
        self.retreat_origin=None;self.retreat_heading=None
        self.landing_confirmed=False;self.final_disarmed=False
        self.abort_failure=False;self.cancelled=False
        self.brake_events=0
        self.takeoff_segment=None;self.last_takeoff_reference=None
        self.takeoff_clearance_seen=False

    @property
    def terminal(self): return self.phase in (Phase.COMPLETED,Phase.ABORTED,Phase.FAILED)

    def event(self,category,code,detail='',previous=None):
        self.events.append(Event(self.clock.now().seconds,category,code,(previous or self.phase).value,
                                 self.phase.value,self.target_id,detail))

    def transition(self,phase,code):
        old=self.phase;self.phase=phase;self.entered_s=self.clock.now().seconds
        if phase==Phase.SEARCH: self.search_rotation=0.;self.last_heading=None
        self.event('transition',code,previous=old)

    def start(self):
        if self.phase!=Phase.IDLE: raise ValueError('mission already started')
        if self.config.profile.name=='official' and not (self.official_logic_test and getattr(self.backend,'evidence_kind',None)=='kinematic_logic'):
            self.failures.append('official_flight_blocked')
            self.transition(Phase.FAILED,'official_flight_blocked')
            self.event('gate','official_validation_pending',','.join(OFFICIAL_FLIGHT_BLOCKERS))
            return  # No connection, preparation, takeoff, command or abort call.
        self.started_s=self.clock.now().seconds
        self.transition(Phase.PREFLIGHT,'start_requested')
        self.issue('connect',self.backend.connect)

    def issue(self,name,call):
        try:
            result=call()
            self.event('command',name,result.status.value+': '+result.detail)
            if result.status not in (CommandStatus.ACCEPTED,CommandStatus.COMPLETED): raise RuntimeError(result.detail)
            return True
        except (RuntimeError,ValueError,OSError,AttributeError) as exc:
            self.abort('command_failed:'+name+':'+str(exc))
            return False

    def abort(self,reason,failure=True):
        if self.terminal or self.phase==Phase.ABORT: return
        self.hover.reset();self.pending_visit=None;self.abort_failure=failure
        self.cancelled=not failure
        self.failures.append(reason);self.event('fault',reason)
        self.transition(Phase.ABORT,reason)
        self.reference=None
        try:
            result=self.backend.request_safe_interrupt(reason)
            self.event('command','safe_interrupt',result.status.value+': '+result.detail)
            if result.status not in (CommandStatus.ACCEPTED,CommandStatus.COMPLETED): self.transition(Phase.FAILED,'safe_action_rejected')
        except (RuntimeError,ValueError,OSError,AttributeError) as exc:
            self.transition(Phase.FAILED,'safe_action_failed');self.event('fault','safe_action_failed',str(exc))

    def cancel(self,reason='operator_cancelled'): self.abort(reason,False)

    def _status_fresh(self,status,now):
        return status.timestamp.clock_id==now.clock_id and 0<=now.seconds-status.timestamp.seconds<=self.config.limits.telemetry_max_age_s+1e-9

    def _pose(self,telemetry,now,safety,pose):
        if pose is not None:
            if pose.timestamp.clock_id!=now.clock_id or abs(pose.timestamp.seconds-telemetry.source_timestamp.seconds)>self.config.tracking.pose_skew_s:
                raise ValueError('current_pose_time_mismatch')
            return pose
        if not safety.level_attitude_verified or telemetry.yaw.quality!=DataQuality.VALID or telemetry.yaw.value is None:
            raise ValueError('full_attitude_or_verified_level_pose_required')
        return BodyPose(telemetry.source_timestamp,telemetry.position.value,telemetry.yaw.value.radians,0.,0.)

    def _reset_hold(self,reason):
        prior=self.hover.resets;self.hover.reset()
        if self.hover.resets>prior: self.event('hold_reset',reason)
        self.align_since=None

    def _brake(self,pose,now,reason):
        self.reference=self.control.stop(pose,now)
        if self.last_problem!=reason:
            self.event('brake',reason);self.brake_events+=1
        self.last_problem=reason

    def _vision_problem(self,pose,now,reason):
        self._reset_hold(reason);self._brake(pose,now,reason)
        if self.lost_since is None: self.lost_since=now.seconds
        if self.phase not in (Phase.RECOVER,Phase.SEARCH): self.transition(Phase.RECOVER,reason)
        if now.seconds-self.lost_since>=self.config.limits.recovery_timeout_s: self.abort('visual_recovery_timeout:'+reason)

    def _eligible(self,now):
        return [t for t in self.tracker.tracks.values() if not t.visited and t.state==TrackState.CONFIRMED
                and t.color in self.config.colors and t.identity in self.tracker.current
                and now.seconds-t.last_seen_s<=self.config.tracking.max_age_s
                and t.observation.clearance_proxy_interval_m is not None
                and t.observation.clearance_proxy_interval_m[0]>(0 if self.config.profile.name=='official' else self.config.control.minimum_safe_clearance_m)]

    def _safe_reference(self,pose,reference):
        c=self.config
        p=reference.trajectory.position
        if any(not a<=v<=b for a,v,b in zip(c.limits.lower_m,(p.x,p.y,p.z),c.limits.upper_m)): return 'reference_outside_volume'
        if hypot(p.x,p.y)>c.limits.maximum_displacement_m: return 'reference_displacement_exceeded'
        start=(pose.position.x,pose.position.y,pose.position.z);end=(p.x,p.y,p.z);step=sub(end,start)
        if self.phase==Phase.TAKEOFF and self.takeoff_segment is not None:
            # A planned takeoff must build position error while motors spool.
            # Bound consecutive commanded steps, rather than tying the entire
            # trajectory to a still-grounded measurement every tick.
            prior=self.last_takeoff_reference or self.takeoff_segment.start
            if norm(sub(end,(prior.x,prior.y,prior.z)))>c.control.max_step_m+1e-9:return 'reference_step_exceeded'
        elif norm(step)>c.control.max_step_m+1e-9: return 'reference_step_exceeded'
        # Guard the whole short segment against ALL known non-selected balloons,
        # including visited and lost tracks. Unknown space is never declared free.
        length2=sum(x*x for x in step)
        for t in self.tracker.tracks.values():
            if t.identity==self.target_id and self.phase in (Phase.ALIGN,Phase.APPROACH,Phase.HOLD,Phase.RETREAT): continue
            relative=sub(t.position_local_m,start)
            u=max(0,min(1,sum(a*b for a,b in zip(relative,step))/length2)) if length2 else 0
            closest=tuple(a+u*b for a,b in zip(start,step))
            clearance=norm(sub(t.position_local_m,closest))-c.control.drone_enclosing_radius_m-c.control.balloon_radius_m-t.uncertainty_m
            if clearance<c.control.obstacle_margin_m: return 'known_nonselected_balloon_margin'
        return None

    def tick(self,packet=None,*,safety=None,pose=None):
        if self.terminal: return None
        safety=safety or SafetyContext()
        now=self.clock.now();dt=now.seconds-self.last_now_s
        if now.clock_id!=self.clock_id or dt<0:
            self.abort('mission_clock_changed')
            self.transition(Phase.FAILED,'mission_clock_unusable_confirmation_unavailable')
            return None
        self.last_now_s=now.seconds
        # Slew limits are per simulation second, even when host ticks are
        # faster than simulated time. A paused clock must not create motion.
        dt=min(dt,.25)
        before_events=len(self.events)
        telemetry=status=observation=None
        try:
            telemetry=self.backend.read_telemetry();status=self.backend.mission_status()
            observation=self.telemetry_guard.check(telemetry,now)
            if self.phase in (Phase.ABORT,Phase.LAND):
                self._finish_landing(now,telemetry,status,observation)
            elif now.seconds-self.started_s>=self.config.limits.global_timeout_s: self.abort('global_timeout')
            elif not safety.communication_ok: self.abort('communication_lost')
            elif safety.collision is True: self.abort('collision_observed')
            elif safety.battery_fraction is not None and (not isfinite(safety.battery_fraction) or not 0<=safety.battery_fraction<=1 or safety.battery_fraction<=self.config.limits.minimum_battery_fraction): self.abort('energy_insufficient_or_invalid')
            elif not safety.controlled_volume_verified or not safety.landing_corridor_verified: self.abort('controlled_space_or_landing_unverified')
            elif not observation.valid:
                self._reset_hold(observation.reason)
                # Freeze the LAST FRESH observed pose; never repeat an advancing
                # feed-forward reference while waiting for telemetry recovery.
                self.reference=None
                if self.last_valid_pose is not None:
                    self._brake(self.last_valid_pose,now,'telemetry_brake:'+observation.reason)
                    self.issue('telemetry_brake',lambda:self.backend.send_visual_reference(self.reference))
                if self.telemetry_lost_since is None: self.telemetry_lost_since=now.seconds;self.event('brake',observation.reason)
                if observation.fatal or now.seconds-self.telemetry_lost_since>=self.config.limits.telemetry_failure_s: self.abort('telemetry_timeout:'+observation.reason)
            else:
                self.telemetry_lost_since=None
                if observation.gap: self._reset_hold('telemetry_sample_gap')
                pose=self._pose(telemetry,now,safety,pose)
                self.last_valid_pose=pose
                if max(abs(pose.roll),abs(pose.pitch))>self.config.limits.maximum_tilt_rad: raise ValueError('attitude_limit_exceeded')
                p=telemetry.position.value
                if p.z>=.15:self.takeoff_clearance_seen=True
                ground_margin=(self.config.limits.takeoff_z_margin_m
                    if self.phase in (Phase.PREFLIGHT,Phase.TAKEOFF)
                    and not self.takeoff_clearance_seen
                    and hypot(telemetry.velocity.value.x,telemetry.velocity.value.y,telemetry.velocity.value.z)<=.15
                    else .03)
                if (any(not a-margin<=v<=b+.03 for a,v,b,margin in zip(self.config.limits.lower_m,(p.x,p.y,p.z),self.config.limits.upper_m,(.03,.03,ground_margin)))
                        or hypot(p.x,p.y)>self.config.limits.maximum_displacement_m): self.abort('observed_volume_exceeded')
                elif self.phase not in (Phase.PREFLIGHT,Phase.TAKEOFF) and p.z<self.config.limits.minimum_airborne_altitude_m: self.abort('altitude_below_operating_limit')
                else:
                    new_frame=False
                    if packet is not None:
                        new_frame=self.tracker.update(packet,now)
                        if not new_frame: self._reset_hold(self.tracker.reason)
                    self._process(now,dt,telemetry,status,pose,safety,packet,new_frame,observation)
                if not self.terminal and self.phase not in (Phase.ABORT,Phase.LAND) and self.reference is not None:
                    # Estimator noise about the resting datum can be slightly
                    # negative. Never command below the configured floor while
                    # still in contact during takeoff. The observed-volume guard
                    # and strict reference bounds remain unchanged.
                    r=self.reference.trajectory
                    lower=self.config.limits.lower_m[2]
                    if (self.phase==Phase.TAKEOFF and status.contact is True
                            and telemetry.flight_state==FlightState.GROUNDED
                            and lower-.03<=r.position.z<lower):
                        self.reference=replace(self.reference,trajectory=replace(r,
                            position=Position3D(r.position.x,r.position.y,lower)))
                        self.event('reference_constraint','ground_takeoff_floor_clamp')
                    problem=self._safe_reference(pose,self.reference)
                    if problem:
                        self._brake(pose,now,problem);self.abort(problem)
                    else:
                        if self.issue('visual_reference',lambda:self.backend.send_visual_reference(self.reference)) and self.phase==Phase.TAKEOFF:
                            self.last_takeoff_reference=self.reference.trajectory.position
        except (RuntimeError,ValueError,OSError,AttributeError) as exc:
            self.abort('controller_or_backend_failure:'+str(exc))
        return dict(timestamp_s=now.seconds,clock_id=now.clock_id,state=self.phase.value,target_id=self.target_id,
            telemetry=asdict(telemetry) if telemetry else None,telemetry_valid=observation.valid if observation else False,
            reference=asdict(self.reference) if self.reference else None,hover_s=self.hover.duration_s,
            hover_resets=self.hover.resets,tracks=self.tracker.snapshot(),
            observations=packet.frame.to_dict() if packet else None,
            events=[asdict(e) for e in self.events[before_events:]])

    def _finish_landing(self,now,telemetry,status,observation):
        if now.seconds-self.entered_s>=self.config.limits.landing_timeout_s:
            self.failures.append('landing_confirmation_timeout');self.transition(Phase.FAILED,'landing_confirmation_timeout');return
        if not observation.valid or not self._status_fresh(status,now): return
        if (status.safe_interrupt_confirmed is True and status.landed is True and telemetry.flight_state==FlightState.GROUNDED):
            self.landing_confirmed=self.final_disarmed=True
            if self.phase==Phase.ABORT:
                self.transition(Phase.FAILED if self.abort_failure else Phase.ABORTED,'safe_landing_confirmed')
            else:
                if len(self.visits)!=self.config.target_count: self.transition(Phase.FAILED,'incomplete_targets');return
                contact=status.contact_timestamp
                if status.contact is not True or contact is None or contact.clock_id!=now.clock_id or not self.entered_s<=contact.seconds<=now.seconds:
                    return
                vz=status.precontact_vertical_velocity_mps
                if vz is None or abs(vz)>.15: self.transition(Phase.FAILED,'touchdown_evidence_invalid');return
                self.transition(Phase.COMPLETED,'landing_and_disarm_confirmed')

    def _process(self,now,dt,telemetry,status,pose,safety,packet,new_frame,telemetry_check):
        c=self.config;elapsed=now.seconds-self.entered_s
        if self.phase==Phase.PREFLIGHT:
            if elapsed>c.limits.preflight_timeout_s: self.abort('preflight_timeout');return
            if not self._status_fresh(status,now) or status.reference_frame!='local_z_up' or status.height_reference!='ground_plane_z0':
                self.abort('reference_or_status_unavailable');return
            if not self.backend.check_readiness().ready: return
            if status.landed is not True or telemetry.flight_state!=FlightState.GROUNDED or norm((pose.position.x,pose.position.y,pose.position.z))>.10:
                self.abort('initial_pose_incompatible');return
            self.event('assumption','obstacle_coverage','controlled test volume and landing corridor explicitly verified; not general obstacle perception')
            if safety.battery_fraction is None: self.event('unavailable','battery_unobservable')
            if self.issue('takeoff',lambda:self.backend.request_takeoff(c.limits.altitude_m)):
                start=Position3D(pose.position.x,pose.position.y,max(c.limits.lower_m[2],pose.position.z))
                target=Position3D(start.x,start.y,c.limits.altitude_m)
                # Reuse Q1 quintic: peak speed=1.875*distance/duration.
                duration=max(5.,1.875*abs(target.z-start.z)/c.control.max_vertical_speed_mps)
                self.takeoff_segment=TrajectorySegment('q2_takeoff',SegmentKind.TAKEOFF,start,target,duration)
                self.last_takeoff_reference=start
                self.transition(Phase.TAKEOFF,'takeoff_requested')
            self.reference=self.control.stop(pose,now);return
        if self.phase==Phase.TAKEOFF:
            if elapsed>c.limits.takeoff_timeout_s: self.abort('takeoff_timeout');return
            error=c.limits.altitude_m-pose.position.z
            if self.takeoff_segment is None:raise ValueError('takeoff_trajectory_unavailable')
            p,v,a=self.takeoff_segment.evaluate(min(elapsed,self.takeoff_segment.duration_s))
            from .control import VisualReference
            from p2_drone.core.types import Yaw
            self.reference=VisualReference(TrajectorySample(now,'q2_takeoff',SegmentKind.TAKEOFF,p,v,a),Yaw(pose.heading))
            if elapsed>=self.takeoff_segment.duration_s and abs(error)<.03 and norm((telemetry.velocity.value.x,telemetry.velocity.value.y,telemetry.velocity.value.z))<c.control.hover_speed_mps:
                self._brake(pose,now,'takeoff_arrival');self.transition(Phase.SEARCH,'takeoff_confirmed')
            return
        if self.phase==Phase.RETREAT:
            if not safety.retreat_corridor_verified: self.abort('retreat_corridor_unverified');return
            if self.tracker.ambiguous: self.abort('identity_ambiguous_during_retreat');return
            distance=norm(sub((pose.position.x,pose.position.y,pose.position.z),self.retreat_origin))
            remaining=c.limits.retreat_distance_m-distance
            if remaining<=.015 and norm((telemetry.velocity.value.x,telemetry.velocity.value.y,telemetry.velocity.value.z))<c.control.hover_speed_mps:
                self._brake(pose,now,'retreat_complete')
                self.tracker.complete(self.target_id)
                self.visits.append(self.pending_visit);self.pending_visit=None
                self.event('visit_complete',self.target_id,'development visit' if c.profile.name=='development' else 'synthetic official-contract logic only')
                self.transition(Phase.NEXT_TARGET,'retreat_confirmed');return
            if elapsed>c.limits.approach_timeout_s: self.abort('retreat_timeout');return
            # Fixed heading from retreat entry avoids arcing into unverified space.
            error=wrap(self.retreat_heading-pose.heading)
            self.reference=self.control.move(pose,(-min(.12,max(0,.5*remaining)),0,0),error,dt,now);return
        if self.phase==Phase.NEXT_TARGET:
            self.target_id=None;self.tracker.selected=None;self._reset_hold('next_target')
            self.reference=self.control.stop(pose,now)
            if len(self.visits)>=c.target_count:
                self.transition(Phase.LAND,'all_profile_visits_complete');self.reference=None
                # Reuse the existing supervised AUTO_LAND/virtual landing and
                # disarm-confirmation path; mission success remains a separate state.
                self.issue('final_land',lambda:self.backend.request_safe_interrupt('q2_final_landing'))
            else: self.transition(Phase.SEARCH,'remaining_targets')
            return
        if self.tracker.ambiguous:
            self._vision_problem(pose,now,'identity_ambiguous');return
        source_fresh=self.tracker.last_stamp is not None and now.seconds-self.tracker.last_stamp<=c.tracking.max_gap_s+1e-9
        if not source_fresh or (packet is not None and not new_frame):
            self._vision_problem(pose,now,self.tracker.reason if packet else 'camera_update_timeout');return
        if self.phase in (Phase.SEARCH,Phase.SELECT_TARGET):
            self.lost_since=None
            choices=self._eligible(now)
            if self.phase==Phase.SELECT_TARGET and choices:
                choices.sort(key=lambda tr:(norm(pose.point_to_body(tr.position_local_m)),-tr.observation.geometric_quality,c.colors.index(tr.color),tr.identity))
                self.target_id=choices[0].identity;self.tracker.select(self.target_id)
                self.align_since=None;self.transition(Phase.ALIGN,'target_selected')
                self.reference=self.control.stop(pose,now);return
            if choices:
                self.transition(Phase.SELECT_TARGET,'confirmed_target_observed');self.reference=self.control.stop(pose,now);return
            if elapsed>c.limits.search_timeout_s or self.search_rotation>c.limits.maximum_search_rotation_rad: self.abort('search_timeout_no_eligible_targets');return
            if self.last_heading is not None: self.search_rotation+=abs(wrap(pose.heading-self.last_heading))
            self.last_heading=pose.heading
            self.reference=self.control.move(pose,(0,0,0),c.limits.search_yaw_rate_rps,dt,now);return
        track=self.tracker.tracks.get(self.target_id)
        visible=(track is not None and self.target_id in self.tracker.current and track.state==TrackState.SELECTED
                 and now.seconds-track.last_seen_s<=c.tracking.max_gap_s+1e-9)
        if not visible:
            self._vision_problem(pose,now,'selected_target_missing_invalid_or_unconfirmed');return
        if self.phase==Phase.RECOVER:
            self.lost_since=None;self.align_since=None;self.transition(Phase.ALIGN,'identity_recovered')
        self.lost_since=None;self.last_problem=None
        body=pose.point_to_body(track.position_local_m)
        from math import atan2
        camera=c.control.camera_translation_body_m
        angle=abs(atan2(body[1]-camera[1],body[0]-camera[0]));vertical=abs(body[2]-camera[2])
        speed=norm((telemetry.velocity.value.x,telemetry.velocity.value.y,telemetry.velocity.value.z))
        aligned=angle<=c.control.alignment_angle_rad and vertical<=c.control.alignment_vertical_m
        obs=track.observation
        if obs.clearance_proxy_interval_m is None or obs.clearance_proxy_m is None:
            self._vision_problem(pose,now,'distance_invalid');return
        if self.phase==Phase.ALIGN:
            self.reference=self.control.target(track,pose,c.profile,dt,now,advance=False,observed_speed_mps=speed)
            if new_frame and aligned:
                if self.align_since is None: self.align_since=track.last_seen_s
                if track.last_seen_s-self.align_since>=c.control.alignment_duration_s: self.transition(Phase.APPROACH,'alignment_stable')
            elif not aligned: self.align_since=None
            if elapsed>c.limits.approach_timeout_s: self.abort('alignment_timeout')
            return
        if self.phase==Phase.APPROACH:
            if elapsed>c.limits.approach_timeout_s: self.abort('approach_timeout');return
            self.reference=self.control.target(track,pose,c.profile,dt,now,advance=True,observed_speed_mps=speed)
            if new_frame and aligned and speed<=c.control.hover_speed_mps and hold_authorized(obs,c.profile):
                self._reset_hold('hold_entry');self.transition(Phase.HOLD,'authorized_band_entered')
            return
        if self.phase==Phase.HOLD:
            if elapsed>c.limits.hold_timeout_s: self.abort('hold_timeout');return
            self.reference=self.control.target(track,pose,c.profile,dt,now,advance=True,observed_speed_mps=speed)
            within=aligned and speed<=c.control.hover_speed_mps and hold_authorized(obs,c.profile) and safety.collision is False
            if not within: self._reset_hold('hold_condition_violated')
            if new_frame:
                check=ObservationCheck(within,'valid' if within else 'hold_invalid',now.seconds-track.last_seen_s,track.last_seen_s,
                                       gap=self.tracker.frame_gap or telemetry_check.gap)
                previous=self.hover.resets
                self.hover.update(check,ToleranceCheck(angle,vertical,speed,within))
                if self.hover.resets>previous: self.event('hold_reset','sample_gap_or_condition')
                if self.hover.duration_s>=c.profile.hold_s:
                    self.pending_visit=dict(identity=self.target_id,color=track.color,continuous_hold_s=self.hover.duration_s,
                        start_s=self.hover.first_s,end_s=track.last_seen_s,profile=c.profile.name,
                        academic_requirement_certified=False)
                    self.event('hold_complete',self.target_id,f'continuous_s={self.hover.duration_s:.9f}')
                    if not safety.retreat_corridor_verified: self.abort('retreat_corridor_unverified');return
                    self.retreat_origin=(pose.position.x,pose.position.y,pose.position.z);self.retreat_heading=pose.heading
                    self.transition(Phase.RETREAT,'hold_complete_retreat_requested')
