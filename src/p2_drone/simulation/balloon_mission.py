"""Q2 closed-loop laboratory. Truth is confined to sensor generation/evaluation.

No ROS, PX4, sockets or flight commands. Plant and supervised landing reuse Q1.
"""
from dataclasses import asdict,replace
from math import asin,atan2,cos,hypot,sin,sqrt
from pathlib import Path
import json
from random import Random
from p2_drone.core.types import (Yaw,Measurement,DataQuality,CommandResult,CommandStatus,Timestamp)
from p2_drone.simulation.backend import KinematicBackend
from p2_drone.simulation.config import load_simulation_config
from p2_drone.perception.observations import BalloonObservation,FrameObservations
from p2_drone.perception.geometry import distance_bounds
from p2_drone.balloon.pose import BodyPose,PoseBuffer,norm,wrap
from p2_drone.balloon.fsm import BalloonMission,SafetyContext,Phase
from p2_drone.balloon.tracking import VisualPacket


class ObservedPort:
    """Mission-facing port intentionally has no diagnostic_state() or scene API."""
    evidence_kind='kinematic_logic'
    def __init__(self,plant):
        self._plant=plant
        self.heading=0.;self.heading_target=0.
        self.broken_link=False;self.reject_references=False
        self.last_reference=None

    def connect(self): return self._plant.connect()
    def check_readiness(self): return self._plant.check_readiness()
    def capabilities(self): return self._plant.capabilities()
    def request_takeoff(self,altitude): return self._plant.request_takeoff(altitude)
    def request_land(self): return self._plant.request_land()
    def request_safe_interrupt(self,reason): return self._plant.request_safe_interrupt(reason)
    def mission_status(self): return self._plant.mission_status()

    def read_telemetry(self):
        telemetry=replace(self._plant.read_telemetry(),yaw=Measurement(Yaw(self.heading),DataQuality.VALID))
        if self.broken_link:
            from p2_drone.core.types import ConnectionState
            telemetry=replace(telemetry,connection=ConnectionState.LOST)
        return telemetry

    def send_visual_reference(self,reference):
        if self.reject_references: return CommandResult('visual_reference',CommandStatus.REJECTED,'injected controller/transport failure')
        result=self._plant.send_reference(reference.trajectory)
        if result.status==CommandStatus.ACCEPTED:
            self.heading_target=reference.heading.radians;self.last_reference=reference
        return result

    def advance_heading(self,dt):
        # Bounded ideal heading actuator, separate from the unchanged translation plant.
        self.heading+=max(-.30*dt,min(.30*dt,wrap(self.heading_target-self.heading)))


def _box_clearance(body,radius):
    # Independent simulator reference model, no perception geometry estimator.
    lo=(-.36,-.36,-.25);hi=(.36,.36,.30)
    q=[abs(v-(a+b)/2)-(b-a)/2 for v,a,b in zip(body,lo,hi)]
    return norm([max(v,0) for v in q])+min(max(q),0)-radius


def _serialize(value):
    from enum import Enum
    if isinstance(value,Enum): return value.value
    if isinstance(value,dict): return {k:_serialize(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)): return [_serialize(v) for v in value]
    return value


SCENARIOS={
    'single': [('red',(3.,0.,1.442))],
    'three': [('red',(3.,-1.,1.442)),('green',(3.,0.,1.442)),('blue',(3.,1.,1.442))],
    'same_color': [('red',(3.,-1.,1.442)),('red',(3.,1.,1.442))],
    'no_targets': [],
    'approach_loss': [('red',(3.,0.,1.442))],
    'hold_loss': [('red',(3.,0.,1.442))],
    'telemetry_loss': [('red',(3.,0.,1.442))],
    'duplicate_visit': [('red',(3.,0.,1.442))],
    'cancel': [('red',(3.,0.,1.442))],
    'controller_failure': [('red',(3.,0.,1.442))],
    'energy_low': [('red',(3.,0.,1.442))],
    'ambiguous_identity': [('red',(3.,0.,1.442))],
    'retreat_unverified': [('red',(3.,0.,1.442))],
    'non_target_color': [('red',(3.,0.,1.442)),('blue',(3.,1.4,1.442))],
    'blocked_path': [('red',(3.,0.,1.442)),('blue',(1.6,.3,1.442))],
    'moving_target': [('red',(3.,0.,1.442))],
}


def run_scenario(config,name='three',*,output=None,seed=42,official_logic_test=False,cancel_requested=None,cancel_after_s=None):
    if cancel_after_s is not None:
        from p2_drone.core.types import finite_number
        finite_number(cancel_after_s,'cancel_after_s',minimum=0)
    if name not in SCENARIOS: raise ValueError('unknown controlled scenario')
    targets=SCENARIOS[name]  # TEST SCENE ONLY; never supplied to FSM/tracker/controller.
    if name in ('non_target_color','blocked_path'): config=replace(config,colors=('red',))
    expected=sum(color in config.colors for color,_ in targets)
    if name=='duplicate_visit': expected=2  # one physical target must never satisfy this count.
    config=replace(config,target_count=max(1,expected))
    plant=KinematicBackend(load_simulation_config('configs/simulation.yaml'))
    port=ObservedPort(plant)
    clock=plant.clock
    mission=BalloonMission(config,port,clock,official_logic_test=official_logic_test)
    rng=Random(seed)
    poses=PoseBuffer();sequence=0;next_frame=0.;dt=1/config.control_hz
    rows=[];truth=[];injection=None;injected=False
    safety=SafetyContext(True,True,True,True,False,.9,True)
    mission.start()
    while not mission.terminal:
        now=clock.now()
        if (cancel_requested is not None and cancel_requested()) or (cancel_after_s is not None and now.seconds>=cancel_after_s):
            mission.cancel()
        observed=port.read_telemetry()
        pose=BodyPose(observed.source_timestamp,observed.position.value,port.heading,0.,0.)
        poses.push(pose)
        packet=None
        if name=='approach_loss' and mission.phase==Phase.APPROACH and not injected: injection=now.seconds;injected=True
        if name=='hold_loss' and mission.phase==Phase.HOLD and mission.hover.duration_s>1. and not injected: injection=now.seconds;injected=True
        if name=='telemetry_loss' and mission.phase==Phase.HOLD and not injected: injection=now.seconds;injected=True
        if name=='cancel' and mission.phase==Phase.APPROACH and not injected: mission.cancel();injected=True
        if name=='controller_failure' and mission.phase==Phase.APPROACH: port.reject_references=True
        if name=='energy_low' and mission.phase==Phase.APPROACH: safety=replace(safety,battery_fraction=.1)
        if name=='retreat_unverified' and mission.phase==Phase.HOLD: safety=replace(safety,retreat_corridor_verified=False)
        if name=='ambiguous_identity' and mission.phase==Phase.APPROACH and not injected: injection=now.seconds;injected=True
        elapsed=now.seconds-injection if injection is not None else None
        drop_visual=(name in ('approach_loss','hold_loss') and elapsed is not None and elapsed<.65)
        port.broken_link=(name=='telemetry_loss' and elapsed is not None and elapsed<1.6)
        if now.seconds+1e-9>=next_frame:
            next_frame=now.seconds+.10  # Camera 10 Hz; telemetry/control 20 Hz, source clock explicit.
            sequence+=1;observations=[]
            # Only the synthetic sensor below can inspect scene truth/plant diagnostics.
            actual=plant.diagnostic_state()
            true_pose=BodyPose(now,actual.position,port.heading,0.,0.,position_error_m=0.,angle_error_rad=0.)
            references=[]
            for index,(color,position) in enumerate(targets):
                if name=='moving_target': position=(position[0],.08*sin(now.seconds*.15),position[2])
                body=true_pose.point_to_body(position)
                optical=(-body[1]+.03,-body[2]+.242,body[0]-.12)
                distance=norm(optical);radius=.25
                if optical[2]<=radius: continue
                horizontal=abs(atan2(optical[0],optical[2]));vertical=abs(atan2(optical[1],optical[2]))
                alpha=asin(radius/distance)
                visible=horizontal+alpha<.87 and vertical+alpha<.727
                if not visible: continue
                proxy=_box_clearance(body,radius)
                references.append(dict(reference_id=f'truth-{index}',color=color,position_local_m=position,
                                       camera_center_distance_m=distance,clearance_proxy_m=proxy))
                if drop_visual: continue
                measured=tuple(v+rng.gauss(0,.001) for v in body)
                interval,angular=distance_bounds(alpha,radius,.005,1.5,269.968166)
                position_error=max(distance-interval[0],interval[1]-distance)+interval[1]*sin(angular)
                error=position_error+.005+.03
                reported_proxy=proxy+rng.gauss(0,.001)
                certified=False
                if config.profile.name=='official' and official_logic_test:
                    # DELIBERATELY ARTIFICIAL: tests only the official interval/timer
                    # contract while retaining observable, conservative stand-off.
                    # No interpretation as physical clearance or geometry validation.
                    reported_proxy=distance-1.365
                    error=.005;certified=True
                obs=BalloonObservation(now.seconds,now.seconds,now.seconds,f'{sequence}:{index}',color,
                    (320+270*optical[0]/optical[2],240+270*optical[1]/optical[2]),(0,0,30,30),30.,700.,.9,.9,
                    True,(),position_optical_m=optical,position_body_flu_m=measured,
                    camera_center_distance_m=distance,camera_surface_distance_m=distance-radius,
                    center_distance_interval_m=interval,position_error_bound_m=position_error,
                    clearance_proxy_m=reported_proxy,clearance_proxy_interval_m=(reported_proxy-error,reported_proxy+error),
                    clearance_certified=certified,uncertainty_model='controlled synthetic sensor; official flag is logic fixture only' if certified else 'Q2-02 engineering uncertainty model; synthetic observation')
                observations.append(obs)
                if name=='ambiguous_identity' and elapsed is not None:
                    observations.append(replace(obs,detection_id=f'{sequence}:duplicate'))
            frame=FrameObservations(sequence,now.seconds,now.seconds,now.seconds,True,() if observations else ('no_detections',),tuple(observations))
            packet=VisualPacket(frame,now,poses.at(now),True)
            truth.append(dict(timestamp_s=now.seconds,state=asdict(actual),heading_rad=port.heading,targets=references))
        row=mission.tick(packet,safety=safety)
        if row is not None: rows.append(row)
        if mission.terminal: break
        port.advance_heading(dt);plant.advance(dt)
        if clock.now().seconds>config.limits.global_timeout_s+config.limits.landing_timeout_s+2:
            raise RuntimeError('bounded runner failed to terminate')
    summary=dict(scenario=name,result=mission.phase.value,evidence='kinematic_only; no Gazebo/PX4 flight',
        profile=config.profile.name,official_logic_fixture=official_logic_test,
        geometry_certified=False,academic_q2_pass=False,
        duration_s=clock.now().seconds,visits=mission.visits,visited_ids=[v['identity'] for v in mission.visits],
        hold_resets=mission.hover.resets,failures=mission.failures,landing_confirmed=mission.landing_confirmed,
        final_disarmed=mission.final_disarmed,brake_events=mission.brake_events,
        control_hz=config.control_hz,camera_hz=10.,clock_domain=clock.now().clock_id,
        injected=injected,seed=seed,parameters=asdict(config),
        observation_model='synthetic relative position with 1 mm Gaussian noise; visibility and Q2-02 engineering uncertainty; not pixel rendering',
        obstacle_limitation='Only controlled empty volume plus known observed balloons; no general obstacle detector, no physical energy model',
        target_identity_count=len(mission.tracker.tracks),sample_count=len(rows))
    if output is not None:
        directory=Path(output);directory.mkdir(parents=True,exist_ok=False)
        for name,data in [('summary.json',summary),('transitions.json',[asdict(e) for e in mission.events])]:
            (directory/name).write_text(json.dumps(_serialize(data),indent=2,allow_nan=False)+'\n')
        for filename,data in [('mission.jsonl',rows),('reference_truth.jsonl',truth)]:
            with (directory/filename).open('x') as stream:
                for row in data: stream.write(json.dumps(_serialize(row),allow_nan=False)+'\n')
    return summary,rows
