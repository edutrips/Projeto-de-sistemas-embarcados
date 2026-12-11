"""Q2 ROS orchestration. Observed inputs only; no Gazebo pose/reference imports.

The existing backend remains on host monotonic time for ACKs and watchdogs.
The FSM, image stamps and atomic odometry use verified Gazebo simulation time.
Only the port below converts reference timestamps at the backend boundary.
"""
from collections import Counter,deque
from dataclasses import asdict, replace
import json
from enum import Enum
import math
from pathlib import Path
import signal
from statistics import median
import threading
import time

from p2_drone.balloon.attitude import ObservedPoseBuffer, euler
from p2_drone.balloon.live_time import SimTimeLink
from p2_drone.balloon.integration import DetectorWorker, ObservationInbox
from p2_drone.balloon.tracking import VisualPacket, Tracker
from p2_drone.balloon.fsm import BalloonMission, SafetyContext, Phase
from p2_drone.balloon.pose import BodyPose
from p2_drone.core.types import (Timestamp, Position3D, Velocity3D, Yaw, Measurement,
    DataQuality, ConnectionState, FlightState, Telemetry)
from p2_drone.perception.detector import BalloonDetector, load_config as perception_config
from p2_drone.perception.geometry import Calibration
from p2_drone.perception.image import rgb_bytes, save_png
from .coordinates import LocalOrigin, reset_signature
from .transport import RosTransport, inspect_sitl
from .visual import VisualPX4Backend
from .runner import prepare, supervise_stop, report

EXTRA_TOPICS = {
    'odometry': ('out','vehicle_odometry','VehicleOdometry'),
    'attitude': ('out','vehicle_attitude','VehicleAttitude'),
    'estimator': ('out','estimator_status_flags','EstimatorStatusFlags'),
    'battery': ('out','battery_status','BatteryStatus'),
}


def clean_json(value):
    if isinstance(value,Enum):return value.value
    if hasattr(value,'item'):return clean_json(value.item())
    if isinstance(value,float) and not math.isfinite(value):return None
    if isinstance(value,dict):return {k:clean_json(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [clean_json(v) for v in value]
    return value


def dump(path, data):
    with Path(path).open('x') as stream:
        json.dump(clean_json(data),stream,indent=2,allow_nan=False); stream.write('\n')


def metric(values):
    import numpy as np
    return dict(count=len(values),mean=float(np.mean(values)) if values else None,
                p95=float(np.percentile(values,95)) if values else None,max=max(values,default=None))


class ClockedVisualPX4Backend(VisualPX4Backend):
    """Q2-only watchdog normalization from independently validated sim time.

    The source is decoded before mapping onto observed host /clock pairs.
    Receipt time never replaces a missing capture timestamp. Q1 is unchanged.
    """
    def __init__(self, transport, link, **kwargs):
        self.time_link=link
        self.source_key=None
        self.ground_samples=deque(maxlen=200)
        super().__init__(transport,**kwargs)

    def receive(self,key,message):
        with self.lock:
            self.source_key=key
            try:
                result=super().receive(key,message)
                if key=='position' and self.origin is None:
                    now=self.clock.now().seconds
                    required=('x','y','z','vx','vy','vz','xy_valid','z_valid','v_xy_valid','v_z_valid',
                        'xy_reset_counter','z_reset_counter','vxy_reset_counter','vz_reset_counter','heading_reset_counter','ref_timestamp')
                    if (not all(hasattr(message,k) for k in required) or self.failure
                            or self.initial_reasons() or math.hypot(message.vx,message.vy,message.vz)>.05):
                        self.ground_samples.clear()
                    else:
                        self.ground_samples.append((now,self.source[key].seconds,
                            (message.x,message.y,message.z),reset_signature(message)))
                return result
            finally:self.source_key=None

    def stable_origin_samples(self):
        now=self.clock.now().seconds
        samples=[s for s in self.ground_samples if now-s[0]<=1.0]
        if (self.failure or self.initial_reasons() or len(samples)<15
                or samples[-1][0]-samples[0][0]<.8
                or now-samples[-1][0]>.1):
            raise RuntimeError('q2_origin_stability_window_unavailable')
        if (len({s[3] for s in samples})!=1
                or any(b[1]<=a[1] or b[0]-a[0]>.15 for a,b in zip(samples,samples[1:]))
                or any(max(s[2][i] for s in samples)-min(s[2][i] for s in samples)>.04 for i in range(3))):
            raise RuntimeError('q2_origin_window_unstable_or_reset')
        return samples

    def capture_origin(self):
        samples=self.stable_origin_samples()
        xyz=tuple(median(s[2][i] for s in samples) for i in range(3))
        self.origin=LocalOrigin(Position3D(*xyz),samples[-1][3])
        self.initial_readiness_reasons=[]
        self.event('origin_captured',north=xyz[0],east=xyz[1],resting_base_down=xyz[2],
            reference='median_observed_ground_NED; relative_NEU_Z_up; fixed_until_shutdown',
            samples=len(samples),window_host_s=samples[-1][0]-samples[0][0],
            span_m=[max(s[2][i] for s in samples)-min(s[2][i] for s in samples) for i in range(3)])

    def stamp_for(self,key,raw):
        self.source_key=key
        try:return self.stamp(raw)
        finally:self.source_key=None

    def stamp(self, raw):
        link=self.time_link
        maximum={'status':1.5,'land':1.5,'ack':.25,'position':.25}.get(self.source_key,.15)
        source=link.decode(raw,time.monotonic(),maximum_age_s=maximum)
        host=link.watchdog_host_at(source.seconds)
        if host is None:raise ValueError('source_not_bracketed_by_host_clock')
        return Timestamp(host-self.source_clock_guard_s,self.clock.now().clock_id)

    def fresh(self,key,maximum):
        if key=='sync' and self.time_link.direct_sim:
            return self.time_link.valid(time.monotonic())
        return super().fresh(key,maximum)

    def command(self,command,**params):
        super().command(command,**params)
        if command==400 and params=={'param1':1.0}:
            self.pending.update(retries=0,last_send=self.pending['sent'])

    def _begin_prestream(self):
        # Loiter restoration may need fresh preflight samples before capture.
        self.stage='ORIGIN_WAIT'
        self.stage_started=self.clock.now().seconds

    def _service(self):
        if self.stage=='ORIGIN_WAIT':
            try:self.stable_origin_samples()
            except RuntimeError:
                if self.clock.now().seconds-self.stage_started>=8:
                    self.failure='q2_origin_stability_timeout'
                return
            super()._begin_prestream()
            return
        super()._service()
        p=self.pending
        if (self.stage!='ARM_PENDING' or self.failure or self.aborting or not p
                or p['command']!=400 or p['result'] is not None
                or 'retries' not in p or p['retries']>=2):return
        now=self.clock.now().seconds
        s=self.messages.get('status');land=self.messages.get('land')
        # BEST_EFFORT can lose a one-shot command. Retry only the same ordinary
        # arm request, on fresh grounded/unarmed Offboard evidence. Preserve the
        # original transaction deadline/watermark; ACK + armed state still required.
        if (now-p['last_send']<.5 or now-p['sent']>=5 or not self.link_valid()
                or not self.fresh('sync',2) or not s or not land
                or s.arming_state!=1 or s.nav_state!=14 or s.failsafe
                or getattr(s,'gcs_connection_lost',True)
                or not land.landed or not land.ground_contact):return
        p['retries']+=1;p['last_send']=now
        self.transport.publish('command',timestamp=int(self.wall_time()*1e6),command=400,
            target_system=s.system_id,target_component=s.component_id,
            source_system=245,source_component=191,from_external=True,
            param1=1.0,param2=0.0,confirmation=p['retries'])
        self.event('arm_command_retransmitted',confirmation=p['retries'],
                   transaction_started_host_s=p['sent'])


class SimulationRosTransport(RosTransport):
    """Only wire timestamps use sim time; host wall-jump guards stay real."""
    def __init__(self,link,**kwargs):
        self.time_link=link
        self.wire=[]
        super().__init__(**kwargs)

    def publish(self,key,**fields):
        if key in ('heartbeat','reference','command'):
            if not self.time_link.valid(time.monotonic()):
                # AUTO_LAND must still be available on a frozen sim clock.
                if key!='command':return
            fields['timestamp']=int(self.time_link.now().seconds*1e6)
        result=super().publish(key,**fields)
        self.wire.append(dict(key=key,host_s=time.monotonic(),fields=clean_json(fields)))
        return result


class ObservedPort:
    evidence_kind='px4_sitl_camera'
    def __init__(self,runtime): self.runtime=runtime
    def __getattr__(self,name):return getattr(self.runtime.backend,name)
    def read_telemetry(self):
        r=self.runtime; b=r.backend
        t=b.read_telemetry()
        sample=r.latest_pose
        if sample is None or not r.link.valid(time.monotonic()) or r.pose_failure:
            return replace(t, received_at=r.link.now(), source_timestamp=None,
                           position=Measurement(None,DataQuality.INVALID,'observed_pose_unavailable'),
                           velocity=Measurement(None,DataQuality.INVALID,'observed_pose_unavailable'),
                           yaw=Measurement(None,DataQuality.INVALID,'observed_pose_unavailable'))
        stamp,pose,velocity=sample
        current=r.link.now()
        quality=DataQuality.VALID if b.telemetry_valid() and not b.failure and 0<=current.seconds-stamp.seconds<=.15 else DataQuality.INVALID
        reason=None if quality==DataQuality.VALID else 'odometry_or_position_stale_invalid'
        return Telemetry(current,stamp,Measurement(pose.position,quality,reason),Measurement(Velocity3D(*velocity),quality,reason),
                         yaw=Measurement(Yaw(pose.heading),quality,reason), connection=t.connection,flight_state=t.flight_state)
    def mission_status(self):
        r=self.runtime;b=r.backend;s=b.mission_status()
        contact=None
        if s.contact_timestamp is not None:
            sim=r.link.sim_at(s.contact_timestamp.seconds+b.source_clock_guard_s)
            if sim is not None:contact=Timestamp(sim,r.link.clock_id)
        stamp=self.read_telemetry().source_timestamp
        if stamp is None:
            return replace(s,reference_frame=None,height_reference=None,contact_timestamp=None)
        return replace(s,timestamp=stamp,
                       reference_frame='local_z_up',height_reference='ground_plane_z0',contact_timestamp=contact)
    def send_visual_reference(self,ref):
        b=self.runtime.backend
        return b.send_visual_reference(replace(ref,trajectory=replace(ref.trajectory,timestamp=b.clock.now())))


def confirm_shutdown(backend, reason, timeout=65):
    """Keep reception alive after the existing stop path loses its link.

    Never manufacture a landing confirmation or send commands across a lost
    link. PX4's configured failsafe remains responsible while disconnected.
    """
    if supervise_stop(backend,reason):return True
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        with backend.lock:
            status=backend.messages.get('status');land=backend.messages.get('land')
            if (status is not None and land is not None and backend.fresh('status',1.5)
                    and backend.fresh('land',1.5) and status.arming_state==1 and land.landed):
                backend.event('q2_shutdown_landed_disarmed_observed')
                return True
        time.sleep(.1)
    return False


class LiveRuntime:
    def __init__(self, config, output, *, flight=False, perception='configs/perception.yaml'):
        import numpy as np
        self.np=np
        self.config=config;self.output=Path(output);self.output.mkdir(parents=True,exist_ok=False)
        self.flight=flight;self.env=inspect_sitl(dds_timesync=False)
        self.link=SimTimeLink(direct_sim=True)
        self.transport=SimulationRosTransport(self.link,extra_topics=EXTRA_TOPICS)
        self.backend=ClockedVisualPX4Backend(self.transport,self.link,authorized=flight,sitl_evidence=self.env)
        self.poses=ObservedPoseBuffer();self.latest_pose=None
        self.observed_samples=deque(maxlen=300)
        self.pending_inputs=deque()
        self.dds_arrivals={k:[] for k in ('position','odometry','status','land','ack')}
        self.dds_source_last={}
        self.ready_host=None;self.startup_errors=Counter()
        self.origin=None;self.pose_failure=None;self.last_attitude_reset=None
        self.inbox=ObservationInbox();self.detector_cfg=perception_config(perception)
        if any(abs(a-b)>1e-9 for a,b in zip(self.detector_cfg['camera_translation_body_m'],config.control.camera_translation_body_m)):
            raise ValueError('mission/perception camera mounting mismatch')
        self.calibration=None;self.calibration_signature=None
        self.counts=Counter();self.image_times=[];self.clock_rows=[];self.arrivals={k:[] for k in EXTRA_TOPICS}
        self.ages=[];self.latencies=[];self.errors=Counter();self.pending_frame=None
        self.images_enabled=True;self.last_image_received=None;self.last_image_stamp=None
        self.saved_at=-math.inf;self.preview=None;self.preview_lock=threading.Lock()
        self.frame_file=(self.output/'perception.jsonl').open('x')
        self.raw_file=(self.output/'observed_extra.jsonl').open('x')
        self.mission_file=(self.output/'mission.jsonl').open('x')
        self.time_file=(self.output/'clocks.jsonl').open('x')
        self.vision_file_lock=threading.Lock()
        import cv2
        cv2.setNumThreads(1)  # Avoid 16 OpenCV workers starving ROS/Gazebo.
        real_detector=BalloonDetector(self.detector_cfg)
        runtime=self
        class RecordingDetector:
            def process(self,*args):
                result,masks,annotated=real_detector.process(*args)
                with runtime.vision_file_lock:
                    runtime.frame_file.write(json.dumps(result.to_dict(),allow_nan=False)+'\n')
                    runtime.frame_file.flush()
                with runtime.preview_lock:
                    runtime.preview=(args[0],annotated,result)
                return result,masks,annotated
        self.worker=DetectorWorker(RecordingDetector(),self.inbox)
        self.port=ObservedPort(self)
        self.transport.receiver=self.receive
        dump(self.output/'effective_config.json',dict(mission=asdict(config),perception=self.detector_cfg,environment=self.env,
            clocks=dict(fsm='Gazebo simulation /clock',px4_watchdogs='host-monotonic',
                mapping='UXRCE_DDS_SYNCT=0: DDS source equals PX4 hrt/Gazebo sim; every source checked against bridged Clock.sim',
                interpolation='linear position + shortest arc SLERP, atomic estimator odometry; max bracket .10 s, no extrapolation',
                clock_residual_gate_s=.04,maximum_offset_step_s=.02,clock_stale_host_s=.15,
                rate_gate='reported only in shared Gazebo epoch; no wall/sim equivalence assumed',
                timing_uncertainty='engineering acceptance .04 s, not certified network delay bound',
                end_to_end_latency='capture mapped through observed /clock host pairs; includes bounded unknown clock bridge delay; not exposure calibrated'),
            reference='NEU relative to observed initial estimator pose, Z up; not absolute floor height',
            collision_instrumentation='No contact sensor. Positive conservative estimated proxy, tilt/velocity/volume supervision; independent geometric reference evaluated separately. No absolute no-contact certification.',
            pose_uncertainty='relative engineering allowances 0.03m and 0.03rad; not EKF covariance guarantees',
            geometry_input_isolation='No truth, scenario model IDs or target coordinates read by this module'))

    def receive(self,key,m):
        host=time.monotonic()
        with self.backend.lock:
            self.flush_pending_inputs(host)
            if key in self.dds_arrivals:
                self.dds_arrivals[key].append(host)
                source=int(m.timestamp_sample if key in ('position','odometry') else m.timestamp)*1e-6
                previous=self.dds_source_last.get(key)
                if previous is not None and source<previous:
                    self.backend.failure='raw_source_regression:'+key
                    self.errors[self.backend.failure]+=1
                    return
                self.dds_source_last[key]=source
                if self.link.sim is not None and source>self.link.sim:
                    self.pending_inputs.append((host,key,m,source))
                    return
            return self._receive(key,m,received_host=host)

    def flush_pending_inputs(self,host):
        pending=self.pending_inputs;self.pending_inputs=deque()
        for received,key,message,source in pending:
            if host-received>.15:
                self.backend.failure='source_wait_for_clock_timeout'
                self.errors['source_wait_for_clock_timeout']+=1
            elif self.link.sim is not None and source<=self.link.sim:
                self._receive(key,message,received_host=received)
            else:self.pending_inputs.append((received,key,message,source))

    def select_observed_pose(self):
        # Different DDS topics may arrive out of order. Preserve source stamps;
        # publish a pose to the FSM only after /clock reaches its capture time.
        if self.link.sim is None:return
        self.latest_pose=next((sample for sample in reversed(self.observed_samples)
                               if sample[0].seconds<=self.link.sim),None)

    def _receive(self,key,m,*,received_host=None):
        b=self.backend
        if key not in EXTRA_TOPICS:
            host=time.monotonic() if received_host is None else received_host
            if key=='sync':
                # Sync status has its own hrt/protocol semantics. Do not apply
                # the sensor-stream monotonicity check to its DDS header.
                self.link.sync(m.timestamp,m.estimated_offset,host,m.source_protocol)
                b.raw.append(dict(topic='sync',received_monotonic_s=host,px4_ros_timestamp_us=int(m.timestamp),
                    estimated_offset=int(m.estimated_offset),observed_offset=int(m.observed_offset),
                    remote_timestamp=int(m.remote_timestamp),source_protocol=int(m.source_protocol),
                    reconstructed_source_us=int(m.timestamp)+int(m.estimated_offset),clock_problem=self.link.problem))
                if m.source_protocol==2 and self.link.valid(host):
                    b.messages[key]=m;b.received[key]=b.clock.now();b.source[key]=b.clock.now()
                return
            if key=='position':self.link.observe_source(key,m.timestamp_sample,host)
            # Discovery can deliver DDS samples before /clock subscriptions
            # exist. They are recorded as rejected startup input, never armed.
            if not self.link.valid(host):
                (self.startup_errors if self.ready_host is None else self.errors)[self.link.problem]+=1
                return
            try:b.stamp_for(key,m.timestamp_sample if key=='position' else m.timestamp)
            except ValueError as exc:
                b.raw.append(dict(topic='rejected_source',key=key,px4_ros_timestamp_us=int(m.timestamp),
                    source_us=int(m.timestamp_sample if key=='position' else m.timestamp),
                    received_monotonic_s=host,sim_s=self.link.sim,reason=str(exc)))
                if self.ready_host is None:
                    self.startup_errors[str(exc)]+=1;return
                self.errors['backend_source:'+str(exc)]+=1
            b.receive(key,m)
            return
        host=time.monotonic() if received_host is None else received_host
        self.arrivals[key].append(host)
        row=dict(topic=key,host_s=host)
        for field in m.get_fields_and_field_types():
            value=getattr(m,field)
            row[field]=value.tolist() if hasattr(value,'tolist') else list(value) if isinstance(value,(tuple,list)) else value
        self.raw_file.write(json.dumps(clean_json(row),allow_nan=False)+'\n')
        if key=='attitude':
            try:
                euler(tuple(m.q))
                if self.last_attitude_reset is not None and m.quat_reset_counter!=self.last_attitude_reset:
                    self.pose_failure='attitude_estimator_reset'
                self.last_attitude_reset=m.quat_reset_counter
            except ValueError as exc:self.pose_failure=str(exc)
        elif key=='odometry':
            try:
                self.link.observe_source(key,m.timestamp_sample,host)
                stamp=self.link.decode(m.timestamp_sample,host)
                if m.pose_frame!=1 or m.velocity_frame!=1: raise ValueError('odometry_must_be_NED')
                if not b.telemetry_valid(): raise ValueError('local_position_validity_unavailable')
                if self.origin is None:
                    p=b.messages['position'];self.origin=Position3D(p.x,p.y,p.z)
                p=LocalOrigin(self.origin,()).from_ned(Position3D(*map(float,m.position)))
                q=tuple(m.q);roll,pitch,yaw=euler(q)
                self.poses.push(stamp.seconds,(p.x,p.y,p.z),q,m.reset_counter)
                pose=BodyPose(stamp,p,yaw,roll,pitch,.03,.03)
                self.observed_samples.append((stamp,pose,(float(m.velocity[0]),float(m.velocity[1]),-float(m.velocity[2]))))
                self.select_observed_pose()
            except (ValueError,AttributeError) as exc:
                self.errors[str(exc)]+=1
                if self.poses.failure:self.pose_failure=self.poses.failure
        else:
            # Store observed safety measurements without routing through Q1 stamp handling.
            b.messages[key]=m; b.received[key]=b.clock.now()

    def initialize(self):
        from sensor_msgs.msg import Image,CameraInfo
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
        self.transport.discover();self.backend.connect()
        dump(self.output/'interfaces.json',self.transport.endpoint_report)
        node=self.transport.node
        reliable_latest=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)
        qos_evidence={}
        for topic in ('/clock','/q2/camera/image_raw'):
            publishers=node.get_publishers_info_by_topic(topic)
            qos_evidence[topic]=[dict(node=e.node_name,type=e.topic_type,qos=str(e.qos_profile)) for e in publishers]
            if len(publishers)!=1 or publishers[0].qos_profile.reliability!=ReliabilityPolicy.RELIABLE:
                raise RuntimeError('camera_clock_reliable_publisher_required:'+topic)
        dump(self.output/'camera_clock_qos.json',qos_evidence)
        def clock(m):
            host=time.monotonic();sim=m.clock.sec+m.clock.nanosec*1e-9
            with self.backend.lock:
                self.link.clock(sim,host)
                self.flush_pending_inputs(host)
                self.select_observed_pose()
            if not self.clock_rows or host-self.clock_rows[-1][0]>=.05:
                self.clock_rows.append((host,sim));self.time_file.write(json.dumps(dict(host_s=host,sim_s=sim,rate=self.link.rate(),problem=self.link.problem))+'\n')
        def info(m):
            try:
                cal=Calibration(m.width,m.height,tuple(m.k),tuple(m.d),m.header.frame_id)
                signature=asdict(cal)
                if self.calibration_signature is not None and signature!=self.calibration_signature:raise ValueError('calibration_changed')
                if (cal.width,cal.height)!=(640,480) or abs(cal.k[0]-269.968166)>.01 or abs(cal.k[4]-269.968185)>.01 or any(cal.d):
                    raise ValueError('camera_model_calibration_mismatch')
                if self.calibration_signature is None:dump(self.output/'calibration.json',signature)
                self.calibration_signature=signature;self.calibration=cal
            except ValueError as exc:self.errors[str(exc)]+=1;self.calibration=None
        def image(m):
            host=time.monotonic();self.counts['image_received']+=1;self.image_times.append(host)
            stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            self.last_image_received=host;self.last_image_stamp=stamp
            if not self.images_enabled: self.counts['injected_image_drop']+=1;return
            if self.calibration is None:self.errors['no_calibration']+=1;return
            if m.header.frame_id!=self.calibration.frame_id:self.errors['camera_frame_mismatch']+=1;return
            try:
                data=rgb_bytes(m.width,m.height,m.encoding,m.step,m.data)
                rgb=self.np.frombuffer(data,self.np.uint8).reshape(m.height,m.width,3)
                self.worker.submit(rgb,self.calibration,stamp,host,self.link.sim if self.link.valid(host) else float('nan'))
            except (ValueError,RuntimeError) as exc:self.errors[str(exc)]+=1
        self.subscriptions=[node.create_subscription(Clock,'/clock',clock,reliable_latest),
            node.create_subscription(CameraInfo,'/q2/camera/camera_info',info,qos_profile_sensor_data),
            node.create_subscription(Image,'/q2/camera/image_raw',image,reliable_latest)]
        self.worker.start();self.transport.start(self.backend.service)

    def packet(self):
        with self.backend.lock:return self._packet()

    def _packet(self):
        host=time.monotonic();frame=self.inbox.take()
        if frame is not None:
            if self.pending_frame is not None:self.counts['alignment_overwrite']+=1
            self.pending_frame=frame
        frame=self.pending_frame
        if frame is None:return None
        if not self.link.valid(host):self.errors[self.link.problem]+=1;self.pending_frame=None;return None
        if frame.image_stamp_s is None or not 0<=self.link.sim-frame.image_stamp_s<=self.config.tracking.max_age_s:
            self.errors['image_stale_or_future']+=1;self.pending_frame=None;return None
        stamp=Timestamp(frame.image_stamp_s,self.link.clock_id)
        pose=self.poses.at(stamp)
        if pose is None:
            if self.link.sim-frame.image_stamp_s>.12:self.errors['no_pose_bracket']+=1;self.pending_frame=None
            return None
        self.pending_frame=None;self.counts['associated']+=1
        self.ages.append(self.link.sim-frame.image_stamp_s)
        capture_host=self.link.host_at(frame.image_stamp_s)
        if capture_host is not None:self.latencies.append((host-capture_host)*1000)
        return VisualPacket(frame,stamp,pose,True)

    def save_preview(self,mission,host):
        if host-self.saved_at<5:return
        with self.preview_lock:preview=self.preview
        if preview is None:return
        import cv2
        rgb,annotated,frame=preview
        annotated=annotated.copy()
        text=f'{mission.phase.value} | target {mission.target_id} | hold {mission.hover.duration_s:.1f}s | visits {len(mission.visits)}'
        cv2.putText(annotated,text,(8,22),cv2.FONT_HERSHEY_SIMPLEX,.43,(255,255,255),1)
        base=f'frame_{frame.sequence:06d}'
        if (self.output/(base+'_original.png')).exists():return
        save_png(self.output/(base+'_original.png'),self.calibration.width,self.calibration.height,rgb.tobytes())
        save_png(self.output/(base+'_annotated.png'),self.calibration.width,self.calibration.height,annotated.tobytes())
        # Current headless monitor may be replaced; archived frame PNGs never are.
        (self.output/'index.html').write_text(f'<meta http-equiv="refresh" content="2"><p>{text}; clearance PROXY, not certified</p><img src="{base}_annotated.png">')
        self.saved_at=host

    def safety(self):
        b=self.backend;host=time.monotonic();battery=b.messages.get('battery')
        fraction=None
        if battery and 'battery' in b.received and host-b.received['battery'].seconds<2:
            if battery.connected and math.isfinite(battery.remaining) and battery.remaining>=0:fraction=float(battery.remaining)
        # Controlled-volume and corridors are a required CLI attestation after
        # separate geometry audit; these are not derived from absence of detections.
        return SafetyContext(True,True,True,False,False,fraction,
            self.link.valid(host) and not self.pose_failure and self.transport.error is None and self.worker.error is None)

    def startup_ready(self):
        return (self.latest_pose is not None and self.calibration is not None and self.counts['associated']>=5
                and self.link.valid(time.monotonic()) and self.backend.link_valid() and self.backend.failure is None)

    def execute(self, *, duration=35, cancel_after=None, drop_after=None, drop_duration=2):
        mission=None
        tracker=Tracker(self.config.tracking)
        cancelled=[False];old={s:signal.signal(s,lambda *_:cancelled.__setitem__(0,True)) for s in (signal.SIGINT,signal.SIGTERM)}
        started=time.monotonic();initial_sim=None;failure=None;passive_rows=0;loss_checked=False
        try:
            self.initialize()
            deadline=time.monotonic()+15
            while time.monotonic()<deadline and not self.startup_ready():
                self.packet();time.sleep(.02)
            if not self.startup_ready():
                raise RuntimeError('bounded_startup_readiness_failed:'+str(self.backend.failure or self.link.problem))
            self.ready_host=time.monotonic()
            self.startup_errors.update(self.errors);self.errors.clear()
            mission=BalloonMission(self.config,self.port,self.link)
            dump(self.output/'initial_state.json',dict(backend=report(self.backend,self.transport,self.env),clock_valid=self.link.valid(time.monotonic()),
                pose_failure=self.pose_failure,pose=asdict(self.latest_pose[1])))
            if self.flight:
                if self.config.profile.name!='development':raise RuntimeError('official_profile_flight_blocked')
                if not self.link.valid(time.monotonic()):raise RuntimeError('clock_not_ready')
                if (not self.backend.link_valid() or self.backend.messages['status'].failsafe
                        or self.backend.messages['status'].gcs_connection_lost
                        or self.backend.messages['status'].arming_state!=1
                        or not self.backend.messages['land'].landed):raise RuntimeError('ground_gcs_safety_not_ready')
                if self.errors.get('camera_model_calibration_mismatch'):raise RuntimeError('camera_calibration_not_ready')
                # Existing Q1 prepare() restores idle loiter after an auto-disarm
                # that retained Offboard selection, then rechecks full preflight
                # BEFORE prestream/arming. Do not bypass that supervised path.
                prepare(self.backend,cancelled)
                with self.backend.lock:
                    self.origin=self.backend.origin.ned;self.poses=ObservedPoseBuffer();self.latest_pose=None;self.observed_samples.clear()
                # Atomic odometry arrives at 50Hz; keep the already authorized ground hold alive.
                end=time.monotonic()+.3
                while time.monotonic()<end:
                    with self.backend.lock:
                        self.backend.reference_received=self.backend.clock.now().seconds
                    time.sleep(.02)
                mission.start()
            start=time.monotonic();initial_sim=self.link.now().seconds;due=start
            while (not mission.terminal if self.flight else time.monotonic()-start<duration):
                host=time.monotonic();elapsed=host-start
                self.images_enabled=not (drop_after is not None and drop_after<=elapsed<drop_after+drop_duration)
                packet=self.packet()
                if self.flight:
                    with self.backend.lock:
                        if self.backend.failure or not self.link.valid(time.monotonic()):
                            raise RuntimeError('runtime_supervision:'+str(self.backend.failure or self.link.problem))
                        if cancelled[0] or cancel_after is not None and elapsed>=cancel_after:mission.cancel()
                        pose=self.latest_pose[1] if self.latest_pose else None
                        row=mission.tick(packet,safety=self.safety(),pose=pose)
                else:
                    if packet:tracker.update(packet,self.link.now())
                    fresh=tracker.last_stamp is not None and self.link.sim-tracker.last_stamp<=self.config.tracking.max_gap_s
                    if not self.images_enabled and not fresh:loss_checked=True
                    row=dict(timestamp_s=self.link.now().seconds,state='PASSIVE',tracks=tracker.snapshot(),
                             packet=asdict(packet) if packet else None,visual_fresh=fresh,
                             pose=asdict(self.latest_pose[1]) if self.latest_pose else None,
                             readiness_reasons=self.backend.initial_reasons(),clock_valid=self.link.valid(host))
                    passive_rows+=1
                    if cancelled[0]:break
                if row:
                    row.update(host_s=host,sim_s=self.link.sim,images_enabled=self.images_enabled,
                               pose_failure=self.pose_failure,clock_problem=self.link.problem,
                               image_pose=asdict(packet.pose) if packet else None,
                               observed_pose=asdict(self.latest_pose[1]) if self.latest_pose else None)
                    self.mission_file.write(json.dumps(clean_json(row),allow_nan=False)+'\n');self.mission_file.flush()
                self.save_preview(mission,host)
                if self.flight and elapsed>2*self.config.limits.global_timeout_s+90:raise RuntimeError('host_global_timeout')
                due+=1/self.config.control_hz
                if host-due>.1:due=host
                time.sleep(max(0,due-time.monotonic()))
            self.duration_host=time.monotonic()-start;self.duration_sim=self.link.now().seconds-initial_sim
        except (Exception,KeyboardInterrupt) as exc:
            failure=str(exc) or 'operator_cancelled'
            self.duration_host=time.monotonic()-started
            self.duration_sim=self.link.sim-initial_sim if initial_sim is not None else None
        finally:
            if self.flight and self.backend.stage not in ('IDLE','CLOSED'):
                confirm_shutdown(self.backend,failure or 'q2_runtime_shutdown')
            self.worker.close()
            for s,h in old.items():signal.signal(s,h)
            b=self.backend
            status=b.messages.get('status');land=b.messages.get('land')
            hb=[r['host_s'] for r in self.transport.wire if r['key']=='heartbeat']
            frequency=lambda t:(len(t)-1)/(t[-1]-t[0]) if len(t)>1 else None
            summary=dict(result=mission.phase.value if self.flight and mission else 'NOT_STARTED' if self.flight else 'PASSIVE',execution_error=failure,
                visits=mission.visits if mission else [],failures=mission.failures if mission else [],events=[asdict(e) for e in mission.events] if mission else [],
                duration_host_s=self.duration_host,duration_sim_s=self.duration_sim,
                counts=dict(self.counts),errors=dict(self.errors),pose_failure=self.pose_failure,
                camera_frequency_hz=frequency(self.image_times),extra_frequency_hz={k:frequency(v) for k,v in self.arrivals.items()},
                dds_reception_frequency_hz={k:frequency(v) for k,v in self.dds_arrivals.items()},
                heartbeat_frequency_hz=frequency(hb),maximum_heartbeat_gap_s=max((b-a for a,b in zip(hb,hb[1:])),default=None),
                observation_age_sim_s=metric(self.ages),capture_to_decision_host_ms=metric(self.latencies),
                pose_bracket_s=metric(self.poses.brackets),px4_gazebo_clock_residual_s=metric([abs(v) for v in self.link.residuals]),
                xrce_offset_step_s=metric(self.link.offset_steps),simulation_rate=self.link.rate(),clock_valid=self.link.valid(time.monotonic()),
                image_interruption_invalidation_observed=loss_checked,passive_decision_rows=passive_rows,
                worker_error=self.worker.error,vision_jobs_dropped=self.worker.dropped,inbox_dropped=self.inbox.dropped,
                backend=self.backend_report(),
                startup_errors=dict(self.startup_errors),ready_host_s=self.ready_host,
                rejected_sync=self.link.rejected_sync,sync_repetitions=self.link.sync_repetitions,
                final_landed=land.landed if land and b.fresh('land',1.5) else None,
                final_disarmed=status.arming_state==1 if status and b.fresh('status',1.5) else None,
                real_hardware_commands_sent=0,official_profile_flight_executed=False)
            dump(self.output/'summary.json',summary)
            with (self.output/'telemetry.jsonl').open('x') as stream:
                for row in b.raw:stream.write(json.dumps(clean_json(row),allow_nan=False)+'\n')
            dump(self.output/'heartbeat.json',hb)
            dump(self.output/'dds_receptions.json',self.dds_arrivals)
            with (self.output/'wire_messages.jsonl').open('x') as stream:
                for row in self.transport.wire:stream.write(json.dumps(row,allow_nan=False)+'\n')
            with b.lock:b.disconnect()
            self.transport.close()
            for stream in (self.frame_file,self.raw_file,self.mission_file,self.time_file):stream.close()
        return summary

    def backend_report(self):
        value=report(self.backend,self.transport,self.env)
        value.update(clock='host monotonic watchdogs; source PX4/Gazebo hrt mapped through observed /clock pairs',
                     simulation_clock='Gazebo /clock; DDS_SYNCT=0; camera/PX4 atomic pose share simulation epoch')
        return value
