"""Offline visual-PX4 interface probe using an in-memory transport, never ROS."""
from types import SimpleNamespace as NS
from p2_drone.core.clock import ManualClock
from p2_drone.core.types import Position3D,Yaw
from p2_drone.balloon.pose import BodyPose,norm
from p2_drone.balloon.control import VisualController
from p2_drone.adapters.px4.visual import VisualPX4Backend
from p2_drone.adapters.px4.coordinates import LocalOrigin,reset_signature


class MemoryTransport:
    def __init__(self): self.sent=[];self.receiver=None
    def publish(self,key,**fields): self.sent.append((key,fields))


def make_probe_backend():
    clock=ManualClock(100.,'probe-host')
    transport=MemoryTransport()
    backend=VisualPX4Backend(transport,clock=clock,wall_time=lambda:clock.now().seconds+1000,
        authorized=True,sitl_evidence={'model':'synthetic_messages_only'},source_clock_guard_s=0.)
    position=NS(timestamp=1100000000,timestamp_sample=1100000000,x=0.,y=0.,z=-1.2,vx=0.,vy=0.,vz=0.,
        xy_valid=True,z_valid=True,v_xy_valid=True,v_z_valid=True,heading=.3,heading_good_for_control=True,
        xy_reset_counter=0,z_reset_counter=0,vxy_reset_counter=0,vz_reset_counter=0,heading_reset_counter=0,ref_timestamp=1)
    status=NS(timestamp=1100000000,arming_state=2,nav_state=14,failsafe=False,system_id=1,component_id=1)
    land=NS(timestamp=1100000000,landed=False,ground_contact=False)
    backend.connect()
    backend.origin=LocalOrigin(Position3D(0,0,0),reset_signature(position))
    backend.stage='ACTIVE'  # Injected status only. Never prepare(), command() or real transport.
    def refresh():
        stamp=int((clock.now().seconds+1000)*1e6)
        position.timestamp=position.timestamp_sample=stamp;status.timestamp=land.timestamp=stamp
        for key,message in [('position',position),('status',status),('land',land)]:backend.receive(key,message)
    refresh()
    return backend,transport,clock,position,refresh


def probe():
    from p2_drone.balloon.config import ControlConfig
    backend,transport,clock,position,refresh=make_probe_backend()
    controller=VisualController(ControlConfig())
    for _ in range(20):
        refresh()
        pose=BodyPose(clock.now(),backend.read_telemetry().position.value,position.heading,0.,0.)
        reference=controller.move(pose,(.1,0,.05),.2,.05,clock.now())
        backend.send_visual_reference(reference)
        backend.service()
        clock.advance(.05)
    commands=[v for k,v in transport.sent if k=='command']
    heartbeats=[v for k,v in transport.sent if k=='heartbeat']
    references=[v for k,v in transport.sent if k=='reference']
    assert not commands and len(heartbeats)==20 and len(references)==20
    assert references[-1]['yaw']>position.heading
    assert references[-1]['position'][2]<0
    return dict(result='PASS_INTERFACE_MEMORY_TRANSPORT',backend_stage_injected=True,
        heartbeat_count=len(heartbeats),reference_count=len(references),flight_command_count=len(commands),
        nominal_heartbeat_hz=20.,published_heading_rad=references[-1]['yaw'],ned_position_m=references[-1]['position'],
        actual_ros_initialization=False,actual_flight=False,official_clearance_validated=False,
        limitations=['Pose/image clock mapping requires Q2-04 verification','Full observed attitude required for reliable body compensation','This transport cannot access aircraft or DDS'])


def camera_probe(image_path,calibration_path):
    """Archived real camera pixels + explicitly injected pose/time fixtures."""
    import cv2,json
    from pathlib import Path
    from p2_drone.perception.geometry import Calibration
    from p2_drone.perception.detector import BalloonDetector,load_config as load_perception
    from p2_drone.balloon.config import load_config
    from p2_drone.balloon.integration import ObservationInbox,ImageClockMapping,align_frame
    from p2_drone.balloon.pose import PoseBuffer
    from p2_drone.balloon.tracking import Tracker
    data=json.loads(Path(calibration_path).read_text());data=data.get('camera_info',data)
    cal=Calibration(data['width'],data['height'],tuple(data['k']),tuple(data['d']),data['frame_id'])
    bgr=cv2.imread(str(image_path))
    if bgr is None: raise ValueError('missing archived image')
    rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
    detector=BalloonDetector(load_perception('configs/perception.yaml'))
    config=load_config('configs/balloon_mission.yaml')
    assert tuple(config.control.camera_translation_body_m)==tuple(detector.config['camera_translation_body_m'])
    tracker=Tracker(config.tracking)
    poses=PoseBuffer();inbox=ObservationInbox()
    backend,transport,clock,position,refresh=make_probe_backend()
    position.heading=0.;refresh()
    mapping=ImageClockMapping('offline-indexed-camera','probe-host',100.,101.)
    for source in (0.,.1,.2):
        if source:clock.advance(.1)
        refresh()
        telemetry=backend.read_telemetry()
        poses.push(BodyPose(clock.now(),telemetry.position.value,position.heading,0.,0.))
        frame,_,_=detector.process(rgb,cal,source)
        inbox.put(frame)
        packet=align_frame(inbox.take(),clock.now(),mapping,poses)
        tracker.update(packet,clock.now())
    confirmed=[t for t in tracker.tracks.values() if t.hits>=3]
    assert len(confirmed)==3
    target=min(confirmed,key=lambda t:norm(t.position_local_m))
    tracker.select(target.identity)
    reference=VisualController(config.control).target(target,poses.samples[-1],config.profile,.05,clock.now(),advance=False)
    backend.send_visual_reference(reference);backend.service()
    assert not any(k=='command' for k,_ in transport.sent)
    return dict(result='PASS_ARCHIVED_PIXELS_TO_TRACKING_TO_MEMORY_PX4_REFERENCE',colors=sorted(t.color for t in confirmed),
        confirmed_tracks=len(confirmed),selected_id=target.identity,flight_commands=0,
        image=str(image_path),pose_and_clock='explicit synthetic fixtures; no live alignment claim',
        actual_ros=False,actual_flight=False)
