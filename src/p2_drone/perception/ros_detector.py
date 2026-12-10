"""Read-only ROS image subscriber and headless evidence viewer; no flight interface."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import time


from .detector import BalloonDetector, load_config
from .geometry import Calibration
from .image import rgb_bytes, save_png


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')


def main(argv=None):
    import cv2
    import numpy as np
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('configs/perception.yaml'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=25)
    parser.add_argument('--save-interval', type=float, default=5)
    parser.add_argument('--images', type=Path, help='Offline PNG or directory; no freshness claim')
    parser.add_argument('--calibration', type=Path, help='Offline calibration JSON (CameraInfo or Q2-01 summary)')
    args=parser.parse_args(argv)
    if any(not math.isfinite(v) or v<=0 for v in (args.duration,args.save_interval)):
        parser.error('duration and save interval must be positive finite')
    if args.images and not args.calibration: parser.error('--images requires --calibration')
    cfg=load_config(args.config)
    args.output.mkdir(parents=True,exist_ok=False)
    write_json(args.output/'config.json',cfg)
    config_sha=hashlib.sha256(args.config.read_bytes()).hexdigest()
    detector=BalloonDetector(cfg)
    state=dict(frames_processed=0,valid_frames=0,valid_detections=0,invalid_detections=0,
               invalid_reasons=Counter(),colors=Counter(),stream_events=[],saved_images=[],calibration_errors=[])
    latencies=[]
    arrivals=[]
    stamps=[]
    started=time.monotonic()
    last_image=None
    last_saved=-math.inf
    calibration=None
    calibration_signature=None
    out=(args.output/'observations.jsonl').open('x')

    def consume(rgb,cal,stamp,received,current_sim,clock_valid=True,source_frame=None):
        nonlocal last_saved,last_image
        # A stopped /clock is not proof of image freshness. Reject until both streams recover.
        if not clock_valid:
            current_sim=float('nan')
        if source_frame is not None and source_frame!=cal.frame_id:
            state['invalid_reasons']['image_info_frame_mismatch']+=1
            return
        result,masks,annotated=detector.process(rgb,cal,stamp,received,current_sim)
        now=time.monotonic()
        if result.valid_frame:
            last_image=received
        state['frames_processed']+=1
        state['valid_frames']+=int(result.valid_frame)
        state['valid_detections']+=sum(o.valid for o in result.observations)
        state['invalid_detections']+=sum(not o.valid for o in result.observations)
        state['invalid_reasons'].update(result.reasons)
        for o in result.observations:
            state['colors'][o.color]+=int(o.valid)
            state['invalid_reasons'].update(o.invalid_reasons)
        arrivals.append(received)
        stamps.append(stamp)
        latencies.append((result.processed_monotonic_s-received)*1000)
        out.write(json.dumps(result.to_dict(),allow_nan=False)+'\n')
        out.flush()
        if (now-last_saved>=args.save_interval and isinstance(rgb,np.ndarray)
                and rgb.dtype==np.uint8 and rgb.shape==(cal.height,cal.width,3)):
            base=f'frame_{state["frames_processed"]:06d}'
            save_png(args.output/f'{base}_original.png',cal.width,cal.height,rgb.tobytes())
            hz=(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 else 0
            cv2.putText(annotated,f'processing {hz:.2f} Hz | frame {result.sequence}',(8,22),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
            save_png(args.output/f'{base}_annotated.png',cal.width,cal.height,annotated.tobytes())
            for color,mask in masks.items():
                save_png(args.output/f'{base}_mask_{color}.png',cal.width,cal.height,np.repeat(mask[:,:,None],3,axis=2).tobytes())
            state['saved_images'].append(base)
            (args.output/'index.html').write_text(f'<html><head><meta http-equiv="refresh" content="2"></head><body><p>{hz:.2f} Hz; source sim {stamp:.3f}s; JSONL contains all processed observations.</p><img src="{base}_original.png"><img src="{base}_annotated.png"></body></html>')
            last_saved=now

    def make_cal(data):
        if data.get('distortion_model','plumb_bob')!='plumb_bob':
            raise ValueError('unsupported distortion model')
        return Calibration(int(data['width']),int(data['height']),tuple(data['k']),tuple(data.get('d',[])),data['frame_id'])

    node=None
    subscriptions=[]
    try:
        if args.images:
            data=json.loads(args.calibration.read_text())
            calibration=make_cal(data.get('camera_info',data))
            paths=sorted(args.images.glob('*.png')) if args.images.is_dir() else [args.images]
            write_json(args.output/'calibration.json',asdict(calibration))
            for i,path in enumerate(paths):
                bgr=cv2.imread(str(path))
                if bgr is None: raise ValueError(f'unreadable image: {path}')
                consume(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB),calibration,float(i),time.monotonic(),None)
        else:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image, CameraInfo
            from rosgraph_msgs.msg import Clock
            rclpy.init()
            node=rclpy.create_node('q2_perception_evidence')
            clock=dict(stamp=None,received=None)
            def receive_clock(msg):
                clock.update(stamp=msg.clock.sec+msg.clock.nanosec*1e-9,received=time.monotonic())
            def info(msg):
                nonlocal calibration,calibration_signature
                try:
                    candidate=make_cal(dict(width=msg.width,height=msg.height,k=list(msg.k),d=list(msg.d),frame_id=msg.header.frame_id,distortion_model=msg.distortion_model))
                    signature=asdict(candidate)
                    if calibration_signature is not None and signature!=calibration_signature:
                        raise ValueError('calibration changed during run')
                    calibration=candidate
                    if calibration_signature is None:
                        write_json(args.output/'calibration.json',signature)
                    calibration_signature=signature
                except ValueError as exc:
                    calibration=None
                    if str(exc) not in state['calibration_errors']: state['calibration_errors'].append(str(exc))
            def image(msg):
                received=time.monotonic()
                if calibration is None:
                    state['invalid_reasons']['waiting_for_calibration']+=1
                    return
                try:
                    data=rgb_bytes(msg.width,msg.height,msg.encoding,msg.step,msg.data)
                    rgb=np.frombuffer(data,np.uint8).reshape(msg.height,msg.width,3)
                except ValueError:
                    state['invalid_reasons']['invalid_rgb_transport']+=1
                    return
                stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                valid_clock=clock['received'] is not None and received-clock['received']<=cfg['stream_timeout_s']
                consume(rgb,calibration,stamp,received,clock['stamp'],valid_clock,msg.header.frame_id)
            subscriptions=[node.create_subscription(Image,'/q2/camera/image_raw',image,qos_profile_sensor_data),
                           node.create_subscription(CameraInfo,'/q2/camera/camera_info',info,qos_profile_sensor_data),
                           node.create_subscription(Clock,'/clock',receive_clock,qos_profile_sensor_data)]
            timeout_active=False
            while time.monotonic()-started<args.duration:
                rclpy.spin_once(node,timeout_sec=.05)
                now=time.monotonic()
                timed_out=now-(last_image if last_image is not None else started)>cfg['stream_timeout_s']
                if timed_out and not timeout_active:
                    state['stream_events'].append(dict(event='stream_timeout',monotonic_s=now))
                if timeout_active and not timed_out:
                    state['stream_events'].append(dict(event='stream_recovered',monotonic_s=now))
                timeout_active=timed_out
    finally:
        out.close()
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        elapsed=time.monotonic()-started
        state.update(observation_wall_seconds=elapsed,opencv_version=cv2.__version__,config_sha256=config_sha,
            processing_frequency_hz=(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 else None,
            processing_latency_mean_ms=float(np.mean(latencies)) if latencies else None,
            processing_latency_p95_ms=float(np.percentile(latencies,95)) if latencies else None,
            first_image_stamp_s=stamps[0] if stamps else None,last_image_stamp_s=stamps[-1] if stamps else None,
            clock_domain='image and /clock: Gazebo simulation; latency, receipt, watchdog: host monotonic' if not args.images else 'offline indexed frames; freshness not evaluated',
            timing_limitation='Latency is local callback receipt to processing completion; excludes exposure, rendering, bridge, DDS queue and network delay.',
            clearance_certified=False,qos='BEST_EFFORT VOLATILE depth=5')
        write_json(args.output/'summary.json',state)
    print(json.dumps(state,indent=2))
    return 0 if state['valid_detections'] and not state['stream_events'] and not state['calibration_errors'] else 2
