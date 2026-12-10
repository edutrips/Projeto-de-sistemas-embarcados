"""Standalone evidence consumer. Subscribes only to camera Image/CameraInfo."""
import argparse
import csv
import json
import math
from pathlib import Path
import time

from .image import StreamHealth, rgb_bytes, save_png


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=25)
    parser.add_argument('--timeout', type=float, default=1)
    parser.add_argument('--save-interval', type=float, default=5)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--image-topic', default='/q2/camera/image_raw')
    parser.add_argument('--info-topic', default='/q2/camera/camera_info')
    args = parser.parse_args(argv)
    if any(not math.isfinite(x) or x<=0 for x in (args.duration,args.timeout,args.save_interval)):
        parser.error('duration/timeout/save-interval must be finite and positive')
    args.output.mkdir(parents=True, exist_ok=False)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    rclpy.init()
    node = rclpy.create_node('q2_camera_evidence')
    health = StreamHealth(args.timeout)
    state = dict(invalid_images=0, errors=[], images=[], camera_info=None, encodings=[], frame_ids=[])
    started = time.monotonic()
    last_saved = -math.inf
    with (args.output/'frames.csv').open('x') as stream:
        writer = csv.writer(stream)
        writer.writerow(['receive_monotonic_seconds','source_sim_seconds','width','height','encoding','step','frame_id'])
        def receive(msg):
            nonlocal last_saved
            now = time.monotonic()
            try:
                if (msg.width,msg.height)!=(args.width,args.height):
                    raise ValueError('unexpected image dimensions')
                if not msg.header.frame_id:
                    raise ValueError('missing frame_id')
                rgb = rgb_bytes(msg.width,msg.height,msg.encoding,msg.step,msg.data)
            except ValueError as error:
                state['invalid_images'] += 1
                if len(state['errors'])<10: state['errors'].append(str(error))
                return
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if not health.accept(stamp,now): return
            for key,value in [('encodings',msg.encoding),('frame_ids',msg.header.frame_id)]:
                if value not in state[key]: state[key].append(value)
            writer.writerow([now,stamp,msg.width,msg.height,msg.encoding,msg.step,msg.header.frame_id])
            if now-last_saved >= args.save_interval:
                name=f'frame_{len(health.source):06d}.png'
                save_png(args.output/name,msg.width,msg.height,rgb)
                state['images'].append(name)
                (args.output/'index.html').write_text(f'<html><head><meta http-equiv="refresh" content="2"></head><body><p>Camera embarcada; amostragem de visualizacao {args.save_interval}s. Frame {len(health.source)}, simulacao {stamp:.3f}s.</p><img src="{name}"></body></html>')
                last_saved=now
        def info(msg):
            state['camera_info']=dict(width=msg.width,height=msg.height,frame_id=msg.header.frame_id,
                                      k=list(msg.k),p=list(msg.p),r=list(msg.r),d=list(msg.d),distortion_model=msg.distortion_model)
        subscriptions = [node.create_subscription(Image,args.image_topic,receive,qos_profile_sensor_data),
                         node.create_subscription(CameraInfo,args.info_topic,info,qos_profile_sensor_data)]
        try:
            while time.monotonic()-started < args.duration:
                rclpy.spin_once(node,timeout_sec=.05)
                health.check(time.monotonic(),started)
        except KeyboardInterrupt:
            state['errors'].append('operator_interrupt')
        finally:
            state.update(health.summary())
            state.update(observation_wall_seconds=time.monotonic()-started,clock_domain='source: Gazebo simulation; reception/watchdog: host monotonic',
                         topics=dict(image=args.image_topic,camera_info=args.info_topic),qos='BEST_EFFORT VOLATILE KEEP_LAST depth=5')
            state['camera_info_valid'] = bool(state['camera_info'] and state['camera_info']['width']==args.width and state['camera_info']['height']==args.height and state['camera_info']['frame_id'] in state['frame_ids'] and state['camera_info']['k'][0]>0 and state['camera_info']['k'][4]>0)
            (args.output/'summary.json').write_text(json.dumps(state,indent=2)+'\n')
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(state,indent=2))
    return 0 if (state['valid_frames'] and not state['invalid_images'] and state['camera_info_valid']
                 and not state['interruptions'] and not state['rejected_timestamps'] and not state['errors']) else 2
