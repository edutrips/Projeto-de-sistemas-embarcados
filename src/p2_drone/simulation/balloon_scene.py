"""Deterministic Q2 assets. No mission or controller inputs are produced here."""
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml

COLORS = {'red': '1 0.02 0.02 1', 'green': '0.02 1 0.02 1', 'blue': '0.02 0.02 1 1'}


def vector(value, size):
    if not isinstance(value, list) or len(value) != size or any(
            isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in value):
        raise ValueError(f'expected {size} finite numbers')
    return value


def load_scene(path):
    cfg = yaml.safe_load(Path(path).read_text())
    if set(cfg) != {'schema_version', 'world', 'floor_size_m', 'camera', 'balloons', 'obstacles'}:
        raise ValueError('unknown/missing scene fields')
    if cfg['schema_version'] != 1 or cfg['world'] != 'q2_balloons':
        raise ValueError('unsupported scene schema/world')
    if not isinstance(cfg['floor_size_m'], (int, float)) or not math.isfinite(cfg['floor_size_m']) or cfg['floor_size_m'] <= 0:
        raise ValueError('floor size must be positive')
    cam = cfg['camera']
    if set(cam) != {'width', 'height', 'frequency_hz', 'horizontal_fov_rad', 'near_m', 'far_m', 'pose_body_flu', 'optical_frame'}:
        raise ValueError('unknown/missing camera fields')
    for key in ('width', 'height'):
        if type(cam[key]) is not int or not 1 <= cam[key] <= 4096:
            raise ValueError('invalid image size')
    for key in ('frequency_hz', 'horizontal_fov_rad', 'near_m', 'far_m'):
        if isinstance(cam[key], bool) or not isinstance(cam[key], (int, float)) or not math.isfinite(cam[key]) or cam[key] <= 0:
            raise ValueError('invalid camera parameter')
    if cam['horizontal_fov_rad'] >= math.pi or cam['near_m'] >= cam['far_m']:
        raise ValueError('invalid FOV/clipping')
    vector(cam['pose_body_flu'], 6)
    if not re.fullmatch('[A-Za-z][A-Za-z0-9_]*', cam['optical_frame']):
        raise ValueError('invalid frame')
    ids = set()
    if not isinstance(cfg['balloons'], list) or len({b['color'] for b in cfg['balloons']}) < 3:
        raise ValueError('at least three balloon colors required')
    for obj, balloon in [(b, True) for b in cfg['balloons']] + [(b, False) for b in cfg['obstacles']]:
        expected = {'id', 'position_m', 'color', 'radius_m'} if balloon else {'id', 'position_m', 'size_m'}
        if set(obj) != expected or not re.fullmatch('[A-Za-z][A-Za-z0-9_]*', obj['id']) or obj['id'] in ids:
            raise ValueError('invalid/duplicate object fields/id')
        ids.add(obj['id'])
        vector(obj['position_m'], 3)
        if balloon:
            radius = obj['radius_m']
            if obj['color'] not in COLORS or isinstance(radius, bool) or not isinstance(radius, (int, float)) or not math.isfinite(radius) or radius <= 0:
                raise ValueError('invalid balloon color/radius')
            if obj['position_m'][2] < radius:
                raise ValueError('balloon intersects floor')
        elif any(v <= 0 for v in vector(obj['size_m'], 3)):
            raise ValueError('invalid obstacle size')
    return cfg


def generate(config_path, output, upstream):
    cfg = load_scene(config_path)
    output, upstream = Path(output), Path(upstream)
    cam = cfg['camera']
    model_dir = output / 'models/q2_mono_cam'
    model_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(upstream / 'mono_cam.sdf')
    tree.find('model').set('name', 'q2_mono_cam')
    sensor = tree.find('.//sensor')
    sensor.find('gz_frame_id').text = cam['optical_frame']
    ET.SubElement(sensor, 'topic').text = '/q2/camera/image'
    sensor.find('update_rate').text = str(cam['frequency_hz'])
    camera = sensor.find('camera')
    ET.SubElement(camera, 'camera_info_topic').text = '/q2/camera/camera_info'
    camera.find('horizontal_fov').text = str(cam['horizontal_fov_rad'])
    for key in ('width', 'height'):
        camera.find('image/' + key).text = str(cam[key])
    ET.SubElement(camera.find('image'), 'format').text = 'R8G8B8'
    camera.find('clip/near').text = str(cam['near_m'])
    camera.find('clip/far').text = str(cam['far_m'])
    frame = ET.SubElement(tree.find('model'), 'frame', name=cam['optical_frame'], attached_to='camera_link')
    ET.SubElement(frame, 'pose').text = f'0 0 0 {-math.pi/2} 0 {-math.pi/2}'
    ET.indent(tree)
    tree.write(model_dir / 'model.sdf', encoding='unicode')
    drone_dir = output / 'models/q2_x500'
    drone_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(upstream / 'x500_mono_cam.sdf')
    tree.find('model').set('name', 'q2_x500')
    includes = tree.findall('.//include')
    includes[0].find('uri').text = 'model://x500'
    includes[1].find('uri').text = 'model://q2_mono_cam'
    includes[1].find('pose').set('relative_to', 'base_link')
    pose = ' '.join(map(str, cam['pose_body_flu']))
    includes[1].find('pose').text = pose
    tree.find('.//joint/pose').text = pose
    ET.indent(tree)
    tree.write(drone_dir / 'model.sdf', encoding='unicode')
    for directory in (model_dir, drone_dir):
        (directory / 'model.config').write_text(f'<model><name>{directory.name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
    objects = []
    for obj, balloon in [(b, True) for b in cfg['balloons']] + [(b, False) for b in cfg['obstacles']]:
        geometry = f'<sphere><radius>{obj["radius_m"]}</radius></sphere>' if balloon else '<box><size>'+' '.join(map(str,obj['size_m']))+'</size></box>'
        rgba = COLORS[obj['color']] if balloon else '.4 .4 .4 1'
        objects.append(f'''<model name="{obj['id']}"><static>true</static><pose>{' '.join(map(str,obj['position_m']))} 0 0 0</pose>
          <link name="surface"><visual name="visual"><geometry>{geometry}</geometry><material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
          <collision name="collision"><geometry>{geometry}</geometry></collision></link></model>''')
    world = f'''<sdf version="1.9"><world name="q2_balloons">
      <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
      <gravity>0 0 -9.80665</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
      <scene><ambient>.6 .6 .6 1</ambient><background>.65 .7 .8 1</background><shadows>true</shadows></scene>
      <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><direction>-.2 .1 -1</direction><diffuse>.9 .9 .9 1</diffuse><specular>.1 .1 .1 1</specular><cast_shadows>true</cast_shadows></light>
      <model name="floor"><static>true</static><link name="floor"><collision name="floor"><geometry><plane><normal>0 0 1</normal><size>{cfg['floor_size_m']} {cfg['floor_size_m']}</size></plane></geometry></collision>
      <visual name="floor"><geometry><plane><normal>0 0 1</normal><size>{cfg['floor_size_m']} {cfg['floor_size_m']}</size></plane></geometry><material><ambient>.5 .5 .5 1</ambient><diffuse>.5 .5 .5 1</diffuse></material></visual></link></model>
      {''.join(objects)}
      <include><uri>model://q2_x500</uri><name>x500_0</name><pose>0 0 0 0 0 0</pose></include>
      <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>47.397971057728974</latitude_deg><longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation></spherical_coordinates>
    </world></sdf>'''
    world_dir = output / 'worlds'
    world_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.ElementTree(ET.fromstring(world))
    ET.indent(tree)
    tree.write(world_dir / 'q2_balloons.sdf', encoding='unicode')
    fx = cam['width'] / (2 * math.tan(cam['horizontal_fov_rad'] / 2))
    metadata = dict(camera=cam, intrinsics=dict(fx=fx, fy=fx, cx=cam['width']/2, cy=cam['height']/2,
                    distortion_model='plumb_bob', distortion=[0]*5), world_frame='ENU', body_frame='FLU',
                    optical_axes='x right, y down, z forward', source='PX4 official mono_cam / x500_mono_cam, modified acquisition parameters')
    (output / 'camera_geometry.json').write_text(json.dumps(metadata, indent=2)+'\n')
    return metadata
