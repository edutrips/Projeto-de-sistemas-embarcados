import copy
import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

from p2_drone.perception.image import StreamHealth, rgb_bytes, save_png
from p2_drone.simulation.balloon_scene import generate, load_scene
from p2_drone.validation.q2_reference import decode_pose, rotate, multiply

ROOT = Path(__file__).resolve().parents[2]


class ImageTests(unittest.TestCase):
    def test_channel_order_alpha_and_row_padding(self):
        expected = bytes([255,0,0,0,255,0])
        self.assertEqual(rgb_bytes(1,2,'bgr8',4,bytes([0,0,255,99,0,255,0,99])), expected)
        self.assertEqual(rgb_bytes(2,1,'bgra8',8,bytes([0,0,255,17,0,255,0,18])), expected)
        self.assertEqual(rgb_bytes(2,1,'rgba8',8,bytes([255,0,0,17,0,255,0,18])), expected)
        self.assertEqual(rgb_bytes(2,1,'rgb8',6,expected), expected)

    def test_invalid_frames_are_not_silent_zero_images(self):
        for args in [(0,1,'rgb8',3,b'123'),(1,1,'mono8',1,b'1'),(1,1,'rgb8',2,b'12'),(1,2,'rgb8',3,b'123')]:
            with self.assertRaises(ValueError): rgb_bytes(*args)

    def test_frozen_timestamp_does_not_keep_stream_alive(self):
        health = StreamHealth(timeout=1)
        self.assertTrue(health.accept(4,10))
        self.assertFalse(health.accept(4,10.8))
        self.assertTrue(health.check(11.01,10))
        self.assertEqual(health.interruptions,1)
        health.check(12,10)
        self.assertEqual(health.interruptions,1)
        self.assertTrue(health.accept(4.1,12.1))
        self.assertFalse(health.check(12.2,10))

    def test_missing_initial_frames_and_invalid_times(self):
        health=StreamHealth(1)
        self.assertTrue(health.check(2,0))
        self.assertFalse(health.accept(math.nan,2))
        self.assertIsNone(health.summary()['receive_hz_wall'])

    def test_clock_domains_have_separate_rates(self):
        health=StreamHealth()
        for sim,wall in [(1,10),(1.1,10.2),(1.2,10.4)]: health.accept(sim,wall)
        self.assertAlmostEqual(health.summary()['source_hz_simulation'],10)
        self.assertAlmostEqual(health.summary()['receive_hz_wall'],5)

    def test_png_does_not_overwrite_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'frame.png'
            save_png(path,1,1,b'\xff\0\0')
            self.assertTrue(path.read_bytes().startswith(b'\x89PNG'))
            with self.assertRaises(FileExistsError): save_png(path,1,1,b'\0\0\0')


class ReferenceTests(unittest.TestCase):
    def test_reference_rotation_is_not_translation_only(self):
        rotated=rotate([0,0,math.sqrt(.5),math.sqrt(.5)],[1,0,0])
        for actual,expected in zip(rotated,[0,1,0]): self.assertAlmostEqual(actual,expected)

    def test_protobuf_scalar_zero_and_absent_pose_are_distinct(self):
        pos,q=decode_pose({'position':{},'orientation':{'w':1}})
        self.assertEqual(pos,[0,0,0])
        self.assertEqual(q,[0,0,0,1])
        with self.assertRaises(ValueError): decode_pose({'orientation':{'w':1}})
        with self.assertRaises(ValueError): decode_pose({'position':{},'orientation':{}})

    def test_reference_relative_orientation_preserves_camera_rotation(self):
        q=[0,0,math.sqrt(.5),math.sqrt(.5)]
        identity=multiply([-q[0],-q[1],-q[2],q[3]],q)
        for actual,expected in zip(identity,[0,0,0,1]): self.assertAlmostEqual(actual,expected)


class SceneTests(unittest.TestCase):
    def setUp(self):
        self.config=load_scene(ROOT/'configs/balloons.yaml')

    def test_invalid_scene_geometry_and_unknown_config_rejected(self):
        variants=[]
        for mutation in ('nan','radius','duplicate','fov','unknown','colors'):
            cfg=copy.deepcopy(self.config)
            if mutation=='nan': cfg['balloons'][0]['position_m'][0]=math.nan
            if mutation=='radius': cfg['balloons'][0]['radius_m']=-1
            if mutation=='duplicate': cfg['balloons'][1]['id']=cfg['balloons'][0]['id']
            if mutation=='fov': cfg['camera']['horizontal_fov_rad']=math.pi
            if mutation=='unknown': cfg['ground_truth_control']=True
            if mutation=='colors': cfg['balloons'][1]['color']='red'
            variants.append(cfg)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'config.yaml'
            for cfg in variants:
                path.write_text(yaml.safe_dump(cfg))
                with self.assertRaises(ValueError): load_scene(path)

    def test_generated_visual_collision_intrinsics_and_mount_agree(self):
        with tempfile.TemporaryDirectory() as directory:
            generate(ROOT/'configs/balloons.yaml', directory, ROOT/'simulation/q2/upstream')
            output=Path(directory)
            world=ET.parse(output/'worlds/q2_balloons.sdf')
            for obj in self.config['balloons']:
                model=world.find(f'.//model[@name="{obj["id"]}"]')
                self.assertEqual(model.findtext('.//visual/geometry/sphere/radius'),model.findtext('.//collision/geometry/sphere/radius'))
            cam=ET.parse(output/'models/q2_mono_cam/model.sdf')
            self.assertEqual(cam.findtext('.//image/format'),'R8G8B8')
            self.assertEqual(cam.findtext('.//image/width'),'640')
            self.assertEqual(cam.findtext('.//update_rate'),'15.0')
            drone=ET.parse(output/'models/q2_x500/model.sdf')
            self.assertEqual(drone.findtext('.//joint/child'),'camera_link')
            self.assertEqual(drone.findall('.//include')[1].find('pose').get('relative_to'),'base_link')
            info=json.loads((output/'camera_geometry.json').read_text())
            self.assertAlmostEqual(info['intrinsics']['fx'],640/(2*math.tan(1.74/2)))
            self.assertTrue((output/'models/q2_x500/model.config').exists())

    def test_perception_has_no_ground_truth_or_control_import(self):
        import ast
        for path in (ROOT/'src/p2_drone/perception').glob('*.py'):
            tree=ast.parse(path.read_text())
            imports=[n.module or '' for n in ast.walk(tree) if isinstance(n,ast.ImportFrom)]
            self.assertFalse(any(any(word in mod for word in ('validation','balloon_scene','adapters','mission')) for mod in imports))
