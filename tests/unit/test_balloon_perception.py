"""Analytic image generation is independent of the fitted tangent-cone algorithm."""
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

try:
    import cv2
    import numpy as np
except ImportError:
    cv2=None


@unittest.skipIf(cv2 is None,'optional vision extra is not installed')
class PerceptionTests(unittest.TestCase):
    def setUp(self):
        from p2_drone.perception.detector import BalloonDetector,load_config
        from p2_drone.perception.geometry import Calibration
        self.cfg=load_config('configs/perception.yaml')
        self.detector=BalloonDetector(self.cfg)
        self.cal=Calibration(640,480,(270.,0.,320.,0.,270.,240.,0.,0.,1.))

    def sphere(self,center,color=(255,0,0),radius=.25):
        y,x=np.mgrid[:480,:640]
        rays=np.stack(((x-320)/270,(y-240)/270,np.ones_like(x)),axis=2)
        rays=rays/np.linalg.norm(rays,axis=2)[:,:,None]
        c=np.array(center)
        dot=rays@c
        hit=(dot>0)&(dot**2 >= c@c-radius**2)
        rgb=np.zeros((480,640,3),np.uint8)
        rgb[hit]=color
        return rgb

    def process(self,rgb,stamp=1.,**kw):
        return self.detector.process(rgb,self.cal,stamp,**kw)[0]

    def test_three_colors_and_multiple_same_color(self):
        rgb=np.zeros((480,640,3),np.uint8)
        for p,c in [((130,130),(255,0,0)),((270,130),(255,0,0)),((400,130),(0,255,0)),((510,300),(0,0,255))]:
            cv2.circle(rgb,p,25,c,-1)
        obs=self.process(rgb).observations
        self.assertEqual(sorted(o.color for o in obs),['blue','green','red','red'])
        self.assertTrue(all(o.valid for o in obs))
        self.assertEqual(len({o.detection_id for o in obs}),4)

    def test_red_hue_wrap_and_dim_light(self):
        hsv=np.zeros((480,640,3),np.uint8)
        cv2.circle(hsv,(160,180),30,(178,210,120),-1)
        cv2.circle(hsv,(420,180),30,(2,210,120),-1)
        obs=self.process(cv2.cvtColor(hsv,cv2.COLOR_HSV2RGB)).observations
        self.assertEqual([o.color for o in obs],['red','red'])
        self.assertTrue(all(o.valid for o in obs))

    def test_below_lighting_threshold_is_missing(self):
        self.assertFalse(self.process(self.sphere((0,0,2),(20,0,0))).observations)

    def test_no_target(self):
        result=self.process(np.zeros((480,640,3),np.uint8))
        self.assertEqual(result.reasons,('no_detections',))

    def test_noise_removed(self):
        rgb=self.sphere((0,0,2))
        rng=np.random.default_rng(400)
        rgb[rng.integers(0,480,80),rng.integers(0,640,80)]=(255,0,0)
        self.assertEqual(len(self.process(rgb).observations),1)

    def test_off_axis_sphere_geometry(self):
        for center in [(0,0,2),(.7,-.25,2),(-.5,.2,1.2),(0,0,.45)]:
            with self.subTest(center=center):
                self.detector.last_stamp=None
                o=self.process(self.sphere(center)).observations[0]
                self.assertTrue(o.valid,o.invalid_reasons)
                self.assertLess(np.linalg.norm(np.array(o.position_optical_m)-center),.035)
                self.assertLessEqual(o.center_distance_interval_m[0],np.linalg.norm(center))
                self.assertGreaterEqual(o.center_distance_interval_m[1],np.linalg.norm(center))
                self.assertAlmostEqual(o.camera_surface_distance_m,o.camera_center_distance_m-.25)

    def test_partial_border_rejected(self):
        for center in [(0,0,.35),(1.4,0,1)]:
            self.detector.last_stamp=None
            o=self.process(self.sphere(center)).observations[0]
            self.assertFalse(o.valid)
            self.assertIn('clipped_at_image_border',o.invalid_reasons)
            self.assertIsNone(o.position_optical_m)
            self.assertIsNone(o.clearance_proxy_m)

    def test_occlusion_rejected(self):
        rgb=self.sphere((0,0,2))
        rgb[:,320:]=0
        o=self.process(rgb).observations[0]
        self.assertFalse(o.valid)
        self.assertIsNone(o.camera_center_distance_m)

    def test_fragmented_non_spherical_rejected(self):
        rgb=np.zeros((480,640,3),np.uint8)
        cv2.rectangle(rgb,(270,190),(370,290),(0,255,0),-1)
        self.assertFalse(self.process(rgb).observations[0].valid)

    def test_tiny_rejected(self):
        rgb=np.zeros((480,640,3),np.uint8)
        cv2.circle(rgb,(320,240),4,(255,0,0),-1)
        o=self.process(rgb).observations[0]
        self.assertIn('too_small',o.invalid_reasons)
        self.assertIsNone(o.position_body_flu_m)

    def test_repeated_and_regressive_rejected(self):
        rgb=self.sphere((0,0,2))
        self.assertTrue(self.process(rgb,2.).valid_frame)
        for stamp in (2.,1.):
            result=self.process(rgb,stamp)
            self.assertFalse(result.valid_frame)
            self.assertFalse(result.observations)

    def test_stale_and_future_rejected(self):
        for stamp,now in [(1.,2.),(2.,1.)]:
            result=self.process(self.sphere((0,0,2)),stamp,current_sim=now)
            self.assertFalse(result.valid_frame)
            self.assertFalse(result.observations)

    def test_bad_frame_and_timestamp_serialize_without_nan(self):
        for stamp in (None,'bad',float('nan')):
            result=self.process(np.zeros((2,2),np.uint8),stamp,current_sim=4.)
            self.assertFalse(result.valid_frame)
            json.dumps(result.to_dict(),allow_nan=False)

    def test_missing_clock_rejected_when_marked_invalid(self):
        self.assertFalse(self.process(self.sphere((0,0,2)),current_sim=float('nan')).valid_frame)

    def test_transform_handedness_translation_and_inverse(self):
        from p2_drone.perception.geometry import RigidTransform
        t=RigidTransform(tuple(map(tuple,self.cfg['rotation_body_optical'])),tuple(self.cfg['camera_translation_body_m']))
        np.testing.assert_allclose(t.apply((1,2,3)),(3.12,-.97,-1.758))
        np.testing.assert_allclose(t.inverse().apply(t.apply((.7,-.4,2))),(.7,-.4,2),atol=1e-14)
        np.testing.assert_allclose(np.cross(np.array(t.rotation)[:,0],np.array(t.rotation)[:,1]),np.array(t.rotation)[:,2])
        with self.assertRaises(ValueError): RigidTransform(((1,0,0),(0,1,0),(0,0,-1)),(0,0,0))

    def test_analytic_continuous_tangent_cone(self):
        from p2_drone.perception.geometry import sphere_from_contour
        center=np.array((.8,-.4,2.))
        n=center/np.linalg.norm(center)
        u=np.cross(n,(0,1,0));u/=np.linalg.norm(u)
        v=np.cross(n,u)
        alpha=math.asin(.25/np.linalg.norm(center))
        t=np.linspace(0,2*math.pi,200,endpoint=False)
        rays=n*math.cos(alpha)+(np.cos(t)[:,None]*u+np.sin(t)[:,None]*v)*math.sin(alpha)
        pixels=rays[:,:2]/rays[:,2,None]*270+[320,240]
        estimate,_,res=sphere_from_contour(pixels,self.cal,.25,0)
        np.testing.assert_allclose(estimate,center,atol=1e-10)
        self.assertLess(res,1e-12)

    def test_calibration_validation(self):
        from p2_drone.perception.geometry import Calibration
        for k in [(0,)*9,(270,1,320,0,270,240,0,0,1),(float('nan'),)*9]:
            with self.assertRaises(ValueError): Calibration(640,480,k)

    def test_configuration_rejects_truth_coordinates(self):
        from p2_drone.perception.detector import load_config
        import yaml
        cfg=copy.deepcopy(self.cfg);cfg['balloon_position']=[3,0,1]
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'bad.yaml';p.write_text(yaml.safe_dump(cfg))
            with self.assertRaises(ValueError): load_config(p)

    def test_directional_clearance_proxy_not_certified(self):
        from p2_drone.perception.geometry import sphere_box_clearance
        lo=(-.36,-.36,-.25);hi=(.36,.36,.30)
        self.assertAlmostEqual(sphere_box_clearance((1,0,0),.25,lo,hi),.39)
        self.assertNotEqual(sphere_box_clearance((1,0,0),.25,lo,hi),sphere_box_clearance((0,0,1),.25,lo,hi))
        o=self.process(self.sphere((0,0,2))).observations[0]
        self.assertFalse(o.clearance_certified)
        self.assertIn('not calibrated probability',o.uncertainty_model)

    def test_temporary_identity_changes_each_frame(self):
        rgb=self.sphere((0,0,2))
        a=self.process(rgb,1.).observations[0]
        b=self.process(rgb,2.).observations[0]
        self.assertNotEqual(a.detection_id,b.detection_id)

    def test_transport_contract_imports_without_ros(self):
        from p2_drone.perception.observations import BalloonObservation
        self.assertEqual(BalloonObservation.__module__,'p2_drone.perception.observations')

    def test_independent_reference_rotates_world_camera_and_body(self):
        from p2_drone.validation.balloon_metrics import camera_pose,quaternion_matrix
        angle=math.pi/2
        q=[0,0,math.sin(angle/2),math.cos(angle/2)]
        ref=dict(body_orientation_world_xyzw=q,body_origin_world_m=[2,3,4],
                 camera_rotation_body_xyzw=[0,0,0,1],camera_translation_body_flu_m=[.12,.03,.242],
                 optical_rotation_rpy_sensor_rad=[-math.pi/2,0,-math.pi/2])
        origin,rotation=camera_pose(ref)
        np.testing.assert_allclose(origin,[1.97,3.12,4.242])
        np.testing.assert_allclose(rotation@[0,0,1],[0,1,0],atol=1e-14)
        np.testing.assert_allclose(rotation@[1,0,0],[1,0,0],atol=1e-14)

    def test_independent_oriented_box_and_swept_rotor_geometry(self):
        from p2_drone.validation.balloon_metrics import collision_clearance
        box=dict(link_pose_body_flu=[0,0,0,0,0,math.pi/2],collision_pose_link=[0,0,0,0,0,0],size_m=[2,.2,.2])
        ref=dict(drone_collision_boxes=[box],propeller_swept_discs=[])
        self.assertAlmostEqual(collision_clearance((0,2,0),.25,ref),.75)
        self.assertAlmostEqual(collision_clearance((2,0,0),.25,ref),1.65)
        rotor=dict(center_body_flu_m=[0,0,0],swept_radius_m=1,thickness_m=.1)
        ref=dict(drone_collision_boxes=[],propeller_swept_discs=[rotor])
        self.assertAlmostEqual(collision_clearance((0,0,1),.25,ref),.70)
        self.assertAlmostEqual(collision_clearance((2,0,0),.25,ref),.75)

    def test_independent_temporal_bracket_rejects_movement(self):
        from p2_drone.validation.balloon_metrics import verify_static_bracket
        a=dict(stamp=dict(sec=1),balloons=[dict(id='red_01',position_world_m=[3,0,1])],body_origin_world_m=[0,0,0],
               body_orientation_world_xyzw=[0,0,0,1],camera_translation_body_flu_m=[.12,.03,.242])
        b=copy.deepcopy(a);b['stamp']['sec']=2
        verify_static_bracket(a,b)
        b['balloons'][0]['position_world_m'][0]+=.01
        with self.assertRaises(ValueError): verify_static_bracket(a,b)

    def test_offline_wrong_resolution_logs_invalid_without_crashing(self):
        from p2_drone.perception.ros_detector import main
        from dataclasses import asdict
        import contextlib
        import io
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            cv2.imwrite(str(root/'bad.png'),np.zeros((2,2,3),np.uint8))
            (root/'cal.json').write_text(json.dumps(asdict(self.cal)))
            with contextlib.redirect_stdout(io.StringIO()):
                code=main(['--images',str(root/'bad.png'),'--calibration',str(root/'cal.json'),'--output',str(root/'out')])
            self.assertEqual(code,2)
            row=json.loads((root/'out/observations.jsonl').read_text())
            self.assertFalse(row['valid_frame'])
            self.assertIn('invalid_rgb_frame',row['reasons'])
            self.assertFalse(row['observations'])
