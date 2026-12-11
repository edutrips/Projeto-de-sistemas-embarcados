"""Measured search yaw must receive its bounded angular feedforward."""
import math,unittest
from dataclasses import replace
from p2_drone.balloon.control import VisualController,VisualReference
from p2_drone.balloon.config import load_config
from p2_drone.balloon.pose import BodyPose
from p2_drone.core.types import Position3D,Timestamp,Yaw
from p2_drone.adapters.px4.visual import VisualPX4Backend
import test_px4

class YawDeliveryTests(unittest.TestCase):
    def test_control_exports_rate_with_acceleration_sign_and_speed_bounds(self):
        c=VisualController(load_config('configs/balloon_mission.yaml').control)
        pose=BodyPose(Timestamp(1,'t'),Position3D(0,0,1),0,0,0)
        r=c.move(pose,(0,0,0),.22,.04,pose.timestamp)
        self.assertAlmostEqual(r.yaw_rate_rps,.02)
        for _ in range(100):r=c.move(pose,(0,0,0),.22,.04,pose.timestamp)
        self.assertAlmostEqual(r.yaw_rate_rps,.22)
        for _ in range(100):r=c.move(pose,(0,0,0),-2,.04,pose.timestamp)
        self.assertAlmostEqual(r.yaw_rate_rps,-.25)
        self.assertEqual(c.stop(pose,pose.timestamp).yaw_rate_rps,0.)
        with self.assertRaises(ValueError):replace(r,yaw_rate_rps=float('nan'))
    def test_px4_visual_wire_delivers_rate_and_brake_replaces_it(self):
        fixture=test_px4.PX4Test();fixture.setUp()
        fixture.b=VisualPX4Backend(fixture.transport,clock=fixture.clock,
            wall_time=lambda:fixture.clock.now().seconds+1000,authorized=True,
            sitl_evidence={'model':'gz_x500'},source_clock_guard_s=0)
        b=fixture.b;fixture.refresh();b.connect()
        fixture.active()
        for rate in (.22,-.22,0.):
            ref=VisualReference(b.hold(Position3D(0,0,1)),Yaw(.3),rate)
            b.send_visual_reference(ref);fixture.refresh(.05);b.service()
            self.assertAlmostEqual([f for k,f in fixture.transport.sent if k=='reference'][-1]['yawspeed'],rate)
        b.stage='PRESTREAM';self.assertTrue(math.isnan(b._yawspeed_setpoint()))
        b.stage='ACTIVE';b.send_visual_reference(VisualReference(b.hold(Position3D(0,0,1)),Yaw(.3)))
        self.assertTrue(math.isnan(b._yawspeed_setpoint()))
