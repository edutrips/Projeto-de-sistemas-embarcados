"""Q2 origin stability and bounded grounded-only operational allowance."""
import unittest
from dataclasses import replace
from types import SimpleNamespace as NS
from p2_drone.adapters.px4.balloon_runtime import ClockedVisualPX4Backend
from p2_drone.core.clock import ManualClock
from p2_drone.core.types import Timestamp,Position3D,Measurement,DataQuality,FlightState
from p2_drone.balloon.config import load_config
from p2_drone.balloon.fsm import BalloonMission,Phase,SafetyContext
from p2_drone.simulation.backend import KinematicBackend
from p2_drone.simulation.config import load_simulation_config
from p2_drone.simulation.balloon_mission import ObservedPort
from test_px4 import FakeTransport

class OriginTests(unittest.TestCase):
    def setUp(self):
        self.clock=ManualClock(100,'t')
        self.b=ClockedVisualPX4Backend(FakeTransport(),NS(direct_sim=False),clock=self.clock,wall_time=lambda:1100)
        self.b.stamp=lambda raw:Timestamp(raw/1e6-1000,'t')
        self.p=NS(x=2.,y=-1.,z=8.,vx=0.,vy=0.,vz=0.,xy_valid=True,z_valid=True,v_xy_valid=True,v_z_valid=True,
            xy_reset_counter=0,z_reset_counter=0,vxy_reset_counter=0,vz_reset_counter=0,heading_reset_counter=0,ref_timestamp=1)
        self.s=NS(arming_state=1,pre_flight_checks_pass=True,failsafe=False)
        self.land=NS(landed=True,ground_contact=True)
    def sample(self):
        self.clock.advance(.05);stamp=int((1000+self.clock.now().seconds)*1e6)
        for k,m in [('status',self.s),('land',self.land),('sync',NS(estimated_offset=-1000000000)),('position',self.p)]:
            m.timestamp=m.timestamp_sample=stamp;self.b.receive(k,m)
    def fill(self):
        for _ in range(22):self.sample()
    def test_async_origin_wait_allows_idle_preflight_recovery(self):
        self.b._begin_prestream();self.b._service();self.assertEqual(self.b.stage,'ORIGIN_WAIT')
        self.fill();self.b._service();self.assertEqual(self.b.stage,'PRESTREAM')
        self.assertIsNotNone(self.b.origin)
    def test_nonzero_absolute_datum_median_and_relative_z_up(self):
        self.fill();self.p.z=8.01;self.sample();self.b.capture_origin()
        self.assertEqual(self.b.origin.ned,Position3D(2,-1,8))
        self.assertAlmostEqual(self.b.origin.from_ned(Position3D(2,-1,7)).z,1.)
    def test_short_or_stale_window_rejected(self):
        self.sample()
        with self.assertRaises(RuntimeError):self.b.capture_origin()
        self.fill();self.clock.advance(.2)
        with self.assertRaises(RuntimeError):self.b.capture_origin()
    def test_invalid_moving_and_armed_samples_clear_window(self):
        for attribute,value in [('z_valid',False),('vz',.06)]:
            self.fill();setattr(self.p,attribute,value);self.sample()
            with self.assertRaises(RuntimeError):self.b.capture_origin()
            self.p.z_valid=True;self.p.vz=0.
        self.fill();self.s.arming_state=2;self.sample()
        with self.assertRaises(RuntimeError):self.b.capture_origin()
    def test_reset_or_drift_rejected_and_real_reset_after_capture_fatal(self):
        self.fill();self.p.z_reset_counter+=1;self.sample()
        with self.assertRaises(RuntimeError):self.b.capture_origin()
        self.fill();self.p.z+=.05;self.sample()
        with self.assertRaises(RuntimeError):self.b.capture_origin()
        self.fill();self.b.capture_origin();self.p.z_reset_counter+=1;self.sample()
        self.assertEqual(self.b.failure,'estimator_reference_reset')

class GroundAllowanceTests(unittest.TestCase):
    def run_tick(self,z=-.06,airborne=False,speed=0.,contact=True,phase=Phase.TAKEOFF):
        plant=KinematicBackend(load_simulation_config('configs/simulation.yaml'));port=ObservedPort(plant)
        old=port.read_telemetry;status=port.mission_status
        from p2_drone.core.types import Velocity3D
        port.read_telemetry=lambda:replace(old(),position=Measurement(Position3D(0,0,z),DataQuality.VALID),
            velocity=Measurement(Velocity3D(0,0,speed),DataQuality.VALID),
            flight_state=FlightState.AIRBORNE if airborne else FlightState.GROUNDED)
        port.mission_status=lambda:replace(status(),landed=not airborne,contact=contact)
        m=BalloonMission(load_config('configs/balloon_demo60.yaml'),port,plant.clock);m.start();m.phase=phase
        m._process=lambda *args:None  # Isolate the observed-volume guard from flight progression.
        m.tick(safety=SafetyContext(True,True,True,True,False,.9));return m
    def test_small_ground_drift_allowed_but_limits_enforced(self):
        self.assertNotIn('observed_volume_exceeded',self.run_tick().failures)
        self.assertNotIn('observed_volume_exceeded',self.run_tick(airborne=True,contact=False).failures)
        m=self.run_tick(z=.16);old=m.backend.read_telemetry
        m.backend.read_telemetry=lambda:replace(old(),received_at=m.clock.now(),source_timestamp=m.clock.now(),position=Measurement(Position3D(0,0,-.06),DataQuality.VALID))
        m.clock.advance(.05)
        m.tick(safety=SafetyContext(True,True,True,True,False,.9))
        self.assertIn('observed_volume_exceeded',m.failures)
        for kw in [dict(z=-.101),dict(speed=.151),dict(phase=Phase.SEARCH)]:
            self.assertIn('observed_volume_exceeded',self.run_tick(**kw).failures)
    def test_demo_3x60_preserves_obstacle_guards_and_completes(self):
        from p2_drone.simulation.balloon_mission import run_scenario
        cfg=load_config('configs/balloon_demo60.yaml');base=load_config('configs/balloon_mission.yaml')
        self.assertEqual(cfg.control,base.control)
        self.assertEqual(cfg.profile.clearance_min_m,base.profile.clearance_min_m)
        self.assertGreater(cfg.profile.clearance_target_m,base.profile.clearance_target_m)
        result,_=run_scenario(cfg,'three')
        self.assertEqual(result['result'],'COMPLETED')
        self.assertEqual(len(result['visits']),3)
        self.assertTrue(all(v['continuous_hold_s']>=60 for v in result['visits']))
        blocked,_=run_scenario(cfg,'blocked_path')
        self.assertIn('known_nonselected_balloon_margin',blocked['failures'])
    def test_baseline_and_official_contract(self):
        c=load_config('configs/balloon_mission.yaml');self.assertEqual(c.limits.takeoff_z_margin_m,.03)
        self.assertEqual(c.profile.hold_s,5.)
        with self.assertRaises(ValueError):load_config('configs/balloon_demo60.yaml','official')
        with self.assertRaises(ValueError):replace(c,limits=replace(c.limits,takeoff_z_margin_m=.11))

if __name__=='__main__':unittest.main()
