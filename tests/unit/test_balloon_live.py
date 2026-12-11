"""Live boundary tests; never initialize ROS, connect or command any vehicle."""
import math
import unittest
from p2_drone.balloon.attitude import euler,unit,slerp,ObservedPoseBuffer
from p2_drone.balloon.live_time import SimTimeLink
from p2_drone.balloon.pose import BodyPose
from p2_drone.core.types import Timestamp,Position3D


class AttitudeTests(unittest.TestCase):
    def test_hamilton_frd_to_ned_known_yaw(self):
        self.assertAlmostEqual(euler((math.sqrt(.5),0,0,math.sqrt(.5)))[2],math.pi/2)
        p=BodyPose(Timestamp(1,'t'),Position3D(0,0,0),math.pi/2,0,0)
        for a,b in zip(p.vector_to_local((1,0,0)),(0,1,0)):self.assertAlmostEqual(a,b)
        for a,b in zip(p.vector_to_local((0,1,0)),(1,0,0)):self.assertAlmostEqual(a,b)
    def test_nonfinite_nonunit_missing_rejected(self):
        for q in ((0,0,0,0),(1,0,0),(2,0,0,0),(float('nan'),0,0,0)):
            with self.assertRaises(ValueError):unit(q)
    def test_slerp_antipodal(self):self.assertEqual(slerp((1,0,0,0),(-1,0,0,0),.5),(1,0,0,0))
    def test_slerp_yaw_wrap_shortest_arc(self):
        qa=(math.cos(1.55),0,0,math.sin(1.55));qb=(math.cos(-1.55),0,0,math.sin(-1.55))
        self.assertAlmostEqual(abs(euler(slerp(qa,qb,.5))[2]),math.pi)
    def test_interpolation_atomic_pose_and_attitude(self):
        b=ObservedPoseBuffer('t');b.push(1,(0,0,0),(1,0,0,0),0)
        b.push(1.05,(.1,.2,.3),(math.cos(.1),math.sin(.1),0,0),0)
        p=b.at(Timestamp(1.025,'t'))
        self.assertAlmostEqual(p.roll,.1);self.assertAlmostEqual(p.position.z,.15)
        self.assertIsNone(b.at(Timestamp(.99,'t')));self.assertIsNone(b.at(Timestamp(1.025,'other')))
    def test_reset_invalidates_whole_pose_buffer(self):
        b=ObservedPoseBuffer('t');b.push(1,(0,0,0),(1,0,0,0),2)
        with self.assertRaises(ValueError):b.push(1.02,(0,0,0),(1,0,0,0),3)
        self.assertIsNone(b.at(Timestamp(1,'t')))
    def test_gap_and_repetition_rejected(self):
        b=ObservedPoseBuffer('t');b.push(1,(0,0,0),(1,0,0,0),0)
        with self.assertRaises(ValueError):b.push(1,(0,0,0),(1,0,0,0),0)
        b.push(1.2,(0,0,0),(1,0,0,0),0);self.assertIsNone(b.at(Timestamp(1.1,'t')))


class ClockTests(unittest.TestCase):
    def ready(self):
        b=SimTimeLink()
        for i in range(301):
            sim=20+i*.004;host=100+i*.004
            b.clock(sim,host)
            if i%100==0:b.sync(int((sim+1000)*1e6),-1000000000,host)
        return b
    def test_inverse_xrce_and_gazebo_domain(self):
        b=self.ready();self.assertTrue(b.valid(101.2))
        self.assertAlmostEqual(b.decode(1021180000,101.2).seconds,21.18)
    def test_mapping_requires_warmup_and_rate(self):self.assertFalse(SimTimeLink().valid(1))
    def test_pause_invalidates_without_sim_time_advancing(self):
        b=self.ready();self.assertFalse(b.valid(101.4));self.assertIn('paused',b.problem)
    def test_clock_reset_is_fatal(self):
        b=self.ready();b.clock(0,101.21);self.assertFalse(b.valid(101.21));self.assertEqual(b.fatal,'sim_clock_reset')
    def test_time_scale_change_rejected(self):
        b=self.ready()
        for i in range(1,301):b.clock(21.2+i*.002,101.2+i*.004)
        b.sync(1021800000,-1000000000,102.4)
        self.assertFalse(b.valid(102.4));self.assertEqual(b.problem,'simulation_rate_changed')
    def test_wrong_epoch_relation_rejected(self):
        b=self.ready();b.sync(1023200000,-1000000000,101.2)
        self.assertFalse(b.valid(101.2))
    def test_offset_jump_invalidates(self):
        b=self.ready();b.sync(1020200000,-999000000,101.2);self.assertFalse(b.valid(101.2))
    def test_future_or_old_px4_sample_rejected(self):
        b=self.ready()
        for stamp in (1022000000,1020000000):
            with self.assertRaises(ValueError):b.decode(stamp,101.2)
    def test_host_latency_interpolation_is_reporting_only(self):
        b=self.ready();self.assertAlmostEqual(b.host_at(20.5),100.5)
        self.assertIsNone(b.host_at(25))



class LiveRegressionTests(unittest.TestCase):
    def test_typed_telemetry_serializes_to_json(self):
        import json
        from dataclasses import asdict
        from p2_drone.core.types import Telemetry,Measurement,DataQuality,FlightState
        from p2_drone.adapters.px4.balloon_runtime import clean_json
        t=Telemetry(Timestamp(1,'t'),flight_state=FlightState.GROUNDED,
                    position=Measurement(Position3D(0,0,-.001),DataQuality.VALID))
        row=json.loads(json.dumps(clean_json(asdict(t)),allow_nan=False))
        self.assertEqual(row['position']['quality'],'valid');self.assertEqual(row['flight_state'],'grounded')

    def ground_tick(self,z):
        from unittest.mock import Mock
        from types import SimpleNamespace
        from p2_drone.balloon.fsm import BalloonMission,SafetyContext
        from p2_drone.balloon.config import load_config
        from p2_drone.core.clock import ManualClock
        from p2_drone.core.types import Telemetry,Measurement,DataQuality,FlightState,ConnectionState,Velocity3D,CommandResult,CommandStatus,Readiness
        c=load_config('configs/balloon_mission.yaml');clock=ManualClock(10,'t');b=Mock()
        b.read_telemetry.return_value=Telemetry(clock.now(),clock.now(),
            Measurement(Position3D(0,0,z),DataQuality.VALID),Measurement(Velocity3D(0,0,0),DataQuality.VALID),
            connection=ConnectionState.CONNECTED,flight_state=FlightState.GROUNDED)
        b.mission_status.return_value=SimpleNamespace(timestamp=clock.now(),reference_frame='local_z_up',height_reference='ground_plane_z0',landed=True,contact=True)
        b.check_readiness.return_value=Readiness(True)
        for method in ('connect','request_takeoff','send_visual_reference','request_safe_interrupt'):
            getattr(b,method).return_value=CommandResult('test',CommandStatus.ACCEPTED,'fixture accepted')
        m=BalloonMission(c,b,clock);m.start()
        m.tick(safety=SafetyContext(True,True,True,False,False,.9),pose=BodyPose(clock.now(),Position3D(0,0,z),0,0,0))
        return m,b

    def test_takeoff_ground_reference_stays_inside_unchanged_bounds(self):
        from p2_drone.balloon.fsm import Phase
        m,b=self.ground_tick(-.001)
        self.assertEqual(m.phase,Phase.TAKEOFF);self.assertEqual(m.reference.trajectory.position.z,0)
        b.send_visual_reference.assert_called_once()
        self.assertTrue(any(e.code=='ground_takeoff_floor_clamp' for e in m.events))

    def test_observed_ground_volume_violation_still_aborts(self):
        from p2_drone.balloon.fsm import Phase
        m,b=self.ground_tick(-.031);self.assertEqual(m.phase,Phase.ABORT)
        b.send_visual_reference.assert_not_called()

    def test_frd_quaternion_matches_full_flu_neu_transform(self):
        roll,pitch,yaw=.12,-.16,1.1
        cr,sr,cp,sp,cy,sy=math.cos(roll/2),math.sin(roll/2),math.cos(pitch/2),math.sin(pitch/2),math.cos(yaw/2),math.sin(yaw/2)
        q=(cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy)
        r,p,y=euler(q)
        pose=BodyPose(Timestamp(1,'t'),Position3D(0,0,0),y,r,p)
        w,x,y,z=q;v=(.7,.2,-.1);frd=(v[0],-v[1],-v[2])
        matrix=((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
                (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),
                (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))
        expected=[sum(a*b for a,b in zip(row,frd)) for row in matrix];expected[2]*=-1
        for a,b in zip(pose.vector_to_local(v),expected):self.assertAlmostEqual(a,b)

class SmoothTakeoffTests(unittest.TestCase):
    def test_q1_quintic_takeoff_preserves_speed_and_acceleration_limits(self):
        m,_=LiveRegressionTests().ground_tick(-.001)
        segment=m.takeoff_segment
        self.assertEqual(segment.start.z,0);self.assertEqual(segment.end.z,1.2)
        previous=segment.start
        for i in range(376):
            p,v,a=segment.evaluate(i*.05)
            self.assertLessEqual(abs(v.z),m.config.control.max_vertical_speed_mps+1e-12)
            self.assertLessEqual(abs(a.z),m.config.control.max_acceleration_mps2+1e-12)
            self.assertLessEqual(abs(p.z-previous.z),m.config.control.max_step_m)
            previous=p
        self.assertGreater(segment.evaluate(6)[0].z,.2)

    def test_takeoff_planned_steps_and_visual_steps_have_distinct_origins(self):
        from dataclasses import replace
        from p2_drone.balloon.fsm import Phase
        m,_=LiveRegressionTests().ground_tick(0)
        pose=BodyPose(Timestamp(10,'t'),Position3D(0,0,0),0,0,0)
        m.last_takeoff_reference=Position3D(0,0,.20)
        r=replace(m.reference,trajectory=replace(m.reference.trajectory,position=Position3D(0,0,.21)))
        self.assertIsNone(m._safe_reference(pose,r))
        m.phase=Phase.APPROACH
        self.assertEqual(m._safe_reference(pose,r),'reference_step_exceeded')

class RuntimeClockRecoveryTests(unittest.TestCase):
    def test_compensated_one_microsecond_sync_regression_is_not_new_time(self):
        b=ClockTests().ready();host=101.2
        source=int(b.sim*1e6);offset=-1_000_000_000
        b.sync(source-offset,offset,host)
        checked=b.checked
        b.sync(source-offset-1,offset+1,host+.0001)
        self.assertTrue(b.valid(host+.0001))
        self.assertEqual(b.last_sync_source_us,source)
        self.assertEqual(b.checked,checked)
        self.assertEqual(b.sync_repetitions,2)

    def test_real_reconstructed_sync_regression_rejected(self):
        b=ClockTests().ready()
        b.sync(int((b.sim-.001)*1e6)+1_000_000_000,-1_000_000_000,101.2)
        self.assertFalse(b.valid(101.2));self.assertEqual(b.problem,'clock_validation_warmup')
        self.assertEqual(b.rejected_sync[-1]['reason'],'xrce_source_regression')

    def test_wrong_protocol_does_not_replace_dds_mapping(self):
        b=ClockTests().ready();offset=b.offset_us
        b.sync(123,0,101.2,source_protocol=1)
        self.assertEqual(b.offset_us,offset);self.assertTrue(b.valid(101.2))
        self.assertEqual(b.rejected_sync[-1]['reason'],'non_dds_sync')

    def test_zero_offset_filter_reset_invalidates_without_replacing_mapping(self):
        b=ClockTests().ready();offset=b.offset_us
        b.sync(int(b.sim*1e6),0,101.2)
        self.assertEqual(b.offset_us,offset);self.assertFalse(b.valid(101.2))
        self.assertEqual(b.rejected_sync[-1]['reason'],'xrce_filter_uninitialized')

    def test_candidate_with_wrong_epoch_does_not_poison_working_offset(self):
        b=ClockTests().ready();offset=b.offset_us
        b.sync(123456,-123,101.2)
        self.assertEqual(b.offset_us,offset);self.assertFalse(b.valid(101.2))

    def test_equal_source_large_offset_mutation_is_rejected(self):
        b=ClockTests().ready();offset=b.offset_us
        b.sync(int(b.sim*1e6)-offset-100,offset+100,101.2)
        self.assertFalse(b.valid(101.2));self.assertEqual(b.offset_us,offset)

    def test_sync_loss_after_readiness_is_not_hidden(self):
        b=ClockTests().ready()
        for i in range(1,326):b.clock(21.2+i*.004,101.2+i*.004)
        self.assertFalse(b.valid(102.5));self.assertEqual(b.problem,'xrce_sync_stale')

    def test_q2_watchdog_follows_verified_source_not_realtime_epoch(self):
        from p2_drone.adapters.px4.balloon_runtime import ClockedVisualPX4Backend
        from p2_drone.core.clock import ManualClock
        from types import SimpleNamespace
        from unittest.mock import patch
        link=ClockTests().ready();transport=SimpleNamespace(receiver=None)
        b=ClockedVisualPX4Backend(transport,link,clock=ManualClock(101.2,'host'),wall_time=lambda:9e9)
        with patch('p2_drone.adapters.px4.balloon_runtime.time.monotonic',return_value=101.2):
            stamp=b.stamp(1021180000)
            self.assertAlmostEqual(stamp.seconds,101.16)
            with self.assertRaises(ValueError):b.stamp(0)
            with self.assertRaises(ValueError):b.stamp(1000000000)

    def test_q2_sensor_regression_still_latches_failure(self):
        from p2_drone.adapters.px4.balloon_runtime import ClockedVisualPX4Backend
        from p2_drone.core.clock import ManualClock
        from types import SimpleNamespace
        from unittest.mock import patch
        link=ClockTests().ready();b=ClockedVisualPX4Backend(SimpleNamespace(receiver=None),link,clock=ManualClock(101.2,'host'))
        with patch('p2_drone.adapters.px4.balloon_runtime.time.monotonic',return_value=101.2):
            b.receive('position',SimpleNamespace(timestamp=1021180000,timestamp_sample=1021180000,v_z_valid=False))
            b.receive('position',SimpleNamespace(timestamp=1021170000,timestamp_sample=1021170000,v_z_valid=False))
        self.assertEqual(b.failure,'source_clock_backwards')

    def test_q2_boot_reset_remains_fatal_despite_dds_changes(self):
        link=ClockTests().ready();link.clock(0,101.21)
        link.sync(1_000_000_000,-1_000_000_000,101.21)
        self.assertFalse(link.valid(101.21));self.assertEqual(link.fatal,'sim_clock_reset')

class DirectSimulationClockTests(unittest.TestCase):
    def ready(self):
        b=SimTimeLink(direct_sim=True)
        for i in range(301):
            sim=20+i*.004;host=100+i*.004;b.clock(sim,host)
            b.observe_source('odometry',round(sim*1e6),host)
        return b

    def test_initialization_waits_for_clock_and_source(self):
        b=SimTimeLink(direct_sim=True);b.observe_source('position',20_000_000,100)
        self.assertFalse(b.valid(100));self.assertIsNone(b.offset_us)
        b.clock(20,100);self.assertFalse(b.valid(100))

    def test_direct_source_preserves_capture_timestamp_without_xrce_offset(self):
        b=self.ready();self.assertTrue(b.valid(101.2))
        self.assertAlmostEqual(b.decode(21_180_000,101.2).seconds,21.18)
        self.assertAlmostEqual(b.sim_at(100.5),20.5)
        self.assertIsNone(b.sim_at(200))

    def test_timestamp_streams_are_monotonic_independently(self):
        b=self.ready();b.observe_source('position',21_180_000,101.2)
        self.assertTrue(b.valid(101.2))
        b.observe_source('position',21_170_000,101.2)
        self.assertFalse(b.valid(101.2));self.assertEqual(b.fatal,'direct_source_regression')

    def test_old_source_does_not_gain_freshness(self):
        b=self.ready();b.observe_source('odometry',20_000_000,101.2)
        self.assertFalse(b.valid(101.2))

    def test_simulation_pause_invalidates_direct_mode(self):
        b=self.ready();self.assertFalse(b.valid(101.4))
        with self.assertRaises(ValueError):b.decode(21_200_000,101.4)

    def test_sync_messages_cannot_change_direct_time_domain(self):
        b=self.ready();b.sync(0,123,101.2,source_protocol=1)
        self.assertEqual(b.offset_us,0);self.assertTrue(b.valid(101.2))

    def test_clock_reset_remains_fatal_in_direct_mode(self):
        b=self.ready();b.clock(0,101.21);b.observe_source('odometry',0,101.21)
        self.assertFalse(b.valid(101.21));self.assertEqual(b.fatal,'sim_clock_reset')

class SharedClockRateTests(unittest.TestCase):
    def test_shared_epoch_slower_simulation_keeps_true_source_time(self):
        b=SimTimeLink(direct_sim=True)
        for i in range(601):
            host=100+i*.004;sim=20+i*.002;b.clock(sim,host);b.observe_source('odometry',round(sim*1e6),host)
        self.assertTrue(b.valid(102.4));self.assertAlmostEqual(b.rate(),.5)
        self.assertAlmostEqual(b.decode(21_180_000,102.4).seconds,21.18)
        self.assertAlmostEqual(b.watchdog_host_at(21.18),102.36)
        self.assertFalse(b.valid(102.6))

    def test_host_source_cannot_be_extrapolated_newer_than_received_clock(self):
        b=ClockTests().ready()
        self.assertEqual(b.watchdog_host_at(b.sim+.004),b.received)
        self.assertIsNone(b.watchdog_host_at(b.sim+.1))
        self.assertIsNone(b.watchdog_host_at(0))


class WireClockTests(unittest.TestCase):
    def test_only_wire_timestamp_changes_to_sim_epoch(self):
        from unittest.mock import patch
        from p2_drone.adapters.px4.balloon_runtime import SimulationRosTransport
        from p2_drone.adapters.px4.transport import RosTransport
        link=DirectSimulationClockTests().ready()
        transport=SimulationRosTransport.__new__(SimulationRosTransport);transport.time_link=link;transport.wire=[]
        with patch.object(RosTransport,'publish') as send,patch('time.monotonic',return_value=101.2):
            transport.publish('heartbeat',timestamp=1_700_000_000_000_000,position=True)
            send.assert_called_once_with('heartbeat',timestamp=21_200_000,position=True)

    def test_prestream_retains_real_host_wall_jump_guard(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        from p2_drone.adapters.px4.balloon_runtime import ClockedVisualPX4Backend
        from p2_drone.core.clock import ManualClock
        from p2_drone.adapters.px4.coordinates import LocalOrigin
        clock=ManualClock(101.2,'host');sent=[]
        transport=SimpleNamespace(receiver=None,publish=lambda key,**fields:sent.append((key,fields)))
        backend=ClockedVisualPX4Backend(transport,DirectSimulationClockTests().ready(),clock=clock,wall_time=lambda:1101.2)
        backend.stage='PRESTREAM';backend.stage_started=101.2
        backend.reference=backend.hold(Position3D(0,0,0));backend.origin=LocalOrigin(Position3D(0,0,0),())
        backend.messages={'status':SimpleNamespace(nav_state=4,arming_state=1,failsafe=False),'position':SimpleNamespace(heading=0)}
        with patch.object(backend,'link_valid',return_value=True):backend.service()
        self.assertIsNone(backend.failure);self.assertEqual([k for k,_ in sent],['heartbeat','reference'])


class PerTopicSourceFreshnessTests(unittest.TestCase):
    def test_status_and_land_keep_existing_one_point_five_second_limit(self):
        from p2_drone.adapters.px4.balloon_runtime import ClockedVisualPX4Backend
        from p2_drone.core.clock import ManualClock
        from types import SimpleNamespace
        from unittest.mock import patch
        link=DirectSimulationClockTests().ready()
        b=ClockedVisualPX4Backend(SimpleNamespace(receiver=None),link,clock=ManualClock(101.2,'host'))
        with patch('time.monotonic',return_value=101.2):
            for key in ('status','land'):
                self.assertIsNotNone(b.stamp_for(key,20_900_000))
                with self.assertRaises(ValueError):b.stamp_for(key,19_600_000)
            for key in ('position','ack'):
                with self.assertRaises(ValueError):b.stamp_for(key,20_900_000)
            with self.assertRaises(ValueError):link.decode(21_000_000,101.2)


class StartupReadinessTests(unittest.TestCase):
    def test_camera_pose_are_insufficient_without_fresh_status_and_land(self):
        from p2_drone.adapters.px4.balloon_runtime import LiveRuntime
        from unittest.mock import Mock
        from collections import Counter
        runtime=LiveRuntime.__new__(LiveRuntime)
        runtime.latest_pose=object();runtime.calibration=object();runtime.counts=Counter(associated=5)
        runtime.link=Mock();runtime.link.valid.return_value=True
        runtime.backend=Mock();runtime.backend.failure=None;runtime.backend.link_valid.return_value=False
        self.assertFalse(runtime.startup_ready())
        runtime.backend.link_valid.return_value=True
        self.assertTrue(runtime.startup_ready())
        runtime.link.valid.return_value=False
        self.assertFalse(runtime.startup_ready())


class CrossTopicArrivalTests(unittest.TestCase):
    def test_pose_arriving_before_clock_is_deferred_without_changing_timestamp(self):
        from p2_drone.adapters.px4.balloon_runtime import LiveRuntime
        from collections import deque
        from types import SimpleNamespace
        runtime=LiveRuntime.__new__(LiveRuntime);runtime.link=SimpleNamespace(sim=10.)
        past=(Timestamp(9.996,'gazebo-q2'),'past',None);future=(Timestamp(10.004,'gazebo-q2'),'future',None)
        runtime.observed_samples=deque([past,future]);runtime.latest_pose=None
        runtime.select_observed_pose();self.assertEqual(runtime.latest_pose,past)
        runtime.link.sim=10.004;runtime.select_observed_pose();self.assertEqual(runtime.latest_pose,future)
        self.assertEqual(future[0].seconds,10.004)

    def test_only_future_pose_does_not_become_ready(self):
        from p2_drone.adapters.px4.balloon_runtime import LiveRuntime
        from collections import deque
        from types import SimpleNamespace
        runtime=LiveRuntime.__new__(LiveRuntime);runtime.link=SimpleNamespace(sim=10.)
        runtime.observed_samples=deque([(Timestamp(10.004,'gazebo-q2'),object(),None)]);runtime.latest_pose=None
        runtime.select_observed_pose();self.assertIsNone(runtime.latest_pose)

class InvalidObservedPortTests(unittest.TestCase):
    def test_missing_or_paused_pose_has_no_fabricated_source_or_values(self):
        from unittest.mock import Mock
        from types import SimpleNamespace
        from p2_drone.adapters.px4.balloon_runtime import ObservedPort
        from p2_drone.core.types import Telemetry,DataQuality
        from p2_drone.mission.interfaces import BackendStatus
        for missing in (True,False):
            with self.subTest(missing=missing):
                b=Mock();b.read_telemetry.return_value=Telemetry(Timestamp(100,'host'))
                b.mission_status.return_value=BackendStatus(Timestamp(100,'host'))
                link=Mock();link.valid.return_value=False;link.now.return_value=Timestamp(20,'sim')
                r=SimpleNamespace(backend=b,link=link,latest_pose=None if missing else object(),pose_failure=None)
                port=ObservedPort(r);t=port.read_telemetry()
                self.assertEqual(t.received_at,Timestamp(20,'sim'));self.assertIsNone(t.source_timestamp)
                for field in (t.position,t.velocity,t.yaw):
                    self.assertIsNone(field.value);self.assertEqual(field.quality,DataQuality.INVALID)
                self.assertIsNone(port.mission_status().reference_frame)

    def test_shutdown_keeps_receiver_until_fresh_landing_confirmation(self):
        from unittest.mock import Mock,patch
        from types import SimpleNamespace
        from threading import RLock
        from p2_drone.adapters.px4.balloon_runtime import confirm_shutdown
        b=Mock();b.lock=RLock();b.messages={'status':SimpleNamespace(arming_state=1),'land':SimpleNamespace(landed=True)}
        b.fresh.side_effect=[False,True,True]
        with patch('p2_drone.adapters.px4.balloon_runtime.supervise_stop',return_value=False),patch('time.sleep') as pause:
            self.assertTrue(confirm_shutdown(b,'lost link',1))
        pause.assert_called_once();b.event.assert_called_once_with('q2_shutdown_landed_disarmed_observed')

    def test_shutdown_does_not_confirm_stale_landing(self):
        from unittest.mock import Mock,patch
        from threading import RLock
        from p2_drone.adapters.px4.balloon_runtime import confirm_shutdown
        b=Mock();b.lock=RLock();b.messages={}
        with patch('p2_drone.adapters.px4.balloon_runtime.supervise_stop',return_value=False),patch('time.monotonic',side_effect=[0,0,2]),patch('time.sleep'):
            self.assertFalse(confirm_shutdown(b,'lost link',1))
        b.event.assert_not_called()

class DeferredSourceTests(unittest.TestCase):
    def runtime(self):
        from collections import deque,Counter
        from threading import RLock
        from types import SimpleNamespace
        from unittest.mock import Mock
        from p2_drone.adapters.px4.balloon_runtime import LiveRuntime
        r=LiveRuntime.__new__(LiveRuntime);r.backend=SimpleNamespace(lock=RLock(),failure=None)
        r.link=SimpleNamespace(sim=10.);r.pending_inputs=deque();r.dds_arrivals={'position':[]}
        r.errors=Counter();r._receive=Mock();r.dds_source_last={}
        return r

    def test_future_topic_waits_for_clock_without_source_rewrite(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        r=self.runtime();m=SimpleNamespace(timestamp_sample=10_040_000)
        with patch('time.monotonic',return_value=100):r.receive('position',m)
        r._receive.assert_not_called();self.assertEqual(r.dds_arrivals['position'],[100])
        r.link.sim=10.044;r.flush_pending_inputs(100.05)
        r._receive.assert_called_once_with('position',m,received_host=100)
        self.assertEqual(m.timestamp_sample,10_040_000);self.assertIsNone(r.backend.failure)

    def test_unmatched_clock_expires_without_replacing_pose(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        r=self.runtime()
        with patch('time.monotonic',return_value=100):r.receive('position',SimpleNamespace(timestamp_sample=11_000_000))
        r.flush_pending_inputs(100.151)
        self.assertEqual(r.backend.failure,'source_wait_for_clock_timeout');r._receive.assert_not_called()

    def test_pending_messages_preserve_order_and_receipt_times(self):
        from types import SimpleNamespace
        from unittest.mock import patch,call
        r=self.runtime();a=SimpleNamespace(timestamp_sample=10_004_000);b=SimpleNamespace(timestamp_sample=10_008_000)
        with patch('time.monotonic',side_effect=[100,100.01]):
            r.receive('position',a);r.receive('position',b)
        r.link.sim=10.012;r.flush_pending_inputs(100.02)
        self.assertEqual(r._receive.call_args_list,[call('position',a,received_host=100),call('position',b,received_host=100.01)])

    def test_deferral_cannot_hide_a_real_source_regression(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        r=self.runtime()
        with patch('time.monotonic',side_effect=[100,100.01]):
            r.receive('position',SimpleNamespace(timestamp_sample=10_008_000))
            r.receive('position',SimpleNamespace(timestamp_sample=9_999_000))
        self.assertEqual(r.backend.failure,'raw_source_regression:position')
        r._receive.assert_not_called()

class SimulationIntervalTests(unittest.TestCase):
    def test_fsm_uses_actual_simulation_interval_for_slew(self):
        from dataclasses import replace
        from p2_drone.balloon.fsm import Phase,SafetyContext
        from p2_drone.core.types import Measurement,DataQuality,FlightState
        m,b=LiveRegressionTests().ground_tick(-.001)
        m.clock.advance(.025)
        stamp=m.clock.now();position=Position3D(0,0,.8)
        b.read_telemetry.return_value=replace(b.read_telemetry.return_value,
            received_at=stamp,source_timestamp=stamp,
            position=Measurement(position,DataQuality.VALID),flight_state=FlightState.AIRBORNE)
        m.phase=Phase.SEARCH;m.last_now_s=stamp.seconds-.025;m.tracker.last_stamp=stamp.seconds
        m.tick(safety=SafetyContext(True,True,True,False,False,.9),pose=BodyPose(stamp,position,0,0,0))
        self.assertEqual(m.phase,Phase.SEARCH)
        self.assertAlmostEqual(m.control.last_yaw_rate,m.config.control.max_yaw_acceleration_rps2*.025)

    def test_zero_elapsed_simulation_does_not_advance_reference(self):
        from p2_drone.balloon.control import VisualController
        from p2_drone.balloon.config import load_config
        c=VisualController(load_config('configs/balloon_mission.yaml').control)
        c.last_velocity=(.1,0,0);c.last_yaw_rate=.1
        p=BodyPose(Timestamp(1,'sim'),Position3D(0,0,1),.2,0,0)
        r=c.move(p,(.18,0,0),.25,0,p.timestamp)
        self.assertEqual(r.trajectory.position,p.position);self.assertEqual(r.heading.radians,p.heading)
        self.assertEqual(r.trajectory.velocity.x,0);self.assertEqual(c.last_yaw_rate,0)

if __name__=='__main__':unittest.main()
