import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from p2_drone.adapters.px4.backend import PX4Backend
from p2_drone.adapters.px4.coordinates import LocalOrigin
from p2_drone.adapters.px4.transport import message_hash, resolve_topic
from p2_drone.core.clock import ManualClock
from p2_drone.core.types import (CommandStatus, DataQuality, Position3D, Timestamp,
                                  Velocity3D, FlightState)
from p2_drone.mission.interfaces import MissionBackend
from p2_drone.trajectory import Acceleration3D


class FakeTransport:
    def __init__(self):
        self.sent = []
        self.receiver = None
        self.error = None
        self.fail = False

    def publish(self, key, **fields):
        if self.fail:
            raise OSError('transport failed')
        self.sent.append((key, fields))


class PX4Test(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock(100, 'test-monotonic')
        self.transport = FakeTransport()
        self.b = PX4Backend(self.transport, clock=self.clock,
            wall_time=lambda: self.clock.now().seconds+1000, authorized=True,
            sitl_evidence={'model': 'gz_x500'}, source_clock_guard_s=0)
        self.pos = NS(timestamp=0, timestamp_sample=0, x=4., y=-2., z=.3,
            vx=0., vy=0., vz=0., xy_valid=True, z_valid=True, v_xy_valid=True,
            v_z_valid=True, xy_reset_counter=0, z_reset_counter=0,
            vxy_reset_counter=0, vz_reset_counter=0, heading_reset_counter=0,
            ref_timestamp=100, heading=0.)
        self.status = NS(timestamp=0, arming_state=1, nav_state=4, failsafe=False,
            pre_flight_checks_pass=True, system_id=1, component_id=1)
        self.land = NS(timestamp=0, landed=True, ground_contact=True)
        self.sync = NS(timestamp=0, estimated_offset=-1000000000)
        self.refresh()
        self.b.connect()

    def refresh(self, dt=0):
        self.clock.advance(dt)
        stamp = int((self.clock.now().seconds+1000)*1e6)
        for key, obj in [('position', self.pos), ('status', self.status),
                         ('land', self.land), ('sync', self.sync)]:
            obj.timestamp = stamp
            if key == 'position': obj.timestamp_sample = stamp
            self.b.receive(key, obj)

    def ack(self, command, result=0, target_component=191):
        self.b.receive('ack', NS(timestamp=int((self.clock.now().seconds+1000)*1e6),
            command=command, result=result, target_system=245, target_component=target_component))

    def active(self):
        self.b.prepare()
        for _ in range(43):
            self.refresh(.05)
            self.b.service()
        self.ack(176)
        self.status.nav_state = 14
        self.refresh(.05); self.b.service()
        self.ack(400)
        self.status.arming_state = 2
        self.refresh(.05); self.b.service()
        self.assertEqual(self.b.stage, 'ACTIVE')

    def test_coordinate_round_trip_displaced_origin(self):
        origin = LocalOrigin(Position3D(10,-20,3), ())
        for x,y in [(0,0),(1.5,0),(1.5,1.5),(0,1.5)]:
            p=Position3D(x,y,1.8)
            ned=origin.to_ned(p)
            self.assertAlmostEqual(ned.z,1.2)
            self.assertEqual(origin.from_ned(ned),p)

    def test_vertical_velocity_and_acceleration_signs(self):
        self.assertEqual(LocalOrigin.velocity(Velocity3D(1,2,3)), Velocity3D(1,2,-3))
        self.assertEqual(LocalOrigin.acceleration(Acceleration3D(1,2,3)), Acceleration3D(1,2,-3))

    def test_origin_requires_landed_disarmed_valid_preflight(self):
        for obj, field, value in [(self.land,'landed',False),(self.status,'arming_state',2),
                (self.status,'pre_flight_checks_pass',False),(self.pos,'z_valid',False)]:
            old=getattr(obj,field); setattr(obj,field,value); self.refresh()
            with self.assertRaises(RuntimeError): self.b.capture_origin()
            setattr(obj,field,old); self.refresh()
        self.b.capture_origin()
        self.assertEqual(self.b.read_telemetry().position.value,Position3D(0,0,0))

    def test_unknown_origin_not_zero(self):
        self.assertIsNone(self.b.read_telemetry().position.value)

    def test_mapping_validity_and_nonfinite(self):
        self.b.capture_origin()
        self.pos.z=-.7; self.pos.vz=-.2; self.refresh(.1)
        t=self.b.read_telemetry()
        self.assertAlmostEqual(t.position.value.z,1)
        self.assertAlmostEqual(t.velocity.value.z,.2)
        self.pos.xy_valid=False; self.refresh(.1)
        self.assertEqual(self.b.read_telemetry().position.quality,DataQuality.INVALID)
        self.pos.x=float('nan'); self.refresh(.1)
        self.assertIsNone(self.b.read_telemetry().position.value)

    def test_reset_invalidates_reference(self):
        self.b.capture_origin()
        self.pos.z_reset_counter+=1; self.refresh(.1)
        self.assertEqual(self.b.failure,'estimator_reference_reset')
        self.assertEqual(self.b.read_telemetry().position.quality,DataQuality.INVALID)

    def test_clock_domains_are_normalized_not_receipt_substitution(self):
        self.b.capture_origin()
        self.clock.advance(.1)
        t=self.b.read_telemetry()
        self.assertEqual(t.source_timestamp,Timestamp(100,'test-monotonic'))
        self.assertEqual(t.received_at,Timestamp(100,'test-monotonic'))
        self.assertAlmostEqual(self.clock.now().seconds-t.source_timestamp.seconds,.1)

    def test_backward_timestamp_fails(self):
        self.pos.timestamp-=10000
        self.pos.timestamp_sample-=10000
        self.b.receive('position',self.pos)
        self.assertEqual(self.b.failure,'source_clock_backwards')

    def test_future_or_stale_telemetry_not_ready(self):
        self.pos.timestamp+=1000000; self.pos.timestamp_sample+=1000000; self.b.receive('position',self.pos)
        self.assertFalse(self.b.link_valid())
        self.refresh(); self.clock.advance(.3)
        self.assertFalse(self.b.link_valid())

    def test_sitl_authorization_is_required(self):
        self.b.authorized=False
        with self.assertRaises(RuntimeError):self.b.prepare()
        with self.assertRaises(RuntimeError):self.b.command(400,param1=1.)
        self.assertEqual(self.transport.sent,[])

    def test_passive_service_publishes_no_flight_commands(self):
        for _ in range(50):self.refresh(.05);self.b.service()
        self.assertEqual(self.transport.sent,[])

    def test_prestream_before_offboard_and_arm_separate_confirmations(self):
        self.b.prepare()
        for _ in range(40):self.refresh(.05);self.b.service()
        self.assertFalse(any(k=='command' for k,_ in self.transport.sent))
        self.refresh(.15);self.b.service()
        self.assertEqual(self.b.pending['command'],176)
        self.ack(176);self.refresh(.05);self.b.service()
        self.assertEqual(self.b.stage,'MODE_PENDING')  # ACK alone insufficient.
        self.status.nav_state=14;self.refresh(.05);self.b.service()
        self.assertEqual(self.b.pending['command'],400)
        self.status.arming_state=2;self.refresh(.05);self.b.service()
        self.assertEqual(self.b.stage,'ARM_PENDING')  # telemetry alone insufficient.
        self.ack(400);self.refresh(.05);self.b.service()
        self.assertEqual(self.b.stage,'ACTIVE')

    def test_ack_identity_and_rejection(self):
        self.b.prepare();self.b.command(176,param1=1.,param2=6.)
        self.ack(176,2,target_component=1)
        self.assertIsNone(self.b.failure)
        self.ack(176,2)
        self.assertEqual(self.b.failure,'command_rejected:176:2')

    def test_ack_timeout(self):
        self.b.prepare();self.b.command(176,param1=1.,param2=6.)
        self.b.stage='MODE_PENDING'
        self.refresh(5.1);self.b.service()
        self.assertEqual(self.b.failure,'command_ack_timeout')

    def test_heartbeat_periodic_and_nan_semantics(self):
        self.active()
        self.b.send_reference(self.b.hold(Position3D(0,0,1)))
        for _ in range(4):self.refresh(.05);self.b.service()
        refs=[v for k,v in self.transport.sent if k=='reference']
        self.assertAlmostEqual(refs[-1]['position'][2],-.7)
        self.assertTrue(math.isnan(refs[-1]['yawspeed']))
        self.assertTrue(all(math.isnan(v) for v in refs[-1]['jerk']))
        self.assertAlmostEqual(self.b.heartbeat_times[-1]-self.b.heartbeat_times[-2],.05)

    def test_reference_watchdog_lands_and_stops_old_setpoints(self):
        self.active()
        for _ in range(12):self.refresh(.05);self.b.service()
        self.assertEqual(self.b.failure,'reference_watchdog')
        n=len([1 for k,_ in self.transport.sent if k=='reference'])
        self.refresh(.1);self.b.service()
        self.assertEqual(len([1 for k,_ in self.transport.sent if k=='reference']),n)
        self.assertEqual(self.b.pending['command'],21)

    def test_offboard_loss_aborts(self):
        self.active();self.status.nav_state=4
        self.refresh(.05);self.b.service()
        self.assertEqual(self.b.failure,'offboard_or_arming_lost')
        self.assertTrue(self.b.aborting)

    def test_communication_loss_does_not_claim_abort(self):
        self.active();self.clock.advance(.3);self.b.service()
        self.assertEqual(self.b.stage,'STOPPED')
        self.assertEqual(self.b.failure,'communication_watchdog')
        self.assertIsNot(self.b.mission_status().safe_interrupt_confirmed,True)

    def test_land_handoff_and_precontact_not_postcontact_zero(self):
        self.active();self.b.request_land()
        self.land.landed=False;self.land.ground_contact=False
        self.pos.z=.2;self.pos.vz=.12;self.refresh(.1)
        self.b.send_reference(self.b.hold(Position3D(0,0,.08)))
        self.b.service()
        self.assertEqual(self.b.stage,'AUTO_LAND')
        self.clock.advance(.02)
        self.land.landed=True;self.land.ground_contact=True
        self.land.timestamp=int((self.clock.now().seconds+1000)*1e6)
        self.b.receive('land',self.land)
        self.pos.vz=0;self.refresh(.02)
        self.assertAlmostEqual(self.b.mission_status().precontact_vertical_velocity_mps,-.12)
        self.assertTrue(self.b.mission_status().landed)

    def test_missing_precontact_remains_none(self):
        self.b.airborne_seen=True;self.b.last_contact=False
        self.b.position_history.clear();self.b.receive('land',self.land)
        self.assertIsNone(self.b.precontact_velocity)

    def test_abort_requires_landed_and_disarmed(self):
        self.active();self.land.landed=False;self.land.ground_contact=False;self.refresh(.05)
        self.b.request_safe_interrupt('operator')
        self.ack(21);self.refresh(.05)
        self.assertFalse(self.b.mission_status().safe_interrupt_confirmed)
        self.land.landed=True;self.refresh(.05)
        self.assertFalse(self.b.mission_status().safe_interrupt_confirmed)
        self.status.arming_state=1;self.refresh(.05)
        self.assertTrue(self.b.mission_status().safe_interrupt_confirmed)

    def test_publication_failure_stops_heartbeat(self):
        self.b.prepare();self.transport.fail=True;self.b.service()
        self.assertEqual(self.b.stage,'STOPPED')
        self.assertIn('publication_or_service_failed',self.b.failure)

    def test_disconnect_no_more_publication(self):
        self.active();self.b.disconnect();n=len(self.transport.sent)
        self.refresh(.1);self.b.service();self.assertEqual(len(self.transport.sent),n)

    def test_delayed_heartbeat_resets_prestream(self):
        self.b.prepare();self.b.service()
        self.refresh(2.2);self.b.service()
        self.assertEqual(self.b.stage,'PRESTREAM')
        self.assertFalse(any(k=='command' for k,_ in self.transport.sent))

    def test_delayed_heartbeat_in_flight_aborts(self):
        self.active();self.refresh(.3);self.b.service()
        self.assertEqual(self.b.failure,'heartbeat_watchdog')

    def test_paused_or_repeated_telemetry_does_not_earn_hover(self):
        from p2_drone.mission.monitor import TelemetryGuard
        self.b.capture_origin();guard=TelemetryGuard(.25,.25)
        self.assertTrue(guard.check(self.b.read_telemetry(),self.clock.now()).valid)
        self.clock.advance(.1)
        self.assertFalse(guard.check(self.b.read_telemetry(),self.clock.now()).valid)
        self.clock.advance(.2)
        self.assertFalse(self.b.link_valid())

    def test_wall_clock_jump_stops_control(self):
        self.active();self.b.wall_time=lambda:self.clock.now().seconds+1001
        self.refresh(.05);self.b.service()
        self.assertEqual(self.b.failure,'host_wall_clock_jump')

    def test_stale_land_does_not_imply_grounded(self):
        self.clock.advance(1.6)
        self.assertIsNone(self.b.mission_status().landed)
        self.assertEqual(self.b.read_telemetry().flight_state,FlightState.UNKNOWN)

    def test_land_mode_requires_ack_and_navigation_confirmation(self):
        self.active()
        self.b.request_safe_interrupt('operator')
        self.ack(21)
        self.assertFalse(self.b.auto_land_confirmed)
        self.status.nav_state=18
        self.refresh(.05)
        self.assertTrue(self.b.auto_land_confirmed)
        self.assertIn('auto_land_mode_confirmed',[e['code'] for e in self.b.events])

    def test_ack_with_sync_offset_is_accepted_but_old_ack_is_not(self):
        self.b.prepare();self.b.command(176,param1=1.,param2=6.)
        self.clock.advance(.02)
        ack=NS(timestamp=int((self.clock.now().seconds+1000-.045)*1e6),
            command=176,result=0,target_system=245,target_component=191)
        self.b.receive('ack',ack)
        self.assertTrue(self.b.acknowledged())
        self.b.command(176,param1=1.,param2=6.)
        self.b.receive('ack',ack)
        self.assertFalse(self.b.acknowledged())
        ack.timestamp-=500000
        self.b.receive('ack',ack)
        self.assertFalse(self.b.acknowledged())

    def test_second_flight_restores_idle_mode_then_requires_full_preflight(self):
        self.status.nav_state=14;self.status.pre_flight_checks_pass=False
        self.status.gcs_connection_lost=False;self.refresh()
        self.b.prepare()
        self.assertEqual(self.b.stage,'IDLE_MODE_PENDING')
        self.assertEqual(self.b.pending['command'],176)
        self.assertFalse(any(k in ('reference','heartbeat') for k,_ in self.transport.sent))
        self.ack(176);self.status.nav_state=4
        self.refresh(.05);self.b.service()
        self.assertEqual(self.b.stage,'IDLE_MODE_PENDING')
        self.assertFalse(any(k=='command' and v['command']==400 for k,v in self.transport.sent))
        self.status.pre_flight_checks_pass=True;self.refresh(.05);self.b.service()
        self.assertEqual(self.b.stage,'PRESTREAM')
        self.assertIsNotNone(self.b.origin)

    def test_second_flight_mode_rejection_cannot_arm(self):
        self.status.nav_state=14;self.status.pre_flight_checks_pass=False
        self.status.gcs_connection_lost=False;self.refresh()
        self.b.prepare();self.ack(176,2);self.refresh(.05);self.b.service()
        self.assertIn('command_rejected',self.b.failure)
        self.assertFalse(any(k=='command' and v['command']==400 for k,v in self.transport.sent))

    def test_nonfinite_estimate_not_valid_for_commands(self):
        self.pos.vz=float('nan');self.refresh(.05)
        self.assertFalse(self.b.link_valid())
        with self.assertRaises(RuntimeError):self.b.capture_origin()

    def test_square_runner_reuses_fsm_through_px4_port_without_ros(self):
        from p2_drone.adapters.px4.runner import run_square
        from p2_drone.core.config import load_square_config
        from p2_drone.mission.config import MissionConfig
        self.active()
        profile=load_square_config(Path(__file__).resolve().parents[2]/'configs/square_dev.yaml')
        def advance(seconds):
            remaining=seconds
            while remaining>1e-8:
                dt=min(.05,remaining)
                r=self.b.reference
                if self.b.stage=='AUTO_LAND':
                    self.status.nav_state=18
                    self.ack(21)
                    self.pos.x,self.pos.y,self.pos.z=4.,-2.,.3
                    self.pos.vx=self.pos.vy=self.pos.vz=0.
                    self.land.landed=self.land.ground_contact=True
                    self.status.arming_state=1
                elif r is not None:
                    p=self.b.origin.to_ned(r.position)
                    v=self.b.origin.velocity(r.velocity)
                    self.pos.x,self.pos.y,self.pos.z=p.x,p.y,p.z
                    self.pos.vx,self.pos.vy,self.pos.vz=v.x,v.y,v.z
                    if r.position.z>.02:
                        self.land.landed=self.land.ground_contact=False
                self.refresh(dt)
                self.b.service()
                remaining-=dt
        with patch('p2_drone.adapters.px4.runner.time.monotonic',side_effect=lambda:self.clock.now().seconds), \
                patch('p2_drone.adapters.px4.runner.time.sleep',side_effect=advance):
            run=run_square(self.b,profile,MissionConfig(),[False])
        self.assertEqual(run.result,'COMPLETED',run.failures)
        self.assertEqual(run.visited,('A','B','C','D'))
        self.assertEqual(len(run.hovers),4)
        self.assertTrue(run.landing_confirmed)
        self.assertEqual(run.truth_samples,())
        self.assertTrue(self.b.auto_land_confirmed)

    def test_conservative_clock_guard_handles_small_dds_lead_without_hover_credit(self):
        self.b.source_clock_guard_s=.02
        self.b.source.clear();self.refresh()
        self.b.capture_origin()
        self.b.command(176,param1=1.,param2=6.)
        ack=NS(timestamp=int((self.clock.now().seconds+1000+.0032)*1e6),
            command=176,result=0,target_system=245,target_component=191)
        self.b.receive('ack',ack)
        self.assertTrue(self.b.acknowledged())
        self.pos.timestamp=self.pos.timestamp_sample=ack.timestamp
        self.b.receive('position',self.pos)
        t=self.b.read_telemetry()
        self.assertEqual(t.position.quality,DataQuality.VALID)
        self.assertAlmostEqual(self.clock.now().seconds-t.source_timestamp.seconds,.0168,places=5)
        a=self.b.stamp(int((self.clock.now().seconds+1000)*1e6))
        b=self.b.stamp(int((self.clock.now().seconds+1060)*1e6))
        self.assertAlmostEqual(b.seconds-a.seconds,60.)
        self.clock.advance(.24)
        self.assertFalse(self.b.fresh('position',.25))  # conservative: uncertainty consumes age budget

    def test_backend_protocol(self):
        self.assertIsInstance(self.b,MissionBackend)

    def test_topic_versions_and_ambiguity(self):
        graph=[('/fmu/out/vehicle_status_v4',['px4_msgs/msg/VehicleStatus'])]
        self.assertEqual(resolve_topic(graph,'out','vehicle_status','VehicleStatus',4),graph[0][0])
        for bad in [graph+[('/fmu/out/vehicle_status_v5',['px4_msgs/msg/VehicleStatus'])],
                    [('/fmu/out/vehicle_status_v5',['px4_msgs/msg/VehicleStatus'])],
                    [('/fmu/out/vehicle_status_v4',['px4_msgs/msg/Other'])]]:
            with self.assertRaises(RuntimeError):resolve_topic(bad,'out','vehicle_status','VehicleStatus',4)

    def test_message_hash_ignores_comments_constants_not_field_layout(self):
        a='uint64 timestamp\nfloat32[3] position\n'
        self.assertEqual(message_hash(a),message_hash('# comment\nuint32 VERSION = 4\n'+a))
        self.assertNotEqual(message_hash(a),message_hash(a+'bool valid\n'))

    def test_ros_imports_isolated(self):
        result=subprocess.run([sys.executable,'-c',
            'import p2_drone.cli; import p2_drone.adapters.px4.backend; '
            'import p2_drone.adapters.px4.runner; import sys; '
            'assert "rclpy" not in sys.modules; assert "px4_msgs" not in sys.modules'],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)

    def test_cli_flight_requires_opt_in_before_ros_import(self):
        result=subprocess.run([sys.executable,'-c','from p2_drone.cli import main; raise SystemExit(main())','px4-smoke'],capture_output=True,text=True)
        self.assertEqual(result.returncode,2)
        self.assertIn('--allow-sitl-flight',result.stderr)
        self.assertNotIn('rclpy',result.stderr)


if __name__=='__main__':unittest.main()
