"""Q2 BEST_EFFORT command loss: bounded retries never replace ACK/state."""
import unittest
from types import SimpleNamespace as NS
from p2_drone.adapters.px4.balloon_runtime import ClockedVisualPX4Backend
from p2_drone.core.clock import ManualClock
from p2_drone.core.types import Timestamp,Position3D
from test_px4 import FakeTransport

class ArmDeliveryTests(unittest.TestCase):
    def setUp(self):
        self.clock=ManualClock(99,'test');self.t=FakeTransport()
        self.b=ClockedVisualPX4Backend(self.t,NS(direct_sim=False),clock=self.clock,
            wall_time=lambda:self.clock.now().seconds+1000,authorized=True,sitl_evidence={'sitl':True})
        self.b.stamp=lambda raw:Timestamp(raw/1e6-1000,'test')
        self.status=NS(arming_state=1,nav_state=14,failsafe=False,gcs_connection_lost=False,
                       system_id=1,component_id=1,pre_flight_checks_pass=True)
        self.land=NS(landed=True,ground_contact=True)
        self.pos=NS(x=0.,y=0.,z=0.,vx=0.,vy=0.,vz=0.,xy_valid=True,z_valid=True,
            v_xy_valid=True,v_z_valid=True,heading=0.,xy_reset_counter=0,z_reset_counter=0,
            vxy_reset_counter=0,vz_reset_counter=0,heading_reset_counter=0,ref_timestamp=1)
        self.refresh()
        for _ in range(20):self.refresh(.05)
        self.b.capture_origin();self.b.reference=self.b.hold(Position3D(0,0,0))
        self.b.command(400,param1=1.0);self.b.stage='ARM_PENDING';self.b.stage_started=100
    def refresh(self,dt=0):
        self.clock.advance(dt);stamp=int((self.clock.now().seconds+1000)*1e6)
        for key,m in [('position',self.pos),('status',self.status),('land',self.land),('sync',NS(estimated_offset=-1000000000))]:
            m.timestamp=m.timestamp_sample=stamp;self.b.receive(key,m)
    def tick(self,dt):self.refresh(dt);self.b.service()
    def arms(self):return [f for k,f in self.t.sent if k=='command' and f['command']==400]
    def test_loss_retries_twice_without_extending_deadline_or_force(self):
        sent=self.b.pending['sent'];watermark=self.b.pending['ack_watermark_us']
        for _ in range(101):self.tick(.05)
        self.assertEqual(len(self.arms()),3)
        self.assertEqual([m.get('confirmation',0) for m in self.arms()],[0,1,2])
        self.assertTrue(all(m.get('param2',0)==0 for m in self.arms()))
        self.assertEqual(self.b.pending['sent'],sent)
        self.assertEqual(self.b.pending['ack_watermark_us'],watermark)
        self.assertEqual(self.b.failure,'command_ack_timeout')
    def test_no_retry_after_ack_even_without_armed_state(self):
        self.b.receive('ack',NS(timestamp=1100000001,command=400,result=0,target_system=245,target_component=191))
        for _ in range(20):self.tick(.05)
        self.assertEqual(len(self.arms()),1);self.assertEqual(self.b.stage,'ARM_PENDING')
    def test_no_retry_when_armed_without_ack(self):
        self.status.arming_state=2
        for _ in range(20):self.tick(.05)
        self.assertEqual(len(self.arms()),1);self.assertEqual(self.b.stage,'ARM_PENDING')
    def test_gcs_absence_prevents_retransmission(self):
        self.status.gcs_connection_lost=True
        for _ in range(20):self.tick(.05)
        self.assertEqual(len(self.arms()),1)
    def test_rejected_ack_aborts_without_retry(self):
        self.b.receive('ack',NS(timestamp=1100000001,command=400,result=2,target_system=245,target_component=191))
        self.tick(.05)
        self.assertEqual(len(self.arms()),1);self.assertEqual(self.b.failure,'command_rejected:400:2')
