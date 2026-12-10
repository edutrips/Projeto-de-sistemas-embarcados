"""Q2-03 logic tests: no ROS, real PX4, image dependency or hardware."""
from dataclasses import replace
from math import pi
from pathlib import Path
import json,math,tempfile,unittest
from unittest.mock import Mock
from p2_drone.balloon.config import load_config,Profile,OFFICIAL_FLIGHT_BLOCKERS
from p2_drone.balloon.pose import BodyPose,PoseBuffer,norm,sub
from p2_drone.balloon.tracking import Tracker,VisualPacket,TrackState
from p2_drone.balloon.control import VisualController
from p2_drone.balloon.fsm import BalloonMission,Phase,SafetyContext,hold_authorized
from p2_drone.balloon.integration import ImageClockMapping,ObservationInbox,align_frame
from p2_drone.core.clock import ManualClock
from p2_drone.core.types import Timestamp,Position3D
from p2_drone.perception.observations import BalloonObservation,FrameObservations
from p2_drone.simulation.balloon_mission import run_scenario,ObservedPort
from p2_drone.simulation.backend import KinematicBackend
from p2_drone.simulation.config import load_simulation_config


def obs(t=0.,body=(3.,0.,.242),color='red',identity='temporary',clearance=.9,error=.05,valid=True,certified=False):
    return BalloonObservation(t,t,t,identity,color,(320.,240.),(300,220,40,40),40.,1200.,.9,.9,valid,() if valid else ('clipped',),
        position_body_flu_m=body if valid else None,position_error_bound_m=error if valid else None,
        camera_center_distance_m=norm(body) if valid else None,
        clearance_proxy_m=clearance if valid else None,
        clearance_proxy_interval_m=(clearance-error,clearance+error) if valid else None,clearance_certified=certified)


def packet(t,objects=None,*,position=(0,0,0),heading=0.,clock_id='t',seq=None,valid=True):
    seq=round(t*100)+1 if seq is None else seq
    objects=tuple(objects if objects is not None else [obs(t)])
    frame=FrameObservations(seq,t,t,t,valid,(),objects)
    pose=BodyPose(Timestamp(t,clock_id),Position3D(*position),heading,0.,0.)
    return VisualPacket(frame,Timestamp(t,clock_id),pose,True)


class TrackingTests(unittest.TestCase):
    def setUp(self): self.config=load_config('configs/balloon_mission.yaml');self.tracker=Tracker(self.config.tracking)

    def update(self,t,objects=None,**kw):
        return self.tracker.update(packet(t,objects,**kw),Timestamp(t,'t'))

    def confirm(self):
        for t in (0.,.1,.2): self.update(t)
        return next(iter(self.tracker.tracks.values()))

    def test_single_confirmed_persistent_identity(self):
        tr=self.confirm();self.assertEqual(tr.state,TrackState.CONFIRMED)
        self.update(.3,[obs(.3,identity='different_detection_id')])
        self.assertEqual(list(self.tracker.tracks),[tr.identity]);self.assertEqual(tr.hits,4)

    def test_multiple_colors_and_same_color(self):
        for t in (0.,.1,.2):
            self.update(t,[obs(t,(3,-1,.242)),obs(t,(3,1,.242)),obs(t,(4,0,.242),'blue')])
        self.assertEqual(len(self.tracker.tracks),3)
        self.assertEqual(sum(t.color=='red' for t in self.tracker.tracks.values()),2)
        self.assertTrue(all(t.state==TrackState.CONFIRMED for t in self.tracker.tracks.values()))

    def test_pose_translation_compensation(self):
        self.update(0.,[obs(0.,(3,0,.242))])
        self.update(.1,[obs(.1,(2,0,.242))],position=(1,0,0))
        self.update(.2,[obs(.2,(1,0,.242))],position=(2,0,0))
        self.assertEqual(len(self.tracker.tracks),1)
        self.assertAlmostEqual(next(iter(self.tracker.tracks.values())).position_local_m[0],3.)

    def test_heading_compensation(self):
        self.update(0.,[obs(0.,(3,0,.242))])
        self.update(.1,[obs(.1,(0,3,.242))],heading=pi/2)
        self.assertEqual(len(self.tracker.tracks),1)

    def test_ambiguous_two_observations_to_one_track(self):
        self.confirm()
        self.update(.3,[obs(.3,(3,.01,.242),identity='a'),obs(.3,(3,-.01,.242),identity='b')])
        self.assertTrue(self.tracker.ambiguous);self.assertFalse(self.tracker.current)
        self.assertEqual(len(self.tracker.tracks),1)

    def test_ambiguous_one_observation_to_two_tracks(self):
        self.update(0.,[obs(0.,(3,-.15,.242),identity='a'),obs(0.,(3,.15,.242),identity='b')])
        self.update(.1,[obs(.1,(3,0,.242))])
        self.assertTrue(self.tracker.ambiguous)
        self.assertEqual(len(self.tracker.tracks),2)

    def test_lost_and_recovery_same_id(self):
        tr=self.confirm();identity=tr.identity
        self.update(.3,[]);self.assertEqual(tr.state,TrackState.LOST)
        for t in (.4,.5,.6): self.update(t)
        self.assertEqual(tr.state,TrackState.CONFIRMED);self.assertEqual(list(self.tracker.tracks),[identity])

    def test_visited_never_selected_twice(self):
        tr=self.confirm();self.tracker.select(tr.identity);self.tracker.complete(tr.identity)
        self.update(.3)
        self.assertTrue(tr.visited);self.assertEqual(tr.state,TrackState.VISITED)
        with self.assertRaises(ValueError):self.tracker.select(tr.identity)
        with self.assertRaises(ValueError):self.tracker.complete(tr.identity)

    def test_unreliable_rediscovery_is_not_new_target(self):
        tr=self.confirm();self.tracker.select(tr.identity);self.tracker.complete(tr.identity)
        self.update(.3,[obs(.3,(6,0,.242))])
        self.assertTrue(self.tracker.ambiguous);self.assertEqual(len(self.tracker.tracks),1)

    def test_invalid_quality_uncertainty_and_clipped_rejected(self):
        for o in [obs(valid=False),replace(obs(),geometric_quality=.1),replace(obs(),position_error_bound_m=3.)]:
            self.tracker=Tracker(self.config.tracking);self.update(0.,[o])
            self.assertFalse(self.tracker.tracks)

    def test_pose_uncertainty_rejected(self):
        p=packet(0.);p=replace(p,pose=replace(p.pose,position_error_m=5.))
        self.tracker.update(p,Timestamp(0,'t'));self.assertFalse(self.tracker.tracks)

    def test_repeated_stale_future_and_wrong_epoch(self):
        self.confirm()
        for p,now in [(packet(.2),Timestamp(.3,'t')),(packet(.3),Timestamp(1.,'t')),
                      (packet(2.),Timestamp(1.,'t')),(packet(.3,clock_id='other'),Timestamp(.3,'t'))]:
            self.assertFalse(self.tracker.update(p,now));self.assertFalse(self.tracker.current)

    def test_mapping_and_pose_skew_fail_closed(self):
        p=packet(0.)
        self.assertFalse(self.tracker.update(replace(p,clock_mapping_validated=False),Timestamp(0,'t')))
        self.assertFalse(self.tracker.update(replace(p,pose=replace(p.pose,timestamp=Timestamp(.1,'t'))),Timestamp(0,'t')))


class GeometryAndControlTests(unittest.TestCase):
    def setUp(self): self.config=load_config('configs/balloon_mission.yaml');self.pose=BodyPose(Timestamp(0,'t'),Position3D(2,3,1),0.,0.,0.)

    def test_flu_neu_and_ned_boundary_signs(self):
        from p2_drone.adapters.px4.coordinates import LocalOrigin
        from p2_drone.core.types import Velocity3D
        self.assertEqual(self.pose.vector_to_local((1,2,3)),(1.,-2.,3.))
        local=replace(self.pose,heading=pi/2).vector_to_local((1,0,1))
        self.assertAlmostEqual(local[0],0);self.assertAlmostEqual(local[1],1)
        self.assertEqual(LocalOrigin.velocity(Velocity3D(*local)).z,-1.)

    def test_full_attitude_roundtrip(self):
        p=replace(self.pose,heading=.7,roll=.08,pitch=-.1)
        v=(1.,2.,3.);back=p.vector_to_body(p.vector_to_local(v))
        for a,b in zip(v,back):self.assertAlmostEqual(a,b)
        self.assertAlmostEqual(norm(p.vector_to_local(v)),norm(v))

    def test_pose_buffer_interpolation_and_no_extrapolation(self):
        poses=PoseBuffer(maximum_gap_s=.2)
        poses.push(replace(self.pose,heading=pi-.05))
        poses.push(replace(self.pose,timestamp=Timestamp(.1,'t'),position=Position3D(4,3,1),heading=-pi+.05))
        mid=poses.at(Timestamp(.05,'t'))
        self.assertAlmostEqual(mid.position.x,3.)
        self.assertAlmostEqual(abs(mid.heading),pi)
        self.assertIsNone(poses.at(Timestamp(.2,'t')));self.assertIsNone(poses.at(Timestamp(.05,'other')))
        with self.assertRaises(ValueError):poses.push(self.pose)

    def test_reference_velocity_acceleration_step_and_yaw_saturation(self):
        ctl=VisualController(self.config.control)
        for _ in range(40):
            r=ctl.move(self.pose,(10,5,10),5.,.05,Timestamp(1,'t'))
            self.assertLessEqual(norm((r.trajectory.velocity.x,r.trajectory.velocity.y,r.trajectory.velocity.z)),.180000001)
            self.assertLessEqual(abs(r.trajectory.velocity.z),.120000001)
            self.assertLessEqual(norm((r.trajectory.acceleration.x,r.trajectory.acceleration.y,r.trajectory.acceleration.z)),.300000001)
            self.assertLessEqual(norm(sub((r.trajectory.position.x,r.trajectory.position.y,r.trajectory.position.z),(2,3,1))),.040000001)
            self.assertLessEqual(abs(r.heading.radians-self.pose.heading),.25*.05+1e-9)

    def test_emergency_brake_does_not_reuse_forward_motion(self):
        ctl=VisualController(self.config.control)
        for _ in range(10):ctl.move(self.pose,(.18,0,0),.2,.05,Timestamp(0,'t'))
        r=ctl.stop(self.pose,Timestamp(0,'t'))
        self.assertEqual(r.trajectory.position,self.pose.position);self.assertEqual(r.trajectory.velocity.x,0.)

    def test_safety_lower_bound_blocks_advance(self):
        ctl=VisualController(self.config.control)
        tr=Mock(position_local_m=self.pose.point_to_local((1.51,.03,.242)),last_seen_s=0.,observation=obs(body=(1.51,.03,.242),clearance=.9,error=.4))
        r=ctl.target(tr,self.pose,self.config.profile,.05,Timestamp(.2,'t'),advance=True)
        self.assertEqual(r.trajectory.velocity.x,0.)

    def test_official_interval_requires_whole_band_and_certification(self):
        official=load_config('configs/balloon_mission.yaml','official').profile
        self.assertFalse(hold_authorized(obs(clearance=.025,error=.005),official))
        self.assertTrue(hold_authorized(obs(clearance=.025,error=.005,certified=True),official))
        for center,error in [(.025,.03),(.045,.01),(0.,0.)]:
            self.assertFalse(hold_authorized(obs(clearance=center,error=error,certified=True),official))

    def test_image_mapping_inbox_and_pose_alignment(self):
        inbox=ObservationInbox();p=packet(0.)
        inbox.put(p.frame);inbox.put(p.frame);self.assertEqual(inbox.dropped,1)
        frame=inbox.take();self.assertIsNone(inbox.take())
        poses=PoseBuffer();poses.push(p.pose)
        aligned=align_frame(frame,Timestamp(0,'t'),ImageClockMapping('sim','t',0.,.1),poses)
        self.assertTrue(aligned.clock_mapping_validated)
        with self.assertRaises(ValueError):align_frame(frame,Timestamp(.2,'t'),ImageClockMapping('sim','t',0.,.1),poses)


class ConfigurationAndTimerTests(unittest.TestCase):
    def test_config_forbids_coordinates_and_official_relaxation(self):
        import yaml
        data=yaml.safe_load(Path('configs/balloon_mission.yaml').read_text())
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'bad.yaml'
            data['balloon_positions']=[[3,0,1]];path.write_text(yaml.safe_dump(data))
            with self.assertRaises(ValueError):load_config(path)
        with self.assertRaises(ValueError):Profile('official',0,.06,.03,60.)
        with self.assertRaises(ValueError):load_config('configs/balloon_mission.yaml','official',5.)

    def test_official_gate_sends_nothing(self):
        b=Mock();clock=ManualClock()
        m=BalloonMission(load_config('configs/balloon_mission.yaml','official'),b,clock)
        m.start();self.assertEqual(m.phase,Phase.FAILED);self.assertEqual(b.mock_calls,[])
        self.assertEqual(len(OFFICIAL_FLIGHT_BLOCKERS),6)

    def test_unverified_space_prevents_takeoff(self):
        plant=KinematicBackend(load_simulation_config('configs/simulation.yaml'));port=ObservedPort(plant)
        m=BalloonMission(load_config('configs/balloon_mission.yaml'),port,plant.clock);m.start();m.tick()
        self.assertNotEqual(m.phase,Phase.TAKEOFF);self.assertIn('controlled_space_or_landing_unverified',m.failures)

    def _holding(self,official=False):
        cfg=load_config('configs/balloon_mission.yaml','official' if official else 'development')
        sim=replace(load_simulation_config('configs/simulation.yaml'),initial_position_m=Position3D(0,0,1.2))
        plant=KinematicBackend(sim);port=ObservedPort(plant);port.connect()
        m=BalloonMission(cfg,port,plant.clock,official_logic_test=official)
        m.phase=Phase.HOLD
        def p():
            t=plant.clock.now().seconds
            o=obs(t,body=(1.51,.03,.242),clearance=.025 if official else .9,error=.005 if official else .05,certified=official)
            return packet(t,[o],position=(0,0,1.2),clock_id=plant.clock.now().clock_id)
        for _ in range(3):
            m.tracker.update(p(),plant.clock.now());plant.advance(.1)
        target=next(iter(m.tracker.tracks));m.tracker.select(target);m.target_id=target
        return m,plant,p

    def test_repeated_image_resets_hold_immediately_and_brakes(self):
        m,plant,p=self._holding();s=SafetyContext(True,True,True,True,False,.9)
        for _ in range(12):m.tick(p(),safety=s);plant.advance(.1)
        self.assertGreater(m.hover.duration_s,.5)
        old=p();m.tick(old,safety=s);plant.advance(.1);m.tick(old,safety=s)
        self.assertEqual(m.hover.duration_s,0.);self.assertEqual(m.phase,Phase.RECOVER)
        self.assertEqual(m.reference.trajectory.velocity.x,0.)

    def test_invalid_or_stale_frame_resets_hold(self):
        for stale in (False,True):
            m,plant,p=self._holding();s=SafetyContext(True,True,True,True,False,.9)
            for _ in range(5):m.tick(p(),safety=s);plant.advance(.1)
            bad=p()
            if stale: bad=replace(bad,timestamp=Timestamp(0,plant.clock.now().clock_id))
            else: bad=replace(bad,frame=replace(bad.frame,valid_frame=False))
            m.tick(bad,safety=s)
            self.assertEqual(m.hover.duration_s,0.)

    def test_no_new_frame_never_adds_hold_credit(self):
        m,plant,p=self._holding();s=SafetyContext(True,True,True,True,False,.9)
        m.tick(p(),safety=s);plant.advance(.1);m.tick(p(),safety=s)
        before=m.hover.duration_s;plant.advance(.05);m.tick(None,safety=s)
        self.assertEqual(m.hover.duration_s,before)
        plant.advance(.3);m.tick(None,safety=s);self.assertEqual(m.hover.duration_s,0.)

    def test_collision_and_unobservable_collision_cannot_credit_hold(self):
        for collision in (True,None):
            m,plant,p=self._holding();s=SafetyContext(True,True,True,True,collision,.9)
            m.tick(p(),safety=s)
            self.assertEqual(m.hover.duration_s,0.)
            if collision:self.assertEqual(m.phase,Phase.ABORT)

    def test_telemetry_interruption_resets_hold(self):
        m,plant,p=self._holding();s=SafetyContext(True,True,True,True,False,.9)
        for _ in range(5):m.tick(p(),safety=s);plant.advance(.1)
        m.backend.broken_link=True;m.tick(p(),safety=s)
        self.assertEqual(m.hover.duration_s,0.);self.assertIsNotNone(m.reference)
        self.assertEqual(m.reference.trajectory.velocity.x,0.)

    def test_clock_epoch_change_aborts(self):
        m,plant,p=self._holding();m.clock=ManualClock(10,'other');m.tick(safety=SafetyContext(True,True,True,True,False,.9))
        self.assertEqual(m.phase,Phase.FAILED)

    def test_autonomy_imports_and_source_have_no_truth_access(self):
        import ast
        for name in ('fsm','tracking','control'):
            text=Path(f'src/p2_drone/balloon/{name}.py').read_text();tree=ast.parse(text)
            modules=[n.module or '' for n in ast.walk(tree) if isinstance(n,ast.ImportFrom)]
            self.assertFalse(any(any(x in module for x in ('simulation','validation','adapters')) for module in modules))
            self.assertNotIn('diagnostic_state',text);self.assertNotIn('_plant',text)


class ClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.config=load_config('configs/balloon_mission.yaml')

    def run_case(self,name,expected,hold=None,profile='development'):
        cfg=load_config('configs/balloon_mission.yaml',profile,hold)
        result,rows=run_scenario(cfg,name,official_logic_test=profile=='official')
        self.assertEqual(result['result'],expected,result['failures'])
        self.assertTrue(result['landing_confirmed'])
        self.assertTrue(result['final_disarmed'])
        self.assertEqual(len(result['visited_ids']),len(set(result['visited_ids'])))
        return result,rows

    def test_single(self): self.assertEqual(len(self.run_case('single','COMPLETED')[0]['visits']),1)
    def test_three(self):self.assertEqual(len(self.run_case('three','COMPLETED')[0]['visits']),3)
    def test_same_color(self):self.assertEqual(len(self.run_case('same_color','COMPLETED')[0]['visits']),2)
    def test_no_targets(self):self.assertEqual(self.run_case('no_targets','FAILED')[0]['visits'],[])
    def test_approach_loss_and_recovery(self):self.assertTrue(self.run_case('approach_loss','COMPLETED')[0]['injected'])
    def test_hold_loss_requires_new_continuous_interval(self):
        result,rows=self.run_case('hold_loss','COMPLETED')
        self.assertGreaterEqual(result['visits'][0]['continuous_hold_s'],5.)
        self.assertTrue(any(e['category']=='hold_reset' for r in rows for e in r['events']))
    def test_telemetry_loss_fails(self):self.run_case('telemetry_loss','FAILED')
    def test_duplicate_physical_target_never_completes_two_visits(self):self.assertEqual(len(self.run_case('duplicate_visit','FAILED')[0]['visits']),1)
    def test_operator_cancel_is_not_success(self):self.run_case('cancel','ABORTED')
    def test_controller_failure(self):self.run_case('controller_failure','FAILED')
    def test_energy_insufficient(self):self.run_case('energy_low','FAILED')
    def test_ambiguous_identity(self):self.run_case('ambiguous_identity','FAILED')
    def test_retreat_requires_verified_corridor(self):self.run_case('retreat_unverified','FAILED')
    def test_non_target_color_is_not_visited(self):self.assertEqual([v['color'] for v in self.run_case('non_target_color','COMPLETED')[0]['visits']],['red'])
    def test_moving_target_under_controlled_assumptions(self):self.run_case('moving_target','COMPLETED')
    def test_three_continuous_60s_development_visits(self):
        result,_=self.run_case('three','COMPLETED',60.)
        self.assertEqual(len(result['visits']),3)
        self.assertTrue(all(v['continuous_hold_s']>=60. for v in result['visits']))
        self.assertGreaterEqual(sum(v['continuous_hold_s'] for v in result['visits']),180.)
        self.assertFalse(result['academic_q2_pass'])
    def test_official_duration_is_logic_fixture_only(self):
        result,_=self.run_case('single','COMPLETED',profile='official')
        self.assertGreaterEqual(result['visits'][0]['continuous_hold_s'],60.)
        self.assertTrue(result['official_logic_fixture']);self.assertFalse(result['geometry_certified'])


class PX4VisualExtensionTests(unittest.TestCase):
    def test_memory_transport_publication_heading_and_vertical_boundary(self):
        from p2_drone.validation.visual_px4_probe import probe
        result=probe()
        self.assertEqual(result['reference_count'],20)
        self.assertEqual(result['flight_command_count'],0)
        self.assertGreater(result['published_heading_rad'],.3)
        self.assertLess(result['ned_position_m'][2],-1.2)

    def test_heading_quality_and_passive_stage(self):
        from p2_drone.validation.visual_px4_probe import make_probe_backend
        from p2_drone.core.types import DataQuality
        backend,transport,clock,position,refresh=make_probe_backend()
        self.assertEqual(backend.read_telemetry().yaw.quality,DataQuality.VALID)
        position.heading_good_for_control=False;refresh()
        self.assertEqual(backend.read_telemetry().yaw.quality,DataQuality.INVALID)
        backend.visual_heading=1.;backend.stage='IDLE';backend.service()
        self.assertEqual(transport.sent,[])
        self.assertEqual(backend._yaw_setpoint(),position.heading)


class AdditionalSafetyTests(unittest.TestCase):
    def test_known_nonselected_balloon_stops_approach(self):
        result,rows=run_scenario(load_config('configs/balloon_mission.yaml'),'blocked_path')
        self.assertEqual(result['result'],'FAILED')
        self.assertIn('known_nonselected_balloon_margin',result['failures'])
        self.assertEqual(result['visits'],[])

    def test_global_timeout(self):
        cfg=load_config('configs/balloon_mission.yaml')
        cfg=replace(cfg,limits=replace(cfg.limits,global_timeout_s=.5))
        result,_=run_scenario(cfg,'single')
        self.assertEqual(result['result'],'FAILED');self.assertIn('global_timeout',result['failures'])

    def test_preflight_timeout(self):
        from p2_drone.core.types import Readiness
        plant=KinematicBackend(load_simulation_config('configs/simulation.yaml'));port=ObservedPort(plant)
        port.check_readiness=lambda:Readiness(False,('not ready',))
        cfg=load_config('configs/balloon_mission.yaml');cfg=replace(cfg,limits=replace(cfg.limits,preflight_timeout_s=.2))
        m=BalloonMission(cfg,port,plant.clock);m.start()
        for _ in range(5):m.tick(safety=SafetyContext(True,True,True,True,False,.9));plant.advance(.1)
        self.assertIn('preflight_timeout',m.failures)

    def test_observed_volume_violation(self):
        from p2_drone.core.types import Measurement,DataQuality
        plant=KinematicBackend(load_simulation_config('configs/simulation.yaml'));port=ObservedPort(plant)
        old=port.read_telemetry
        port.read_telemetry=lambda:replace(old(),position=Measurement(Position3D(5,0,0),DataQuality.VALID))
        m=BalloonMission(load_config('configs/balloon_mission.yaml'),port,plant.clock);m.start()
        m.tick(safety=SafetyContext(True,True,True,True,False,.9))
        self.assertIn('observed_volume_exceeded',m.failures)

    def test_sensor_and_communication_failures_abort(self):
        for kwargs,reason in [(dict(communication_ok=False),'communication_lost'),(dict(battery_fraction=float('nan')),'energy_insufficient_or_invalid')]:
            plant=KinematicBackend(load_simulation_config('configs/simulation.yaml'));port=ObservedPort(plant)
            m=BalloonMission(load_config('configs/balloon_mission.yaml'),port,plant.clock);m.start()
            m.tick(safety=replace(SafetyContext(True,True,True,True,False,.9),**kwargs))
            self.assertIn(reason,m.failures)


class IdentityUncertaintyTests(unittest.TestCase):
    def test_confirmed_target_cannot_silently_respawn_on_large_jump(self):
        tracker=Tracker(load_config('configs/balloon_mission.yaml').tracking)
        for t in (0.,.1,.2):tracker.update(packet(t),Timestamp(t,'t'))
        tracker.update(packet(.3,[obs(.3,(6,0,.242))]),Timestamp(.3,'t'))
        self.assertTrue(tracker.ambiguous);self.assertEqual(len(tracker.tracks),1)

    def test_overlapping_same_color_uncertainty_is_ambiguous(self):
        tracker=Tracker(load_config('configs/balloon_mission.yaml').tracking)
        tracker.update(packet(0.,[obs(0.,(3,-.25,.242),error=.3),obs(0.,(3,.25,.242),identity='b',error=.3)]),Timestamp(0.,'t'))
        tracker.update(packet(.1,[obs(.1,(3,-.25,.242),error=.3),obs(.1,(3,.25,.242),identity='b',error=.3)]),Timestamp(.1,'t'))
        self.assertTrue(tracker.ambiguous)


class CameraIntegrationTests(unittest.TestCase):
    def test_binary_roundoff_at_clock_mapping_endpoint(self):
        tracker=Tracker(load_config('configs/balloon_mission.yaml').tracking)
        p=packet(100.2)
        self.assertTrue(tracker.update(p,Timestamp(100.+.1+.1,'t')))
        poses=PoseBuffer();poses.push(replace(p.pose,timestamp=Timestamp(100.+.1+.1,'t')))
        self.assertIsNotNone(poses.at(Timestamp(100.2,'t')))


class WorkerIsolationTests(unittest.TestCase):
    def test_slow_vision_does_not_block_submission_or_heartbeat(self):
        import threading
        from p2_drone.balloon.integration import DetectorWorker
        from p2_drone.validation.visual_px4_probe import make_probe_backend
        entered=threading.Event();release=threading.Event();finished=threading.Event()
        class Detector:
            def process(self,rgb,cal,stamp,*args):
                if stamp==1:entered.set();release.wait(1)
                if stamp==3:finished.set()
                return stamp,{},None
        inbox=ObservationInbox();worker=DetectorWorker(Detector(),inbox);worker.start()
        try:
            worker.submit(None,None,1);self.assertTrue(entered.wait(1))
            worker.submit(None,None,2);worker.submit(None,None,3)
            from p2_drone.validation.visual_px4_probe import probe
            heartbeat_result=probe()
            self.assertEqual(heartbeat_result['heartbeat_count'],20)
            self.assertEqual(worker.processed,0)
            self.assertEqual(worker.dropped,1)
            release.set();self.assertTrue(finished.wait(1))
        finally:release.set();worker.close()
        self.assertIsNone(worker.error);self.assertEqual(worker.processed,2)
        self.assertEqual(inbox.take(),3)


class ExplicitPoseTests(unittest.TestCase):
    def test_missing_attitude_is_never_silently_zero(self):
        with self.assertRaises(ValueError):BodyPose(Timestamp(0,'t'),Position3D(0,0,0),0.,None,None)

    def test_camera_translation_is_injected_into_alignment(self):
        cfg=load_config('configs/balloon_mission.yaml')
        ctl=VisualController(replace(cfg.control,camera_translation_body_m=(.12,.2,.3)))
        pose=BodyPose(Timestamp(0,'t'),Position3D(0,0,1.2),0.,0.,0.)
        tr=Mock(position_local_m=pose.point_to_local((1.51,.2,.3)),last_seen_s=0.,observation=obs(clearance=.9))
        r=ctl.target(tr,pose,cfg.profile,.05,Timestamp(0,'t'),advance=False)
        self.assertAlmostEqual(r.heading.radians,0.);self.assertAlmostEqual(r.trajectory.velocity.z,0.)


class AsynchronousTelemetryGapTests(unittest.TestCase):
    _holding=ConfigurationAndTimerTests._holding
    def test_gap_without_a_new_camera_frame_still_resets_hold(self):
        m,plant,p=self._holding();s=SafetyContext(True,True,True,True,False,.9)
        m.tick(p(),safety=s);plant.advance(.1);m.tick(p(),safety=s)
        self.assertGreater(m.hover.duration_s,0.)
        plant.advance(.16)  # Above telemetry gap .15, below image gap .20.
        m.tick(None,safety=s)
        self.assertEqual(m.hover.duration_s,0.)
        self.assertTrue(any(e.code=='telemetry_sample_gap' for e in m.events))
