from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import csv
import unittest

from p2_drone.core.clock import ManualClock
from p2_drone.core.config import load_square_config
from p2_drone.core.interfaces import DroneBackend
from p2_drone.core.types import (
    CommandResult, CommandStatus, DataQuality, Measurement, Position3D,
    Timestamp, Velocity3D,
)
from p2_drone.mission import MissionConfig, MissionController, MissionPhase, MissionBackend
from p2_drone.mission.config import load_mission_config
from p2_drone.mission.monitor import ContinuousHover, TelemetryGuard, tolerance_check
from p2_drone.mission.runner import run_kinematic_mission, write_mission_csv
from p2_drone.simulation.backend import KinematicBackend
from p2_drone.simulation.config import load_simulation_config
from p2_drone.simulation.model import KinematicModel, KinematicState
from p2_drone.trajectory import Acceleration3D

ROOT = Path(__file__).resolve().parents[2]
DEV = load_square_config(ROOT / 'configs/square_dev.yaml')
OFFICIAL = load_square_config(ROOT / 'configs/square.yaml')
SIM = load_simulation_config(ROOT / 'configs/simulation.yaml')


class NoMotionBackend(KinematicBackend):
    def send_reference(self, reference):
        return CommandResult('reference', CommandStatus.ACCEPTED, 'Alvo inalcançável nesta injeção')


class NoTransitBackend(KinematicBackend):
    def send_reference(self, reference):
        if reference.segment_id.startswith('transit'):
            self._reference = self._hold(DEV.vertices[0])
            return CommandResult('reference', CommandStatus.ACCEPTED, 'Deslocamento bloqueado')
        return super().send_reference(reference)


class InvalidTelemetryBackend(KinematicBackend):
    def read_telemetry(self):
        observed = super().read_telemetry()
        if self.clock.now().seconds > 13:
            return replace(observed, position=Measurement(None, DataQuality.INVALID, 'sensor fault'))
        return observed


class NoLandingEvidenceBackend(KinematicBackend):
    def mission_status(self):
        return replace(super().mission_status(), precontact_vertical_velocity_mps=None)


class RepeatedTelemetryBackend(KinematicBackend):
    captured = None
    def read_telemetry(self):
        observed = super().read_telemetry()
        if self.clock.now().seconds > 13:
            if self.captured is None:
                self.captured = observed
            return self.captured
        return observed


class BackwardsTelemetryBackend(KinematicBackend):
    def read_telemetry(self):
        observed = super().read_telemetry()
        if self.clock.now().seconds > 13:
            stamp = Timestamp(self.clock.now().seconds - 1, self.clock.now().clock_id)
            return replace(observed, source_timestamp=stamp)
        return observed


class TemporaryLossBackend(KinematicBackend):
    def read_telemetry(self):
        observed = super().read_telemetry()
        if 14 < self.clock.now().seconds < 14.4:
            return replace(observed, position=Measurement())
        return observed


class MissionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dev = run_kinematic_mission(DEV, SIM)
        cls.official = run_kinematic_mission(OFFICIAL, SIM)

    def test_development_and_official_complete_with_observed_hovers(self):
        for run, dwell in ((self.dev, 5), (self.official, 60)):
            with self.subTest(profile=run.profile_id):
                self.assertEqual(run.result, 'COMPLETED', run.failures)
                self.assertEqual(run.visited, ('A', 'B', 'C', 'D'))
                self.assertEqual(tuple(dict(run.hovers)), ('A', 'B', 'C', 'D'))
                self.assertTrue(all(duration >= dwell for _, duration in run.hovers))
                self.assertTrue(run.return_confirmed)
                self.assertTrue(run.landing_confirmed)
                self.assertLessEqual(abs(run.precontact_vertical_velocity_mps), .15)
                self.assertLess(run.duration_s, 400)
                self.assertFalse(run.failures)
                # Every credited hover was based on fresh, valid observations.
                for sample in run.samples:
                    if sample.state == 'HOVER' and sample.hover_duration_s > 0:
                        self.assertTrue(sample.observation.valid)
                        self.assertTrue(sample.conditions.within)

    def test_exact_state_sequence_and_no_second_hover_at_return(self):
        phases = [event.state for event in self.dev.events if event.category == 'transition']
        self.assertEqual(phases, ['PREFLIGHT', 'TAKEOFF', 'HOVER', 'TRANSIT', 'HOVER',
            'TRANSIT', 'HOVER', 'TRANSIT', 'HOVER', 'RETURN', 'LANDING', 'COMPLETED'])
        hovers = [event.vertex for event in self.dev.events if event.category == 'hover_complete']
        self.assertEqual(hovers, ['A', 'B', 'C', 'D'])

    def test_determinism_with_seed_and_same_configuration(self):
        other = run_kinematic_mission(DEV, SIM)
        self.assertEqual(other.samples, self.dev.samples)
        self.assertEqual(other.events, self.dev.events)
        self.assertEqual(other.truth_samples, self.dev.truth_samples)

    def test_seeded_measurement_noise_and_external_disturbance_are_reproducible(self):
        config = replace(SIM, perturbations=replace(SIM.perturbations, enabled=True,
            external_acceleration_mps2=Acceleration3D(.001, 0, 0),
            position_noise_std_m=.002, velocity_noise_std_mps=.001))
        first = run_kinematic_mission(DEV, config)
        second = run_kinematic_mission(DEV, config)
        self.assertEqual(first.result, 'COMPLETED', first.failures)
        self.assertEqual(first.samples, second.samples)
        self.assertEqual(first.events, second.events)
        self.assertTrue(any(sample.observed.position.value != truth.position
                            for sample, truth in zip(first.samples, first.truth_samples)))

    def test_segment_time_is_relative_and_endpoint_held_until_arrival(self):
        run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), transit_timeout_s=14),
                                    backend=NoTransitBackend(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertIn('transit_timeout', run.failures)
        transits = [sample for sample in run.samples if sample.state == 'TRANSIT']
        self.assertGreater(len(transits), 120)
        self.assertEqual(transits[0].reference.position, DEV.vertices[0])
        self.assertEqual(transits[-1].reference.position, DEV.vertices[1])
        self.assertEqual(run.visited, ('A',))

    def test_takeoff_timeout_cannot_be_satisfied_by_nominal_time(self):
        run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), takeoff_timeout_s=13),
                                    backend=NoMotionBackend(SIM))
        self.assertNotEqual(run.result, 'COMPLETED')
        self.assertEqual(run.visited, ())
        self.assertIn('takeoff_timeout', run.failures)
        self.assertIsNone(run.maximum_hover_horizontal_error_m)
        self.assertIsNone(run.maximum_hover_vertical_error_m)

    def test_observed_telemetry_only_even_when_truth_reaches_target(self):
        class SpoofedPosition(KinematicBackend):
            def read_telemetry(self):
                return replace(super().read_telemetry(),
                    position=Measurement(Position3D(0, 0, 0), DataQuality.VALID))
        backend = SpoofedPosition(SIM)
        run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), takeoff_timeout_s=13), backend=backend)
        self.assertIn('takeoff_timeout', run.failures)
        self.assertTrue(any(state.position.z > 1.7 for state in run.truth_samples))
        self.assertFalse(any(sample.state == 'HOVER' for sample in run.samples))

    def test_operator_abort_requires_confirmation_and_does_not_complete(self):
        run = run_kinematic_mission(DEV, SIM, cancel_after_s=14)
        self.assertEqual(run.result, 'ABORTED')
        self.assertFalse(run.landing_confirmed)
        self.assertEqual(run.hovers, ())
        self.assertTrue(any(event.code == 'safe_interrupt_confirmed' for event in run.events))

    def test_missing_abort_ack_times_out_without_false_confirmation(self):
        class NoAck(KinematicBackend):
            def mission_status(self):
                return replace(super().mission_status(), safe_interrupt_confirmed=None)
        run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), abort_timeout_s=1),
                                    backend=NoAck(SIM), cancel_after_s=14)
        self.assertEqual(run.result, 'FAILED')
        self.assertTrue(any(e.code == 'abort_confirmation_timeout' for e in run.events))
        self.assertFalse(run.landing_confirmed)

    def test_invalid_telemetry_is_terminal_after_recovery_timeout(self):
        run = run_kinematic_mission(DEV, SIM, backend=InvalidTelemetryBackend(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertIn('telemetry_timeout', run.failures)
        self.assertTrue(any(e.code == 'telemetry_invalid_or_unavailable' for e in run.events))

    def test_temporary_telemetry_loss_resets_hover_then_recovers(self):
        run = run_kinematic_mission(DEV, SIM, backend=TemporaryLossBackend(SIM))
        self.assertEqual(run.result, 'COMPLETED', run.failures)
        self.assertGreater(run.hover_resets, 0)
        self.assertGreater(run.duration_s, self.dev.duration_s)

    def test_repeated_telemetry_does_not_accumulate_hover(self):
        run = run_kinematic_mission(DEV, SIM, backend=RepeatedTelemetryBackend(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertEqual(run.hovers, ())
        self.assertTrue(any(e.code == 'timestamp_repeated' for e in run.events))

    def test_backwards_timestamp_aborts_immediately(self):
        run = run_kinematic_mission(DEV, SIM, backend=BackwardsTelemetryBackend(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertIn('timestamp_backwards', run.failures)

    def test_landing_without_precontact_evidence_is_inconclusive(self):
        run = run_kinematic_mission(DEV, SIM, backend=NoLandingEvidenceBackend(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertFalse(run.landing_confirmed)
        self.assertIsNone(run.precontact_vertical_velocity_mps)
        self.assertIn('landing_timeout_inconclusive', run.failures)

    def test_precontact_velocity_is_not_artificial_ground_zero(self):
        state = KinematicState(0, Position3D(0, 0, .01), Velocity3D(0, 0, -.2), Acceleration3D(0, 0, 0))
        step = KinematicModel.integrate(state, Acceleration3D(0, 0, 0), Acceleration3D(0, 0, 0), .1, SIM)
        self.assertEqual(step.state.velocity.z, 0)
        self.assertEqual(step.precontact_vertical_velocity_mps, -.2)
        self.assertGreater(abs(step.precontact_vertical_velocity_mps), DEV.verification.touchdown_max_vertical_speed_mps)

    def test_fast_contact_must_not_be_accepted_as_soft_landing(self):
        class HardContact(KinematicBackend):
            def mission_status(self):
                status = super().mission_status()
                return replace(status, precontact_vertical_velocity_mps=-.2) if status.contact else status
        run = run_kinematic_mission(DEV, SIM, backend=HardContact(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertIn('touchdown_vertical_speed_exceeded', run.failures)
        self.assertFalse(run.landing_confirmed)

    def test_persistent_backend_step_failure_has_bounded_abort(self):
        class BrokenPlant(KinematicBackend):
            def advance(self, seconds):
                raise RuntimeError('plant failed')
        run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), abort_timeout_s=1),
                                    backend=BrokenPlant(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertLess(run.duration_s, 2)

    def test_terminal_state_never_emits_more_commands(self):
        backend = KinematicBackend(SIM)
        controller = MissionController(DEV, MissionConfig(), backend, backend.clock)
        controller.start()
        controller.cancel()
        controller.tick()
        self.assertEqual(controller.phase, MissionPhase.ABORTED)
        events = tuple(controller.events)
        self.assertIsNone(controller.tick())
        self.assertEqual(tuple(controller.events), events)

    def test_preflight_rejects_missing_capabilities_and_unknown_reference(self):
        from p2_drone.adapters.mock import MockBackend
        from p2_drone.core.types import BackendCapabilities
        class NoCaps(KinematicBackend):
            def capabilities(self):
                return BackendCapabilities()
        class NoFrame(KinematicBackend):
            def mission_status(self):
                return replace(super().mission_status(), reference_frame=None)
        for backend in (NoCaps(SIM), NoFrame(SIM)):
            with self.subTest(backend=type(backend).__name__):
                run = run_kinematic_mission(DEV, SIM, backend=backend)
                self.assertEqual(run.result, 'FAILED')
                self.assertEqual(run.visited, ())
        self.assertIsInstance(KinematicBackend(SIM), DroneBackend)
        self.assertIsInstance(KinematicBackend(SIM), MissionBackend)
        self.assertFalse(isinstance(MockBackend(), MissionBackend))

    def test_hover_and_global_timeout(self):
        for config, reason in ((replace(MissionConfig(), hover_timeout_s=1), 'hover_timeout'),
                               (replace(MissionConfig(), global_timeout_s=1), 'global_timeout')):
            run = run_kinematic_mission(DEV, SIM, config)
            self.assertEqual(run.result, 'FAILED')
            self.assertIn(reason, run.failures)

    def test_preflight_readiness_timeout_is_bounded(self):
        from p2_drone.core.types import Readiness
        class NotReady(KinematicBackend):
            def check_readiness(self):
                return Readiness(False, ('not ready',))
        run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), preflight_timeout_s=1),
                                    backend=NotReady(SIM))
        self.assertEqual(run.result, 'FAILED')
        self.assertIn('preflight_timeout', run.failures)

    def test_backend_failure_and_command_rejection_are_explicit(self):
        class RejectTakeoff(KinematicBackend):
            def request_takeoff(self, altitude_m):
                return CommandResult('takeoff', CommandStatus.REJECTED, 'fault injection')
        class BrokenRead(KinematicBackend):
            def read_telemetry(self):
                if self.clock.now().seconds > 1:
                    raise RuntimeError('read failed')
                return super().read_telemetry()
        for backend in (RejectTakeoff(SIM), BrokenRead(SIM)):
            run = run_kinematic_mission(DEV, SIM, replace(MissionConfig(), abort_timeout_s=1), backend=backend)
            self.assertEqual(run.result, 'FAILED')
            self.assertTrue(run.failures)

    def test_csv_exports_observation_events_and_truth_separately(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'mission.csv'
            write_mission_csv(path, self.dev)
            with path.open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), len(self.dev.samples))
            self.assertEqual(rows[-1]['result'], 'COMPLETED')
            self.assertEqual(rows[-1]['profile_type'], 'development')
            self.assertIn('observed_x_m', rows[0])
            self.assertNotIn('true_x_m', rows[0])
            self.assertTrue(Path(str(path) + '.truth.csv').is_file())
            self.assertTrue(Path(str(path) + '.events.csv').is_file())

    def test_mission_configuration_validation(self):
        self.assertEqual(load_mission_config(ROOT / 'configs/mission.yaml'), MissionConfig())
        for kwargs in ({'monitoring_frequency_hz': 0}, {'global_timeout_s': float('nan')},
                       {'telemetry_failure_timeout_s': .1}):
            with self.assertRaises(ValueError):
                MissionConfig(**kwargs)
        with self.assertRaises(ValueError):
            MissionController(DEV, replace(MissionConfig(), monitoring_frequency_hz=1),
                              KinematicBackend(SIM), ManualClock())


class HoverMonitorTests(unittest.TestCase):
    def setUp(self):
        self.backend = KinematicBackend(SIM)
        self.backend.connect()
        self.template = self.backend.read_telemetry()
        self.guard = TelemetryGuard(.25, .25)
        self.hover = ContinuousHover()

    def observe(self, time, *, position=None, velocity=None, source_time=None, invalid=False):
        stamp = Timestamp(time if source_time is None else source_time, 'test')
        observation = replace(self.template, received_at=Timestamp(time, 'test'), source_timestamp=stamp,
            position=Measurement(position or DEV.vertices[0], DataQuality.VALID),
            velocity=Measurement(velocity or Velocity3D(0, 0, 0), DataQuality.VALID))
        if invalid:
            observation = replace(observation, position=Measurement())
        check = self.guard.check(observation, Timestamp(time, 'test'))
        conditions = tolerance_check(observation, DEV.vertices[0], DEV.verification) if check.valid else None
        self.hover.update(check, conditions)
        return check

    def test_position_and_velocity_violations_restart_continuous_interval(self):
        for kwargs in ({'position': Position3D(.101, 0, 1.8)},
                       {'position': Position3D(.08, .08, 1.8)},
                       {'position': Position3D(0, 0, 1.881)},
                       {'velocity': Velocity3D(.08, .08, 0)}):
            self.setUp()
            self.observe(0)
            self.observe(.1)
            self.assertAlmostEqual(self.hover.duration_s, .1)
            self.observe(.2, **kwargs)
            self.assertEqual(self.hover.duration_s, 0)
            self.assertEqual(self.hover.resets, 1)
            self.observe(.3)
            self.assertEqual(self.hover.duration_s, 0)

    def test_gap_invalid_and_repeated_samples_restart_without_counting_unknown_time(self):
        self.observe(0)
        self.observe(.1)
        self.observe(.5)  # Gap > .25 starts a new interval at .5.
        self.assertEqual(self.hover.duration_s, 0)
        self.assertEqual(self.hover.resets, 1)
        self.observe(.6, invalid=True)
        self.assertEqual(self.hover.duration_s, 0)
        self.observe(.7)
        self.observe(.8, source_time=.7)
        self.assertEqual(self.hover.duration_s, 0)

    def test_delayed_future_and_missing_timestamps_are_not_fresh_evidence(self):
        delayed = self.observe(1, source_time=.5)
        self.assertFalse(delayed.valid)
        self.assertEqual(delayed.reason, 'telemetry_stale')
        future = self.observe(2, source_time=3)
        self.assertTrue(future.fatal)
        no_stamp = replace(self.template, source_timestamp=None)
        self.assertFalse(self.guard.check(no_stamp, Timestamp(4, 'test')).valid)
