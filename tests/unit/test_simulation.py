from dataclasses import replace
from math import hypot
from pathlib import Path
import unittest

from p2_drone.core.config import ConfigError, load_square_config
from p2_drone.core.types import (
    ConnectionState, DataQuality, FlightState, Measurement, Position3D,
    Telemetry, Timestamp, Velocity3D,
)
from p2_drone.simulation import (
    GroundContact, KinematicModel, KinematicState, SimulationConfigError,
    load_simulation_config, parse_simulation_config, run_simulation,
)
from p2_drone.trajectory import Acceleration3D, generate_square_trajectory


ROOT = Path(__file__).resolve().parents[2]


def telemetry(position=Position3D(0, 0, 0), velocity=Velocity3D(0, 0, 0)):
    timestamp = Timestamp(0, "test")
    return Telemetry(
        received_at=timestamp, source_timestamp=timestamp,
        position=Measurement(position, DataQuality.VALID),
        velocity=Measurement(velocity, DataQuality.VALID),
        connection=ConnectionState.CONNECTED, flight_state=FlightState.UNKNOWN,
    )


class SimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim_config = load_simulation_config(ROOT / "configs/simulation.yaml")
        cls.dev_config = load_square_config(ROOT / "configs/square_dev.yaml")
        cls.official_config = load_square_config(ROOT / "configs/square.yaml")

    def test_profiles_preserve_official_requirements_and_only_change_dwell_metadata(self):
        dev, official = self.dev_config, self.official_config
        self.assertEqual((dev.profile_type, dev.dwell_s), ("development", 5.0))
        self.assertEqual((official.profile_type, official.dwell_s), ("official", 60.0))
        self.assertEqual(dev.vertices, official.vertices)
        self.assertEqual(dev.route, official.route)
        self.assertEqual(dev.planning, official.planning)
        self.assertEqual(dev.verification, official.verification)
    def test_profile_validation_rejects_noncompliant_hover_durations(self):
        import yaml
        data = yaml.safe_load((ROOT / "configs/square.yaml").read_text())
        data["dwell_s"] = 59.0
        with self.assertRaises(ConfigError):
            from p2_drone.core.config import parse_square_config
            parse_square_config(data)
        data = yaml.safe_load((ROOT / "configs/square_dev.yaml").read_text())
        data["dwell_s"] = 60.0
        with self.assertRaises(ConfigError):
            from p2_drone.core.config import parse_square_config
            parse_square_config(data)

    def test_simulation_config_rejects_missing_nonfinite_and_incoherent_values(self):
        raw = {
            "schema_version": 1, "time_step_s": .02, "record_frequency_hz": 10,
            "position_gain_per_s": 2, "max_horizontal_speed_mps": .5,
            "max_vertical_speed_mps": .3, "max_acceleration_mps2": .5,
            "initial_position_m": [0, 0, 0], "initial_velocity_mps": [0, 0, 0],
            "perturbations": {"enabled": False, "external_acceleration_mps2": [0, 0, 0],
                              "position_noise_std_m": 0, "velocity_noise_std_mps": 0, "seed": 42},
        }
        for change in (lambda v: v.pop("record_frequency_hz"),
                       lambda v: v.update(time_step_s=float("inf")),
                       lambda v: v.update(initial_position_m=[0, 0, -1])):
            candidate = {**raw, "perturbations": dict(raw["perturbations"])}
            change(candidate)
            with self.subTest(candidate=candidate), self.assertRaises(SimulationConfigError):
                parse_simulation_config(candidate)

    def test_conditions_initial_state_is_used(self):
        shifted = replace(self.sim_config, initial_position_m=Position3D(.2, -.1, .4))
        plan = generate_square_trajectory(self.dev_config)
        run = run_simulation(plan, shifted, profile_id="dev", profile_type="development")
        self.assertEqual(run.samples[0].true_state.position, Position3D(.2, -.1, .4))
        self.assertEqual(run.samples[0].observed.position.value, Position3D(.2, -.1, .4))

    def test_discrete_euler_trapezoid_integration_and_acceleration_saturation(self):
        state = KinematicState(0, Position3D(0, 0, 1), Velocity3D(0, 0, 0), Acceleration3D(0, 0, 0))
        result = KinematicModel.integrate(
            state, Acceleration3D(4, 0, 0), Acceleration3D(0, 0, 0), .1, self.sim_config,
        )
        self.assertAlmostEqual(hypot(result.applied_acceleration.x, result.applied_acceleration.y,
                                    result.applied_acceleration.z), .5, places=12)
        self.assertAlmostEqual(result.state.velocity.x, .05)
        self.assertAlmostEqual(result.state.position.x, .0025)
        self.assertLessEqual(result.state.velocity.x, self.sim_config.max_horizontal_speed_mps)

    def test_separate_velocity_limits_and_acceleration_command(self):
        plan = generate_square_trajectory(self.dev_config)
        ref = plan.reference_at(0)
        # A large reference error requests a capped velocity; finite acceleration cap applies.
        from p2_drone.trajectory import TrajectorySample, SegmentKind
        from p2_drone.core.types import Velocity3D
        target = replace(ref, position=Position3D(100, 100, 100),
                         velocity=Velocity3D(0, 0, 0))
        accel = KinematicModel.command_acceleration(telemetry(), target, .02, self.sim_config)
        self.assertAlmostEqual(hypot(accel.x, accel.y, accel.z), .5, places=12)
        self.assertTrue(all(abs(component) <= .5 for component in (accel.x, accel.y)))

    def test_controller_uses_only_observed_telemetry(self):
        plan = generate_square_trajectory(self.dev_config)
        ref = plan.reference_at(1)
        observed = telemetry(Position3D(.1, .2, 1), Velocity3D(.1, 0, 0))
        command1 = KinematicModel.command_acceleration(observed, ref, .02, self.sim_config)
        # Ground truth is not an input to the controller API; same observation gives same command.
        command2 = KinematicModel.command_acceleration(observed, ref, .02, self.sim_config)
        self.assertEqual(command1, command2)

    def test_ground_plane_contact_is_clamped_and_reported_separately(self):
        state = KinematicState(.2, Position3D(0, 0, .01), Velocity3D(0, 0, -.2),
                               Acceleration3D(0, 0, 0))
        result = KinematicModel.integrate(state, Acceleration3D(0, 0, 0),
                                          Acceleration3D(0, 0, 0), .1, self.sim_config)
        self.assertEqual(result.state.position.z, 0)
        self.assertEqual(result.state.velocity.z, 0)
        self.assertEqual(result.ground_contact, GroundContact.IMPACT)

    def test_complete_profiles_are_monotonic_deterministic_and_metrics_use_ground_truth(self):
        for config, expected_duration, expected_count in (
            (self.dev_config, 110, 1101), (self.official_config, 330, 3301),
        ):
            with self.subTest(profile=config.profile):
                plan = generate_square_trajectory(config)
                first = run_simulation(plan, self.sim_config, profile_id=config.profile,
                                       profile_type=config.profile_type)
                second = run_simulation(plan, self.sim_config, profile_id=config.profile,
                                        profile_type=config.profile_type)
                times = [sample.simulation_time_s for sample in first.samples]
                self.assertEqual(len(times), expected_count)
                self.assertEqual(times[0], 0)
                self.assertEqual(times[-1], expected_duration)
                self.assertTrue(all(b > a for a, b in zip(times, times[1:])))
                self.assertEqual(first.samples, second.samples)
                self.assertEqual(first.metrics, second.metrics)
                self.assertEqual(first.metrics.source, "ground_truth")
                self.assertLessEqual(first.metrics.maximum_horizontal_speed_mps,
                                     self.sim_config.max_horizontal_speed_mps + 1e-12)
                self.assertLessEqual(first.metrics.maximum_vertical_speed_mps,
                                     self.sim_config.max_vertical_speed_mps + 1e-12)
                self.assertLessEqual(first.metrics.maximum_acceleration_mps2,
                                     self.sim_config.max_acceleration_mps2 + 1e-12)
                self.assertTrue(all(s.true_state.position.z >= 0 for s in first.samples))

    def test_perturbations_are_seeded_and_observation_is_separate_from_truth(self):
        perturbations = replace(self.sim_config.perturbations, enabled=True,
                                external_acceleration_mps2=Acceleration3D(.01, 0, 0),
                                position_noise_std_m=.02, velocity_noise_std_mps=.01, seed=7)
        config = replace(self.sim_config, perturbations=perturbations)
        plan = generate_square_trajectory(self.dev_config)
        first = run_simulation(plan, config, profile_id="dev", profile_type="development")
        second = run_simulation(plan, config, profile_id="dev", profile_type="development")
        self.assertEqual(first.samples, second.samples)
        self.assertTrue(any(frame.observed.position.value != frame.true_state.position
                            for frame in first.samples))
        self.assertTrue(any(frame.true_state.acceleration.x != 0 for frame in first.samples))
        self.assertNotEqual(first.samples[1].observed.position.value,
                            run_simulation(plan, replace(config, perturbations=replace(
                                perturbations, seed=8)), profile_id="dev",
                                profile_type="development").samples[1].observed.position.value)

    def test_rmse_definition_is_root_mean_of_squared_euclidean_errors(self):
        run = run_simulation(generate_square_trajectory(self.dev_config), self.sim_config,
                             profile_id="dev", profile_type="development")
        errors = [frame.position_error_m for frame in run.samples]
        expected = (sum(error * error for error in errors) / len(errors)) ** .5
        self.assertAlmostEqual(run.metrics.position_rmse_m, expected, places=14)


if __name__ == "__main__":
    unittest.main()
