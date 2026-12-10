from pathlib import Path
import tempfile
import unittest

from p2_drone.core.config import load_square_config
from p2_drone.simulation import load_simulation_config, run_simulation
from p2_drone.trajectory import generate_square_trajectory
from p2_drone.visualization import (
    PLAYBACK_SPEEDS,
    PlaybackController,
    PlaybackData,
    PlaybackSample,
    VisualizationError,
    data_from_run,
    load_csv,
    save_figure,
)


def sample(time_s, x, *, segment="move_AB", observed=True):
    return PlaybackSample(
        timestamp_s=time_s,
        segment_id=segment,
        reference_position_m=(x, 0.0, 1.8),
        true_position_m=(x - .1, .05, 1.7),
        observed_position_m=(x - .12, .04, 1.71) if observed else (None, None, None),
        reference_velocity_mps=(.1, 0.0, 0.0),
        true_velocity_mps=(.09, 0.0, 0.01),
        horizontal_error_m=.1118,
        vertical_error_m=.1,
        position_error_m=.15,
    )


def data(profile_id="P1-dev-01", profile_type="development"):
    return PlaybackData(profile_id, profile_type,
                        (sample(0.0, 0.0, segment="hover_A"), sample(.5, .25), sample(1.5, .75)))


class PlaybackTests(unittest.TestCase):
    def test_simulation_result_is_interpreted_without_mutating_source(self):
        root = Path(__file__).resolve().parents[2]
        profile = load_square_config(root / "configs/square_dev.yaml")
        run = run_simulation(
            generate_square_trajectory(profile), load_simulation_config(root / "configs/simulation.yaml"),
            profile_id=profile.profile, profile_type=profile.profile_type,
        )
        source_sample = run.samples[4]
        snapshot = (source_sample.simulation_time_s, source_sample.true_state.position,
                    source_sample.observed.position.value)
        data_view = data_from_run(run)
        self.assertEqual(data_view.profile_id, profile.profile)
        self.assertEqual(data_view.profile_type, "development")
        self.assertEqual(len(data_view.samples), len(run.samples))
        self.assertEqual(data_view.samples[4].timestamp_s, run.samples[4].simulation_time_s)
        self.assertEqual(data_view.samples[4].true_position_m,
                         tuple(getattr(source_sample.true_state.position, axis) for axis in "xyz"))
        self.assertTrue(any("RMSE" in line for line in data_view.summary_metrics))
        self.assertEqual(snapshot, (source_sample.simulation_time_s, source_sample.true_state.position,
                                    source_sample.observed.position.value))

    def test_play_pause_reset_seek_speed_and_end_bounds(self):
        original = data()
        playback = PlaybackController(original)
        self.assertEqual(playback.speed, 5.0)
        playback.play()
        self.assertTrue(playback.playing)
        self.assertAlmostEqual(playback.advance(.1), .5)
        playback.pause()
        self.assertEqual(playback.advance(.5), .5)
        playback.set_speed(10)
        playback.play()
        self.assertEqual(playback.advance(.2), 1.5)
        self.assertFalse(playback.playing)
        playback.play()  # Ended playback stays stopped until reset/seek.
        self.assertFalse(playback.playing)
        playback.reset()
        self.assertEqual(playback.time_s, 0)
        self.assertFalse(playback.playing)
        playback.seek(.25)
        self.assertEqual(playback.sample_at().timestamp_s, .25)
        self.assertAlmostEqual(playback.sample_at().true_position_m[0], .025)
        self.assertEqual(original.samples[0].timestamp_s, 0)
        self.assertEqual(original.samples[1].reference_position_m[0], .25)
        with self.assertRaises(VisualizationError):
            playback.seek(-.1)
        with self.assertRaises(VisualizationError):
            playback.seek(1.5001)
        with self.assertRaises(VisualizationError):
            playback.set_speed(3)
        with self.assertRaises(VisualizationError):
            playback.advance(-1)
        self.assertEqual(PLAYBACK_SPEEDS, (.5, 1, 2, 5, 10, 20))

    def test_csv_replay_preserves_timestamps_and_profile_and_marks_missing_data(self):
        content = (
            "profile_id,profile_type,timestamp_s,segment_id,reference_x_m,reference_y_m,reference_z_m,true_x_m,true_y_m,true_z_m,observed_x_m,observed_y_m,observed_z_m,horizontal_error_m,vertical_error_m,position_error_m\n"
            "P1-dev-01,development,0,hover_A,0,0,1.8,0,0,1.8,,,,0,0,0\n"
            "P1-dev-01,development,0.25,move_AB,0.01,0,1.8,0.01,0,1.8,0.02,0,1.8,0,0,0\n"
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run.csv"
            path.write_text(content, encoding="utf-8")
            loaded = load_csv(path)
        self.assertEqual(loaded.profile_id, "P1-dev-01")
        self.assertEqual(loaded.profile_type, "development")
        self.assertEqual(loaded.timestamps, (0.0, .25))
        self.assertEqual(loaded.duration_s, .25)
        self.assertEqual(loaded.samples[0].observed_position_m, (None, None, None))
        self.assertEqual(loaded.samples[0].true_position_m, (0, 0, 1.8))
        self.assertEqual(loaded.summary_metrics, ())

    def test_csv_accepts_nominal_sim01a_and_missing_fields_are_unavailable(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "plan.csv"
            path.write_text("timestamp_s,segment_id,x_m,y_m,z_m\n0,takeoff,0,0,0\n1,hover_A,0,0,1.8\n")
            loaded = load_csv(path)
        self.assertEqual(loaded.profile_id, "indisponível")
        self.assertEqual(loaded.profile_type, "indisponível")
        self.assertEqual(loaded.samples[1].reference_position_m, (0, 0, 1.8))
        self.assertEqual(loaded.samples[1].true_position_m, (None, None, None))
        self.assertEqual(loaded.samples[1].true_velocity_mps, (None, None, None))

    def test_csv_rejects_missing_time_duplicate_time_and_invalid_numeric_values(self):
        examples = (
            "x_m,y_m,z_m\n0,0,0\n",
            "timestamp_s\n0\n0\n",
            "timestamp_s,true_x_m\n0,nan\n",
            "timestamp_s,true_x_m\nnope,0\n",
        )
        for content in examples:
            with self.subTest(content=content), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "bad.csv"
                path.write_text(content, encoding="utf-8")
                with self.assertRaises(VisualizationError):
                    load_csv(path)

    def test_headless_png_export_has_no_window_and_preserves_data(self):
        try:
            import matplotlib  # noqa: F401
        except Exception as exc:
            self.skipTest(f"Matplotlib opcional indisponível: {exc}")
        original = data()
        before = tuple((item.timestamp_s, item.reference_position_m, item.true_position_m)
                       for item in original.samples)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.png"
            save_figure(original, str(path))
            self.assertTrue(path.is_file())
            self.assertGreater(path.stat().st_size, 1000)
            self.assertEqual(path.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
        after = tuple((item.timestamp_s, item.reference_position_m, item.true_position_m)
                      for item in original.samples)
        self.assertEqual(before, after)


if __name__ == "__main__":
    unittest.main()
