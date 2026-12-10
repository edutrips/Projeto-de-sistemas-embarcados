from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
ENTRYPOINT = Path(sys.executable).parent / 'p2-drone'


class CliTests(unittest.TestCase):
    def run_cli(self, *args):
        # Sem PATH do host, PYTHONPATH, variáveis ROS, DISPLAY ou acesso ao cwd do projeto.
        with tempfile.TemporaryDirectory() as cwd:
            return subprocess.run([str(ENTRYPOINT), *args], cwd=cwd,
                                  env={'PATH': str(ENTRYPOINT.parent), 'LANG': 'C.UTF-8'},
                                  capture_output=True, text=True, timeout=10)

    def test_help(self):
        result = self.run_cli('--help')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('diagnose', result.stdout)
        self.assertIn('monitor, replay, run', result.stdout)
        self.assertIn('visualize', result.stdout)

    def test_diagnose(self):
        result = self.run_cli('diagnose')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('MockBackend', result.stdout)
        self.assertIn('Posição: unavailable', result.stdout)
        self.assertIn('Comandos físicos: nenhum', result.stdout)

    def test_validate_config(self):
        result = self.run_cli('validate-config', '--config', str(ROOT / 'configs/square.yaml'))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('Configuração válida', result.stdout)
        self.assertIn('sem aprovação docente comprovada', result.stdout)

    def test_invalid_config_has_useful_error(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.yaml'
            path.write_text('altitude_m: .nan')
            result = self.run_cli('validate-config', '--config', str(path))
        self.assertEqual(result.returncode, 2)
        self.assertIn('Configuração inválida', result.stderr)
        self.assertNotIn('Traceback', result.stderr)

    def test_missing_file(self):
        result = self.run_cli('validate-config', '--config', '/nonexistent/core01.yaml')
        self.assertEqual(result.returncode, 2)
        self.assertNotIn('Traceback', result.stderr)

    def test_required_arguments(self):
        for args in ((), ('validate-config',)):
            with self.subTest(args=args):
                self.assertEqual(self.run_cli(*args).returncode, 2)

    def test_future_commands_remain_unimplemented(self):
        for command in ('monitor', 'replay', 'run'):
            with self.subTest(command=command):
                self.assertEqual(self.run_cli(command).returncode, 2)

    def test_simulate_profiles_and_export(self):
        import csv
        for profile, duration, count in (("square_dev", "110", 1101), ("square", "330", 3301)):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / "simulation.csv"
                result = self.run_cli(
                    "simulate", "--config", str(ROOT / f"configs/{profile}.yaml"),
                    "--sim-config", str(ROOT / "configs/simulation.yaml"),
                    "--output", str(output),
                )
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(f"Duração simulada: {duration}.000000 s", result.stdout)
                self.assertIn(f"Amostras: {count}", result.stdout)
                self.assertIn("Métricas de posição: ground_truth", result.stdout)
                with output.open(encoding="utf-8", newline="") as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual(len(rows), count)
                self.assertEqual(rows[0]["timestamp_s"], "0")
                self.assertEqual(float(rows[-1]["timestamp_s"]), float(duration))
                self.assertEqual(rows[0]["profile_type"], "development" if profile.endswith("dev") else "official")
                self.assertIn("observed_x_m", rows[0])
                self.assertIn("true_ax_mps2", rows[0])

    def test_simulate_invalid_simulation_config(self):
        with tempfile.TemporaryDirectory() as directory:
            bad = Path(directory) / "bad.yaml"
            bad.write_text("bad: true\n", encoding="utf-8")
            result = self.run_cli("simulate", "--config", str(ROOT / "configs/square_dev.yaml"),
                                  "--sim-config", str(bad))
        self.assertEqual(result.returncode, 2)
        self.assertIn("Falha na simulação", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_visualize_csv_static_export_and_profile_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            input_path = Path(directory) / "run.csv"
            output_path = Path(directory) / "figure.png"
            input_path.write_text(
                "profile_id,profile_type,timestamp_s,segment_id,reference_x_m,reference_y_m,reference_z_m,true_x_m,true_y_m,true_z_m\n"
                "P1-dev-01,development,0,hover_A,0,0,1.8,0,0,1.8\n"
                "P1-dev-01,development,1,move_AB,1,0,1.8,.9,0,1.8\n",
                encoding="utf-8",
            )
            result = self.run_cli("visualize", "--input", str(input_path), "--speed", "10",
                                  "--save-figure", str(output_path))
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("P1-dev-01 (development)", result.stdout)
            self.assertEqual(output_path.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")

    def test_mission_profiles_export_and_exit_codes(self):
        import json
        for profile, dwell in (('square_dev', 5), ('square', 60)):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / 'logs' / 'mission.csv'
                result = self.run_cli('mission', '--backend', 'mock',
                    '--config', str(ROOT / f'configs/{profile}.yaml'),
                    '--sim-config', str(ROOT / 'configs/simulation.yaml'),
                    '--mission-config', str(ROOT / 'configs/mission.yaml'), '--output', str(output))
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn('Resultado da missão: COMPLETED', result.stdout)
                summary = json.loads(Path(str(output) + '.summary.json').read_text())
                self.assertTrue(all(duration >= dwell for _, duration in summary['hovers']))
                self.assertTrue(summary['landing_confirmed'])
                self.assertTrue(Path(str(output) + '.truth.csv').is_file())
                self.assertTrue(Path(str(output) + '.events.csv').is_file())

    def test_mission_cancel_and_unavailable_backends(self):
        arguments = ('--config', str(ROOT / 'configs/square_dev.yaml'),
                     '--sim-config', str(ROOT / 'configs/simulation.yaml'))
        result = self.run_cli('mission', '--backend', 'mock', *arguments, '--cancel-after', '14')
        self.assertEqual(result.returncode, 130, result.stderr)
        self.assertIn('ABORTED', result.stdout)
        result = self.run_cli('mission', '--backend', 'px4', *arguments)
        self.assertEqual(result.returncode, 2)
        result = self.run_cli('mission', '--backend', 'mock', *arguments, '--cancel-after', '-1')
        self.assertEqual(result.returncode, 2)
        self.assertNotIn('Traceback', result.stderr)

    def test_visualize_both_profiles_headless(self):
        for profile, expected_type in (("square_dev", "development"), ("square", "official")):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / "view.png"
                result = self.run_cli(
                    "visualize", "--config", str(ROOT / f"configs/{profile}.yaml"),
                    "--sim-config", str(ROOT / "configs/simulation.yaml"),
                    "--save-figure", str(output),
                )
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(expected_type, result.stdout)
                self.assertTrue(output.is_file())
        result = self.run_cli("visualize", "--config", str(ROOT / "configs/square_dev.yaml"))
        self.assertEqual(result.returncode, 2)
        self.assertIn("--sim-config é obrigatório", result.stderr)

    def test_plan_and_csv_export(self):
        with tempfile.TemporaryDirectory() as output_directory:
            output = Path(output_directory) / 'trajectory.csv'
            result = self.run_cli('plan', '--config', str(ROOT / 'configs/square.yaml'),
                                  '--output', str(output))
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('Distância horizontal: 6 m', result.stdout)
            self.assertIn('4 × 60 s = 240 s', result.stdout)
            self.assertIn('Duração total nominal: 330 s', result.stdout)
            self.assertTrue(output.is_file())
            import csv
            with output.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 3301)
            self.assertEqual(rows[0]['segment_id'], 'takeoff')
            self.assertEqual(rows[-1]['segment_id'], 'land')
            self.assertEqual(rows[-1]['z_m'], '0')

    def test_plan_frequency_override_and_invalid_frequency(self):
        config = str(ROOT / 'configs/square.yaml')
        result = self.run_cli('plan', '--config', config, '--frequency', '2')
        self.assertEqual(result.returncode, 0, result.stderr)
        result = self.run_cli('plan', '--config', config, '--frequency', '0')
        self.assertEqual(result.returncode, 2)
        result = self.run_cli('plan', '--config', config, '--frequency', 'nan')
        self.assertEqual(result.returncode, 2)

    def test_no_optional_stack_or_network_needed(self):
        script = '''
import importlib.abc
import sys
class BlockHardware(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'rclpy', 'ros2', 'gazebo', 'gz', 'docker', 'dji', 'px4_msgs'}:
            raise AssertionError('Dependência proibida: ' + fullname)
sys.meta_path.insert(0, BlockHardware())
import socket
def forbidden(*args, **kwargs):
    raise AssertionError('Acesso à rede proibido')
socket.socket = forbidden
import pkgutil
import p2_drone
for module in pkgutil.walk_packages(p2_drone.__path__, p2_drone.__name__ + '.'):
    __import__(module.name)
from p2_drone.cli import main
assert main(['diagnose']) == 0
assert main(['validate-config', '--config', sys.argv[1]]) == 0
assert 'matplotlib' not in sys.modules
'''
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run([sys.executable, '-I', '-c', script, str(ROOT / 'configs/square.yaml')],
                                    cwd=cwd, env={'PATH': str(ENTRYPOINT.parent)},
                                    capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
