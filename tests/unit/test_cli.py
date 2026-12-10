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
        self.assertIn('ainda não implementados', result.stdout)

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
        for command in ('simulate', 'monitor', 'replay', 'run'):
            with self.subTest(command=command):
                self.assertEqual(self.run_cli(command).returncode, 2)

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
'''
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run([sys.executable, '-I', '-c', script, str(ROOT / 'configs/square.yaml')],
                                    cwd=cwd, env={'PATH': str(ENTRYPOINT.parent)},
                                    capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
