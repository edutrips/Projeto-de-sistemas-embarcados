from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

import yaml

from p2_drone.core.config import ConfigError, load_square_config, parse_square_config


CONFIG = Path(__file__).resolve().parents[2] / 'configs' / 'square.yaml'


class ConfigTests(unittest.TestCase):
    def setUp(self):
        self.data = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))

    def test_reference_config(self):
        c = load_square_config(CONFIG)
        self.assertEqual(c.altitude_m, 1.8)
        self.assertEqual(c.edge_length_m, 1.5)
        self.assertEqual(c.dwell_s, 60)
        self.assertEqual(c.route, ('A', 'B', 'C', 'D', 'A'))
        self.assertFalse(c.repeat_dwell_on_return)
        self.assertEqual(c.verification.status, 'engineering_proposal')

    def test_reverse_route_allowed(self):
        self.data['route'] = ['A', 'D', 'C', 'B', 'A']
        self.assertEqual(parse_square_config(self.data).route[1], 'D')

    def test_all_root_fields_required(self):
        for key in self.data:
            data = deepcopy(self.data)
            del data[key]
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_square_config(data)

    def test_all_verification_fields_required(self):
        for key in self.data['verification']:
            data = deepcopy(self.data)
            del data['verification'][key]
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_square_config(data)

    def test_all_planning_fields_required(self):
        for key in self.data['planning']:
            data = deepcopy(self.data)
            del data['planning'][key]
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_square_config(data)

    def test_unknown_field_rejected(self):
        self.data['altitdue_m'] = 1.8
        with self.assertRaises(ConfigError):
            parse_square_config(self.data)

    def test_nonfinite_or_nonnumeric_parameters(self):
        for section, keys in ((self.data, ('altitude_m', 'edge_length_m', 'dwell_s')),
                              (self.data['verification'], tuple(k for k in self.data['verification'] if k != 'status'))):
            for key in keys:
                original = section[key]
                for value in (float('nan'), float('inf'), -float('inf'), True, '1.80', None, 10**400):
                    section[key] = value
                    with self.subTest(key=key, value=repr(value)), self.assertRaises(ConfigError):
                        parse_square_config(self.data)
                section[key] = original

    def test_units_and_frame(self):
        for key, value in (('units', {'position': 'cm'}), ('reference_frame', 'NED'),
                           ('schema_version', True), ('schema_version', 2)):
            data = deepcopy(self.data)
            data[key] = value
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_square_config(data)

    def test_mission_requirements(self):
        for key, value in (('altitude_m', 2), ('edge_length_m', 2), ('dwell_s', 59.9),
                           ('return_vertex', 'B'), ('repeat_dwell_on_return', True),
                           ('repeat_dwell_on_return', 0), ('route', ['A', 'C', 'B', 'D', 'A'])):
            data = deepcopy(self.data)
            data[key] = value
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_square_config(data)

    def test_invalid_vertices(self):
        for value in ([0, 0], [0, 0, 0], [float('nan'), 0, 1.8], '0,0,1.8', None):
            self.data['vertices']['A'] = value
            with self.subTest(value=value), self.assertRaises(ConfigError):
                parse_square_config(self.data)

    def test_incoherent_limits(self):
        for key, value in (('horizontal_tolerance_m', .75), ('altitude_tolerance_m', 1.8),
                           ('maximum_sample_gap_s', .01), ('maximum_sample_gap_s', 60),
                           ('minimum_log_rate_hz', 0), ('hover_max_speed_mps', -1),
                           ('touchdown_max_vertical_speed_mps', 0), ('status', 'approved')):
            data = deepcopy(self.data)
            data['verification'][key] = value
            with self.subTest(key=key), self.assertRaises(ConfigError):
                parse_square_config(data)

    def test_planning_durations_and_frequency_must_be_finite_positive_numbers(self):
        for key in self.data['planning']:
            for value in (0, -1, float('nan'), float('inf'), True, '12', None, 10**400):
                data = deepcopy(self.data)
                data['planning'][key] = value
                with self.subTest(key=key, value=repr(value)), self.assertRaises(ConfigError):
                    parse_square_config(data)

    def test_invalid_yaml_duplicate_and_unsafe_tags(self):
        for contents in ('', '[', 'altitude_m: 1\naltitude_m: 2', '[]',
                         '!!python/object/apply:os.system ["echo unsafe"]',
                         '? [a, b]\n: value', '1: value'):
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'bad.yaml'
                path.write_text(contents)
                with self.subTest(contents=contents), self.assertRaises(ConfigError):
                    load_square_config(path)

    def test_invalid_encoding(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.yaml'
            path.write_bytes(b'\xff')
            with self.assertRaises(ConfigError):
                load_square_config(path)

    def test_missing_file(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ConfigError):
                load_square_config(Path(directory) / 'missing.yaml')
