import math
import unittest
from dataclasses import replace

import yaml

from p2_drone.core.config import ConfigError, parse_square_config
from p2_drone.core.types import Position3D, Velocity3D
from p2_drone.trajectory import (
    Acceleration3D,
    SegmentKind,
    TrajectorySegment,
    generate_square_trajectory,
)


def square_config():
    with open('configs/square.yaml', encoding='utf-8') as stream:
        return parse_square_config(yaml.safe_load(stream))


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.config = square_config()
        self.plan = generate_square_trajectory(self.config)

    def test_nominal_geometry_and_complete_order(self):
        segments = self.plan.segments
        self.assertEqual(
            [segment.segment_id for segment in segments],
            ['takeoff', 'hover_A', 'move_AB', 'hover_B', 'move_BC',
             'hover_C', 'move_CD', 'hover_D', 'move_DA', 'land'],
        )
        expected = [
            Position3D(0, 0, 1.8), Position3D(1.5, 0, 1.8),
            Position3D(1.5, 1.5, 1.8), Position3D(0, 1.5, 1.8),
        ]
        hovers = [s for s in segments if s.kind is SegmentKind.HOVER]
        self.assertEqual([s.start for s in hovers], expected)
        self.assertEqual(segments[0].start, Position3D(0, 0, 0))
        self.assertEqual(segments[0].end, expected[0])
        self.assertEqual(segments[-1].start, expected[0])
        self.assertEqual(segments[-1].end, Position3D(0, 0, 0))

    def test_reverse_route_is_respected(self):
        reverse = replace(self.config, route=('A', 'D', 'C', 'B', 'A'))
        plan = generate_square_trajectory(reverse, frequency_hz=1)
        self.assertEqual([s.segment_id for s in plan.segments if s.kind is SegmentKind.HOVER],
                         ['hover_A', 'hover_D', 'hover_C', 'hover_B'])
        self.assertEqual(plan.horizontal_distance_m, 6)

    def test_configured_planning_durations_are_used(self):
        planning = replace(
            self.config.planning,
            sample_frequency_hz=4,
            takeoff_duration_s=8,
            horizontal_move_duration_s=5,
            landing_duration_s=10,
        )
        custom = replace(self.config, planning=planning)
        plan = generate_square_trajectory(custom)
        self.assertEqual(plan.sample_frequency_hz, 4)
        self.assertEqual(plan.segments[0].duration_s, 8)
        self.assertEqual([s.duration_s for s in plan.segments if s.kind is SegmentKind.TRANSLATE],
                         [5] * 4)
        self.assertEqual(plan.segments[-1].duration_s, 10)
        self.assertEqual(plan.duration_s, 278)

    def test_exactly_four_nominal_hovers_of_sixty_seconds(self):
        hovers = [s for s in self.plan.segments if s.kind is SegmentKind.HOVER]
        self.assertEqual(len(hovers), 4)
        self.assertTrue(all(s.duration_s == 60 for s in hovers))
        self.assertEqual(self.plan.nominal_hover_segments, 4)
        self.assertEqual(self.plan.nominal_hover_duration_s, 240)
        self.assertTrue(all(sample.nominal_dwell == (sample.kind is SegmentKind.HOVER)
                            for sample in self.plan.samples))

    def test_horizontal_distance_and_nominal_duration(self):
        self.assertEqual(self.plan.horizontal_distance_m, 6)
        self.assertEqual(self.plan.duration_s, 330)
        self.assertEqual(self.plan.samples[-1].position, Position3D(0, 0, 0))
        self.assertEqual(self.plan.samples[-1].timestamp.seconds, 330)

    def test_quintic_velocity_and_acceleration_are_zero_at_endpoints(self):
        for segment in self.plan.segments:
            if segment.kind is SegmentKind.HOVER:
                continue
            for instant in (0, segment.duration_s):
                _, velocity, acceleration = segment.evaluate(instant)
                self.assertEqual(velocity, Velocity3D(0, 0, 0))
                self.assertEqual(acceleration, Acceleration3D(0, 0, 0))

    def test_quintic_midpoint_matches_analytic_polynomial(self):
        segment = next(s for s in self.plan.segments if s.segment_id == 'move_AB')
        position, velocity, acceleration = segment.evaluate(segment.duration_s / 2)
        self.assertEqual(position, Position3D(.75, 0, 1.8))
        self.assertEqual(velocity, Velocity3D(.234375, 0, 0))
        self.assertEqual(acceleration, Acceleration3D(0, 0, 0))
        for segment in self.plan.segments:
            if segment.kind is SegmentKind.HOVER:
                position, velocity, acceleration = segment.evaluate(segment.duration_s / 2)
                self.assertEqual(position, segment.start)
                self.assertEqual(velocity, Velocity3D(0, 0, 0))
                self.assertEqual(acceleration, Acceleration3D(0, 0, 0))

    def test_position_velocity_and_acceleration_continuity(self):
        boundaries = []
        elapsed = 0.0
        for segment in self.plan.segments[:-1]:
            elapsed += segment.duration_s
            boundaries.append((segment, self.plan.segments[len(boundaries) + 1], elapsed))
        epsilon = 1e-6
        for left, right, _ in boundaries:
            left_values = left.evaluate(left.duration_s)
            right_values = right.evaluate(0)
            for left_value, right_value in zip(left_values, right_values):
                if isinstance(left_value, Position3D):
                    for a, b in zip((left_value.x, left_value.y, left_value.z),
                                    (right_value.x, right_value.y, right_value.z)):
                        self.assertAlmostEqual(a, b, places=12)
                else:
                    for a, b in zip((left_value.x, left_value.y, left_value.z),
                                    (right_value.x, right_value.y, right_value.z)):
                        self.assertAlmostEqual(a, b, places=12)
            # Confirma continuidade dos valores próximos à fronteira nos dois lados.
            before = left.evaluate(left.duration_s - epsilon)
            after = right.evaluate(epsilon)
            for pair in zip(before, after):
                self.assertLess(math.dist(tuple(pair[0].__dict__.values()),
                                          tuple(pair[1].__dict__.values())), 1e-3)

    def test_sampling_rate_timestamps_and_unique_boundaries(self):
        for frequency in (10, 3, 2.5):
            plan = generate_square_trajectory(self.config, frequency_hz=frequency)
            times = [sample.timestamp.seconds for sample in plan.samples]
            self.assertEqual(times, sorted(set(times)))
            self.assertEqual(times[0], 0)
            self.assertEqual(times[-1], plan.duration_s)
            self.assertEqual(plan.samples[0].timestamp.clock_id, 'trajectory:P1-proposta-01')
            self.assertTrue(all(b - a <= 1 / frequency + 1e-10
                                for a, b in zip(times, times[1:])))
            for boundary in (12, 72, 84, 144, 156, 216, 228, 288, 300, 330):
                self.assertEqual(times.count(boundary), 1)

    def test_all_samples_match_their_analytic_segment(self):
        boundaries = []
        elapsed = 0.0
        for segment in self.plan.segments:
            elapsed += segment.duration_s
            boundaries.append(elapsed)
        index = 0
        start = 0.0
        for sample in self.plan.samples:
            while (index < len(self.plan.segments) - 1
                   and sample.timestamp.seconds > boundaries[index]):
                start = boundaries[index]
                index += 1
            segment = self.plan.segments[index]
            self.assertEqual(sample.segment_id, segment.segment_id)
            expected = segment.evaluate(sample.timestamp.seconds - start)
            self.assertEqual(sample.position, expected[0])
            self.assertEqual(sample.velocity, expected[1])
            self.assertEqual(sample.acceleration, expected[2])

    def test_invalid_duration_frequency_and_type(self):
        segment = self.plan.segments[0]
        for duration in (0, -1, float('nan'), float('inf'), True, '12'):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                replace(segment, duration_s=duration)
        for instant in (-1, float('nan'), float('inf'), True, '1', 100):
            with self.subTest(instant=instant), self.assertRaises(ValueError):
                segment.evaluate(instant)
        for frequency in (0, -1, float('nan'), float('inf'), True, '10', 1e9):
            with self.subTest(frequency=frequency), self.assertRaises(ValueError):
                generate_square_trajectory(self.config, frequency_hz=frequency)

    def test_duration_below_time_resolution_is_rejected(self):
        planning = replace(self.config.planning, takeoff_duration_s=1e-320)
        config = replace(self.config, planning=planning)
        with self.assertRaisesRegex(ValueError, 'resolução numérica'):
            generate_square_trajectory(config)

    def test_segment_contracts(self):
        point = Position3D(0, 0, 1)
        with self.assertRaises(ValueError):
            TrajectorySegment('hover', SegmentKind.HOVER, point, point, 1)
        with self.assertRaises(ValueError):
            TrajectorySegment('move', SegmentKind.TRANSLATE, point, point, 1, vertex='A')
        with self.assertRaises(ValueError):
            TrajectorySegment('takeoff', SegmentKind.TAKEOFF, point,
                              Position3D(1, 0, 2), 1)

    def test_nominal_hovers_are_not_asserted_as_verified(self):
        self.assertTrue(all(sample.nominal_dwell for sample in self.plan.samples
                            if sample.kind is SegmentKind.HOVER))
        self.assertFalse(hasattr(self.plan, 'verified_hover_duration_s'))

