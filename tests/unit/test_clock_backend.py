import unittest

from p2_drone.adapters.mock import MockBackend
from p2_drone.core.clock import Clock, ManualClock, MissionTimer, MonotonicClock
from p2_drone.core.interfaces import DroneBackend
from p2_drone.core.types import (
    Capability, CommandStatus, ConnectionState, DataQuality, FlightState,
    Position3D, PositionTarget, Timestamp, Velocity3D, VelocityTarget,
)


class ClockTests(unittest.TestCase):
    def test_sixty_seconds_without_waiting(self):
        clock = ManualClock(900)
        timer = MissionTimer(clock)
        self.assertEqual(timer.elapsed(), 0)
        clock.advance(59.75)
        self.assertLess(timer.elapsed(), 60)
        clock.advance(0.25)
        self.assertEqual(timer.elapsed(), 60)
        self.assertEqual(clock.now().seconds, 960)

    def test_invalid_advances_leave_clock_unchanged(self):
        clock = ManualClock(12)
        for delta in (-1, True, float('nan'), float('inf'), '60'):
            with self.subTest(delta=delta), self.assertRaises(ValueError):
                clock.advance(delta)
            self.assertEqual(clock.now().seconds, 12)

    def test_overflow_does_not_corrupt_clock(self):
        clock = ManualClock(1e308)
        with self.assertRaises(ValueError):
            clock.advance(1e308)
        self.assertEqual(clock.now().seconds, 1e308)

    def test_invalid_initial_time(self):
        with self.assertRaises(ValueError):
            ManualClock(-1)

    def test_monotonic_clock_contract(self):
        clock = MonotonicClock()
        self.assertIsInstance(clock, Clock)
        first, second = clock.now(), clock.now()
        self.assertEqual(first.clock_id, second.clock_id)
        self.assertGreaterEqual(second.seconds, first.seconds)

    def test_clock_change_or_backwards_jump_rejected(self):
        class ExternalClock:
            instant = Timestamp(10, 'sim:1')
            def now(self):
                return self.instant
        for next_instant in (Timestamp(11, 'sim:2'), Timestamp(9, 'sim:1')):
            clock = ExternalClock()
            timer = MissionTimer(clock)
            clock.instant = next_instant
            with self.subTest(next_instant=next_instant), self.assertRaises(ValueError):
                timer.elapsed()


class BackendTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.backend = MockBackend(self.clock)

    def test_structural_contract(self):
        self.assertIsInstance(self.backend, DroneBackend)

    def test_connect_disconnect_idempotent(self):
        for _ in range(2):
            self.assertEqual(self.backend.connect().status, CommandStatus.COMPLETED)
            self.assertEqual(self.backend.read_telemetry().connection, ConnectionState.CONNECTED)
        for _ in range(2):
            self.backend.disconnect()
            self.assertEqual(self.backend.read_telemetry().connection, ConnectionState.DISCONNECTED)

    def test_capabilities_do_not_advertise_motion(self):
        self.assertEqual(self.backend.capabilities().supported, frozenset({Capability.TELEMETRY}))

    def test_never_ready_for_flight(self):
        self.assertFalse(self.backend.check_readiness().ready)
        self.backend.connect()
        self.assertFalse(self.backend.check_readiness().ready)
        self.assertTrue(self.backend.check_readiness().reasons)

    def test_telemetry_clock_and_missing_measurements(self):
        self.clock.advance(60)
        t = self.backend.read_telemetry()
        self.assertEqual(t.received_at, Timestamp(60, 'manual'))
        self.assertIsNone(t.source_timestamp)
        self.assertEqual(t.position.quality, DataQuality.UNAVAILABLE)
        self.assertIsNone(t.position.value)

    def test_all_flight_operations_unsupported_and_no_state_change(self):
        for connected in (False, True):
            if connected:
                self.backend.connect()
            before = self.backend.read_telemetry()
            results = [self.backend.request_takeoff(1.8), self.backend.request_land(),
                       self.backend.request_movement(PositionTarget(Position3D(0, 0, 1.8))),
                       self.backend.request_movement(VelocityTarget(Velocity3D(1, 0, 0))),
                       self.backend.request_safe_interrupt('operador')]
            for result in results:
                with self.subTest(connected=connected, command=result.command):
                    self.assertEqual(result.status, CommandStatus.UNSUPPORTED)
                    self.assertTrue(result.detail)
            self.assertEqual(self.backend.read_telemetry(), before)
            self.assertEqual(before.flight_state, FlightState.UNKNOWN)
