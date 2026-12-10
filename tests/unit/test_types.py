import unittest

from p2_drone.core.types import (
    BackendCapabilities, Capability, CommandResult, CommandStatus, ConnectionState,
    DataQuality, FaultEvent, FaultSeverity, FlightState, Measurement, MissionState,
    Position3D, PositionTarget, Readiness, Telemetry, Timestamp, Velocity3D,
    VelocityTarget, Yaw,
)


class TypesTests(unittest.TestCase):
    def test_vectors_and_yaw(self):
        self.assertEqual(Position3D(1, 2, 1.8).z, 1.8)
        self.assertEqual(Velocity3D(-1, 0, 0).x, -1)
        self.assertEqual(Yaw(0).radians, 0)

    def test_nonfinite_and_wrong_numeric_types(self):
        for invalid in (float('nan'), float('inf'), -float('inf'), True, '1', None, 10**400):
            for factory in (lambda x: Position3D(x, 0, 0), lambda x: Velocity3D(0, x, 0), Yaw):
                with self.subTest(value=repr(invalid), factory=factory), self.assertRaises(ValueError):
                    factory(invalid)

    def test_immutable_values(self):
        from dataclasses import FrozenInstanceError
        with self.assertRaises(FrozenInstanceError):
            Position3D(0, 0, 0).z = 3

    def test_timestamp(self):
        self.assertEqual(Timestamp(0, 'device:session-1').seconds, 0)
        for seconds, domain in ((-1, 'host'), (0, ''), (0, None), (True, 'host')):
            with self.subTest(seconds=seconds, domain=domain), self.assertRaises(ValueError):
                Timestamp(seconds, domain)

    def test_absent_telemetry_is_not_zero(self):
        t = Telemetry(Timestamp(10, 'host'))
        self.assertIsNone(t.position.value)
        self.assertIsNone(t.velocity.value)
        self.assertIsNone(t.yaw.value)
        self.assertIsNone(t.source_timestamp)
        self.assertEqual(t.position.quality, DataQuality.UNAVAILABLE)
        self.assertEqual(t.flight_state, FlightState.UNKNOWN)

    def test_partial_telemetry(self):
        t = Telemetry(Timestamp(10, 'host'), Timestamp(500, 'device'),
                      position=Measurement(Position3D(0, 0, 0), DataQuality.VALID))
        self.assertEqual(t.position.value.z, 0)
        self.assertIsNone(t.velocity.value)
        self.assertNotEqual(t.received_at.clock_id, t.source_timestamp.clock_id)

    def test_invalid_telemetry_retains_reason(self):
        m = Measurement(Position3D(1, 1, 1), DataQuality.INVALID, 'amostra atrasada')
        t = Telemetry(Timestamp(10, 'host'), position=m)
        self.assertEqual(t.position.quality, DataQuality.INVALID)
        self.assertEqual(t.position.reason, 'amostra atrasada')
        self.assertIsNone(Measurement(None, DataQuality.INVALID, 'sem estimativa').value)

    def test_inconsistent_quality_rejected(self):
        for kwargs in ({'quality': DataQuality.VALID}, {'value': 0},
                       {'quality': DataQuality.INVALID}, {'quality': 'valid'}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Measurement(**kwargs)

    def test_telemetry_type_validation(self):
        for kwargs in ({'position': Measurement(0, DataQuality.VALID)}, {'velocity': None},
                       {'source_timestamp': 1}, {'connection': 'connected'}, {'flight_state': 'grounded'}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Telemetry(Timestamp(0, 'host'), **kwargs)

    def test_capabilities_are_independent(self):
        c = BackendCapabilities(frozenset({Capability.VELOCITY_TARGET}))
        self.assertTrue(c.supports(Capability.VELOCITY_TARGET))
        self.assertFalse(c.supports(Capability.POSITION_TARGET))
        for invalid in ({Capability.LAND}, frozenset({'land'})):
            with self.assertRaises(ValueError):
                BackendCapabilities(invalid)

    def test_accepted_is_not_completed(self):
        r = CommandResult('takeoff', CommandStatus.ACCEPTED, 'pedido recebido')
        self.assertNotEqual(r.status, CommandStatus.COMPLETED)
        with self.assertRaises(ValueError):
            CommandResult('takeoff', 'completed', 'erro de tipo')

    def test_readiness(self):
        self.assertTrue(Readiness(True).ready)
        self.assertFalse(Readiness(False, ('sem localização',)).ready)
        for args in ((False,), (True, ('falha',)), (1,), (False, ['erro'])):
            with self.subTest(args=args), self.assertRaises(ValueError):
                Readiness(*args)

    def test_fault_event(self):
        self.assertEqual(FaultEvent('LINK_LOST', 'perda de enlace', Timestamp(1, 'host')).severity,
                         FaultSeverity.ERROR)
        with self.assertRaises(ValueError):
            FaultEvent('', 'erro', Timestamp(0, 'host'))

    def test_movement_requests(self):
        self.assertEqual(PositionTarget(Position3D(0, 0, 1.8)).position.z, 1.8)
        self.assertEqual(VelocityTarget(Velocity3D(0, 0, 0)).velocity.z, 0)
        with self.assertRaises(ValueError):
            PositionTarget(Velocity3D(0, 0, 0))

    def test_states_have_explicit_unknown_and_failure(self):
        self.assertEqual(ConnectionState.LOST.value, 'lost')
        self.assertEqual(FlightState.UNKNOWN.value, 'unknown')
        self.assertEqual(MissionState.FAILED.value, 'failed')
