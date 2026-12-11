"""Restart guard must protect both Q1 and Q2 runtimes; no Docker calls."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('q2_sim',Path(__file__).resolve().parents[2]/'scripts/q2_sim.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class RestartGuardTests(unittest.TestCase):
    def test_active_q2_runtime_blocks_restart_before_mutation(self):
        for command in ('python3 /workspace/scripts/q2_mission.py --backend px4 --allow-sitl-flight',
                        'python3 /workspace/scripts/q2_mission.py --backend px4 --passive'):
            with self.subTest(command=command),patch.object(module,'read',side_effect=['true',command,'']):
                with self.assertRaisesRegex(RuntimeError,'process active'):module.guard('q2')

    def test_landed_disarmed_is_not_enough_when_observation_stale(self):
        with patch.object(module,'read',side_effect=['true','idle','',
                'timestamp (3.0 seconds ago) arming_state: 1']):
            with self.assertRaisesRegex(RuntimeError,'Fresh disarmed/landed'):module.guard('q2')

    def test_fresh_grounded_idle_can_be_restarted(self):
        with patch.object(module,'read',side_effect=['true','idle','',
                'timestamp (0.2 seconds ago) arming_state: 1',
                'timestamp (0.4 seconds ago) landed: True']):
            module.guard('q2')


if __name__=='__main__':unittest.main()
