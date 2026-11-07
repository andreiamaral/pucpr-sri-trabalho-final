import math
import unittest

from sri_nav2_mission.mission_core import MissionGate, validate_goals

GOALS = [[1.5, -1.5, 0.0], [1.5, 1.5, math.pi / 2], [-1.5, 1.5, math.pi], [-1.5, -1.5, -math.pi / 2]]


class MissionContractTest(unittest.TestCase):
    def test_four_finite_destinations_are_required(self):
        self.assertEqual(validate_goals(GOALS), GOALS)
        for goals in [GOALS[:3], GOALS + [GOALS[0]], [[float('nan'), 0, 0]] * 4]:
            with self.assertRaises(ValueError):
                validate_goals(goals)

    def test_only_one_goal_can_be_active_and_four_must_complete(self):
        mission = MissionGate(GOALS)
        for index in range(4):
            self.assertEqual(mission.start_next(), index)
            with self.assertRaises(RuntimeError):
                mission.start_next()
            mission.complete(True, 0.10)
        self.assertTrue(mission.done)
        self.assertIsNone(mission.start_next())

    def test_action_failure_halts_without_sending_next_goal(self):
        mission = MissionGate(GOALS)
        self.assertEqual(mission.start_next(), 0)
        with self.assertRaises(RuntimeError):
            mission.complete(False, 0.01)
        with self.assertRaises(RuntimeError):
            mission.start_next()
        self.assertFalse(mission.done)

    def test_action_success_alone_is_not_measured_arrival(self):
        for distance, fresh in [(0.30, True), (0.01, False), (float('nan'), True)]:
            mission = MissionGate(GOALS)
            self.assertEqual(mission.start_next(), 0)
            with self.assertRaises(RuntimeError):
                mission.complete(True, distance, fresh)
            self.assertFalse(mission.done)


if __name__ == '__main__':
    unittest.main()
