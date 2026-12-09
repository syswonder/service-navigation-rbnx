import math
import unittest

from nav2_wrapper.rotation_guard_core import GuardLimits, RotationGuard, normalize_uuid_octets


class RotationGuardTest(unittest.TestCase):
    def test_ros_uuid_octets_are_plain_python_ints(self):
        class ByteLike:
            def __init__(self, value):
                self.value = value

            def __int__(self):
                return self.value

        result = normalize_uuid_octets(ByteLike(value) for value in range(16))
        self.assertEqual(result, list(range(16)))
        self.assertTrue(all(type(value) is int for value in result))

    def test_terminal_rotation_without_progress_latches(self):
        guard = RotationGuard(GuardLimits(terminal_no_progress_s=3.0))
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        self.assertEqual(guard.evaluate(0.0, 0.0, 0.2, (0, 0, 0), (0.1, 0, 1.0)), "")
        guard.observe_odom(0.2)
        reason = guard.evaluate(3.1, 0.0, 0.2, (0, 0, 0.0), (0.1, 0, 1.0))
        self.assertEqual(reason, "terminal yaw made no progress")
        self.assertEqual(guard.evaluate(3.2, 0.0, 0.0, None, None), reason)

    def test_new_action_uuid_is_the_only_reset(self):
        guard = RotationGuard(GuardLimits(terminal_no_progress_s=1.0))
        guard.begin_goal("goal-a")
        guard.evaluate(0.0, 0.0, 0.2, (0, 0, 0), (0.1, 0, 1.0))
        guard.evaluate(1.1, 0.0, 0.2, (0, 0, 0), (0.1, 0, 1.0))
        self.assertTrue(guard.latched_reason)
        guard.begin_goal("goal-a")
        self.assertTrue(guard.latched_reason)
        guard.begin_goal("goal-b")
        self.assertFalse(guard.latched_reason)

    def test_global_guard_catches_recovery_spin_away_from_goal(self):
        guard = RotationGuard(GuardLimits(global_spin_limit_rad=1.0))
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        guard.evaluate(0.0, 0.0, 0.2, None, None)
        guard.observe_odom(0.6)
        guard.observe_odom(1.2)
        reason = guard.evaluate(1.0, 0.0, 0.2, None, None)
        self.assertEqual(reason, "continuous stationary rotation limit")

    def test_global_timeout_means_no_measured_yaw_progress(self):
        guard = RotationGuard(
            GuardLimits(global_spin_timeout_s=2.0, global_spin_limit_rad=4.0)
        )
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        self.assertEqual(guard.evaluate(0.0, 0.0, 0.2, None, None), "")
        guard.observe_odom(0.02)
        self.assertEqual(guard.evaluate(1.0, 0.0, 0.2, None, None), "")
        self.assertEqual(
            guard.evaluate(2.1, 0.0, 0.2, None, None),
            "continuous stationary rotation timeout",
        )

    def test_measured_yaw_progress_extends_global_timeout(self):
        guard = RotationGuard(
            GuardLimits(
                global_spin_timeout_s=2.0,
                global_spin_limit_rad=4.0,
                global_min_progress_rad=0.04,
            )
        )
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        self.assertEqual(guard.evaluate(0.0, 0.0, 0.2, None, None), "")
        for now, yaw in ((1.5, 0.05), (3.0, 0.10), (4.5, 0.15)):
            guard.observe_odom(yaw)
            self.assertEqual(guard.evaluate(now, 0.0, 0.2, None, None), "")

    def test_legitimate_half_turn_is_below_global_limit(self):
        guard = RotationGuard()
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        guard.evaluate(0.0, 0.0, 0.2, None, None)
        for i in range(1, 17):
            guard.observe_odom(i * math.pi / 16.0)
            self.assertEqual(guard.evaluate(i * 0.5, 0.0, 0.2, None, None), "")

    def test_path_alignment_outside_terminal_window_keeps_global_limits_only(self):
        # Acceptance regression (defaults below: window 0.25 m, global spin
        # limit 6.78 rad). 0.43 m from the plan endpoint is outside the
        # default window, so the robot may still turn toward the path heading
        # (short angle +2.75 rad) and the spin must count only against the
        # global limits. Under the old 0.45 m constant this pose counted as
        # terminal: the final-yaw correction was only 0.61 rad, the budget
        # latched at 1.11 rad, and the guard tripped after ~1.15 rad of
        # legitimate alignment — this loop spins 1.26 rad and must survive.
        guard = RotationGuard()
        guard.begin_goal("goal-a")
        guard.observe_odom(0.622)
        self.assertEqual(
            guard.evaluate(0.0, 0.0, 0.2, (0.0, 0.0, 0.622), (0.43, 0.0, 0.0106)), ""
        )
        yaw = 0.622
        for i in range(1, 13):
            yaw += 0.105
            guard.observe_odom(yaw)
            self.assertEqual(
                guard.evaluate(i * 0.3, 0.0, 0.2, (0.0, 0.0, yaw), (0.43, 0.0, 0.0106)),
                "",
            )
        self.assertIsNone(guard.terminal_started_at)
        self.assertEqual(guard.terminal_rotation, 0.0)
        self.assertAlmostEqual(guard.spin_rotation, 12 * 0.105)

    def test_terminal_phase_persists_until_a_new_goal(self):
        # Nav2's RotateToGoal critic latches its rotating flag: drifting back
        # out of the window does not end the terminal phase. The guard keeps
        # enforcing the budget latched at entry while the robot spins outside
        # the window, and only a new goal clears the state.
        guard = RotationGuard(GuardLimits(terminal_no_progress_s=100.0))
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        self.assertEqual(guard.evaluate(0.0, 0.0, 0.2, (0.0, 0.0, 0.0), (0.1, 0.0, 0.3)), "")
        self.assertEqual(guard.terminal_started_at, 0.0)
        self.assertEqual(guard.terminal_allowed_rotation, 0.8)
        # Drift out: the phase stays armed and the anchor does not move.
        self.assertEqual(guard.evaluate(1.0, 0.0, 0.2, (0.0, 0.0, 0.0), (0.5, 0.0, 0.3)), "")
        self.assertEqual(guard.terminal_started_at, 0.0)
        # Spin outside the window: the budget trips without re-entry.
        yaw = 0.0
        reason = ""
        for i in range(1, 21):
            yaw += 0.05
            guard.observe_odom(yaw)
            reason = guard.evaluate(1.0 + i * 0.3, 0.0, 0.2, (0.0, 0.0, yaw), (0.5, 0.0, 0.3))
            if reason:
                break
        self.assertEqual(reason, "terminal cumulative rotation limit")
        self.assertGreater(guard.terminal_rotation, 0.8)
        self.assertLess(guard.terminal_rotation, 0.9)
        guard.begin_goal("goal-b")
        self.assertFalse(guard.latched_reason)
        self.assertIsNone(guard.terminal_started_at)

    def test_terminal_timeout_applies_outside_the_window_once_armed(self):
        guard = RotationGuard(GuardLimits(terminal_no_progress_s=100.0))
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        self.assertEqual(guard.evaluate(0.0, 0.0, 0.2, (0.0, 0.0, 0.0), (0.1, 0.0, 0.3)), "")
        reason = guard.evaluate(
            guard.limits.terminal_timeout_s + 0.1, 0.0, 0.2, (0.0, 0.0, 0.0), (0.5, 0.0, 0.3)
        )
        self.assertEqual(reason, "terminal rotation timeout")

    def test_in_window_rotation_still_trips_cumulative_limit(self):
        guard = RotationGuard()
        guard.begin_goal("goal-a")
        guard.observe_odom(0.0)
        self.assertEqual(guard.evaluate(0.0, 0.0, 0.2, (0.0, 0.0, 0.0), (0.1, 0.0, 0.3)), "")
        reason = ""
        yaw = 0.0
        for i in range(1, 40):
            yaw += 0.05
            guard.observe_odom(yaw)
            reason = guard.evaluate(i * 0.1, 0.0, 0.2, (0.0, 0.0, yaw), (0.1, 0.0, 0.3))
            if reason:
                break
        self.assertEqual(reason, "terminal cumulative rotation limit")


if __name__ == "__main__":
    unittest.main()
