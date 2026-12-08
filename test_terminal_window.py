import tempfile
import unittest
from pathlib import Path

from nav2_wrapper.terminal_window import (
    FALLBACK_TERMINAL_XY_M,
    resolve_terminal_window,
    resolve_terminal_window_file,
    terminal_window_for_guard,
)


def controller_params(plugin_block, checker_xy=0.25):
    return {
        "controller_server": {
            "ros__parameters": {
                "controller_plugins": ["FollowPath"],
                "goal_checker_plugins": ["general_goal_checker"],
                "FollowPath": plugin_block,
                "general_goal_checker.xy_goal_tolerance": checker_xy,
                "general_goal_checker.yaw_goal_tolerance": 0.30,
            }
        }
    }


def dwb_nested(critic_xy=0.30):
    return controller_params(
        {
            "plugin": "dwb_core::DWBLocalPlanner",
            "RotateToGoal.xy_goal_tolerance": critic_xy,
            "RotateToGoal.scale": 1.0,
        }
    )


class TerminalWindowTest(unittest.TestCase):
    def test_dwb_nested_layout_yields_critic_window(self):
        self.assertEqual(resolve_terminal_window(dwb_nested(0.30)), 0.30)

    def test_dwb_flat_dotted_layout_yields_critic_window(self):
        params = controller_params({"plugin": "dwb_core::DWBLocalPlanner"})
        params["controller_server"]["ros__parameters"][
            "FollowPath.RotateToGoal.xy_goal_tolerance"
        ] = 0.30
        self.assertEqual(resolve_terminal_window(params), 0.30)

    def test_dwb_fully_nested_critic_layout_yields_critic_window(self):
        # rcl flattens nested maps into the dotted parameter name at runtime,
        # so this spelling reaches the controller the same as the flat one. A
        # checker tolerance larger than the critic's must not win: the guard
        # window would then exceed DWB's rotating window and relabel
        # path-alignment turns as terminal rotation.
        params = controller_params(
            {
                "plugin": "dwb_core::DWBLocalPlanner",
                "RotateToGoal": {"xy_goal_tolerance": 0.15, "scale": 32.0},
            },
            checker_xy=0.25,
        )
        self.assertEqual(resolve_terminal_window(params), 0.15)

    def test_missing_critic_window_falls_to_goal_checker(self):
        params = controller_params(
            {"plugin": "dwb_core::DWBLocalPlanner", "RotateToGoal.scale": 1.0}
        )
        self.assertEqual(resolve_terminal_window(params), 0.25)

    def test_invalid_critic_window_falls_to_goal_checker(self):
        self.assertEqual(resolve_terminal_window(dwb_nested(0.0)), 0.25)

    def test_controller_without_rotate_to_goal_uses_goal_checker(self):
        params = controller_params(
            {"plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"}
        )
        self.assertEqual(resolve_terminal_window(params), 0.25)

    def test_missing_controller_server_yields_none(self):
        self.assertIsNone(resolve_terminal_window({}))
        self.assertIsNone(resolve_terminal_window({"controller_server": {}}))
        self.assertIsNone(resolve_terminal_window(None))
        self.assertIsNone(resolve_terminal_window("not-a-mapping"))

    def test_explicit_config_overrides_derivation(self):
        window, source = terminal_window_for_guard(0.5, "irrelevant")
        self.assertEqual((window, source), (0.5, "config"))

    def test_absent_config_derives_from_params(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav2_params.yml"
            path.write_text(
                "controller_server:\n"
                "  ros__parameters:\n"
                "    controller_plugins: ['FollowPath']\n"
                "    FollowPath:\n"
                "      plugin: 'dwb_core::DWBLocalPlanner'\n"
                "      RotateToGoal.xy_goal_tolerance: 0.30\n",
                encoding="utf-8",
            )
            window, source = terminal_window_for_guard(None, str(path))
        self.assertEqual((window, source), (0.30, "nav2"))

    def test_unreadable_params_fall_back_to_nav2_upstream_default(self):
        window, source = terminal_window_for_guard(None, "/nonexistent/nav2_params.yml")
        self.assertEqual((window, source), (FALLBACK_TERMINAL_XY_M, "fallback"))
        self.assertEqual(FALLBACK_TERMINAL_XY_M, 0.25)

    def test_malformed_params_yaml_falls_back_instead_of_raising(self):
        # yaml.YAMLError is not a ValueError; without catching it a tab or an
        # unclosed bracket in the deployment's own params file would crash
        # the spawn instead of degrading to the fallback window.
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav2_params.yml"
            path.write_text(
                "controller_server:\n\tros__parameters: {x: [1,\n",
                encoding="utf-8",
            )
            window, source = terminal_window_for_guard(None, str(path))
        self.assertEqual((window, source), (FALLBACK_TERMINAL_XY_M, "fallback"))

    def test_invalid_explicit_config_fails_closed(self):
        with self.assertRaises(ValueError):
            terminal_window_for_guard(0, "irrelevant")
        with self.assertRaises(ValueError):
            terminal_window_for_guard("wide", "irrelevant")


if __name__ == "__main__":
    unittest.main()
