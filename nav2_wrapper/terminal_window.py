"""Derive the guard's terminal rotation window from the effective Nav2 params.

The terminal window must track the deployed controller rather than a copied
constant: DWB only forces in-place final-yaw rotation inside its
RotateToGoal.xy_goal_tolerance, and controllers without that critic rely on
the goal checker's xy tolerance instead. Copying the number into the guard
let the two drift apart, so path-alignment turns before Nav2's own rotating
stage were mislabelled as terminal rotation and cancelled.
"""

from __future__ import annotations

import math
from pathlib import Path

# Nav2's upstream default for both DWB RotateToGoal.xy_goal_tolerance and
# SimpleGoalChecker.xy_goal_tolerance. Used only when the value cannot be
# derived from the effective params.
FALLBACK_TERMINAL_XY_M = 0.25


def _positive_number(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        return None
    return value


def _leaf(ros_params: dict, name: str, leaf: str) -> float | None:
    """Read ``<name>.<leaf>`` in any params-YAML layout.

    ROS 2 params files spell plugin parameters three ways: a flat dotted key
    at the node level (``FollowPath.RotateToGoal.xy_goal_tolerance``), a
    dotted key inside the plugin mapping, or fully nested mappings
    (``FollowPath: {RotateToGoal: {xy_goal_tolerance: …}}``). rcl flattens
    nested maps into the same dotted parameter name at runtime, so all
    three reach the controller as ``<name>.<leaf>``.
    """
    value = _positive_number(ros_params.get(f"{name}.{leaf}"))
    if value is not None:
        return value
    return _dotted_lookup(ros_params.get(name), leaf.split("."))


def _dotted_lookup(mapping, parts: list[str]) -> float | None:
    """Walk ``parts`` through nested mappings, dotted keys allowed at any level."""
    if not isinstance(mapping, dict) or not parts:
        return None
    value = _positive_number(mapping.get(".".join(parts)))
    if value is not None:
        return value
    if len(parts) > 1:
        return _dotted_lookup(mapping.get(parts[0]), parts[1:])
    return None


def _string_list(value) -> list[str]:
    if isinstance(value, list) and all(isinstance(item, str) for item in value):
        return value
    return []


def resolve_terminal_window(params) -> float | None:
    """Terminal window in metres from a loaded nav2 params dict, or None."""
    if not isinstance(params, dict):
        return None
    node = params.get("controller_server")
    ros_params = node.get("ros__parameters") if isinstance(node, dict) else None
    if not isinstance(ros_params, dict):
        return None
    # DWB: the radius inside which Nav2 itself forces in-place final-yaw
    # rotation; inside it, stationary rotation is terminal alignment.
    for name in _string_list(ros_params.get("controller_plugins")):
        value = _leaf(ros_params, name, "RotateToGoal.xy_goal_tolerance")
        if value is not None:
            return value
    # Controllers without the RotateToGoal critic (e.g. regulated pure
    # pursuit) switch to in-place rotation at the goal checker's xy tolerance.
    for name in _string_list(ros_params.get("goal_checker_plugins")):
        value = _leaf(ros_params, name, "xy_goal_tolerance")
        if value is not None:
            return value
    return None


def resolve_terminal_window_file(params_file) -> float | None:
    """Same resolution from a params YAML path; unreadable input yields None.

    Malformed YAML (yaml.YAMLError) counts as unreadable: the file may be the
    deployment's own params, and a bad file must degrade to the fallback
    window rather than crash the spawn.
    """
    try:
        import yaml
    except ImportError:
        return None
    try:
        params = yaml.safe_load(Path(params_file).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        return None
    return resolve_terminal_window(params)


def terminal_window_for_guard(configured, params_file) -> tuple[float, str]:
    """Resolve the guard terminal window and where it came from.

    Precedence: an explicit positive config value wins (a present but invalid
    value fails rather than being silently ignored), then the effective nav2
    params, then the Nav2 upstream default.
    """
    configured_value = _positive_number(configured)
    if configured is not None and configured_value is None:
        raise ValueError("guard_terminal_xy_m must be a positive number")
    if configured_value is not None:
        return configured_value, "config"
    derived = resolve_terminal_window_file(params_file)
    if derived is not None:
        return derived, "nav2"
    return FALLBACK_TERMINAL_XY_M, "fallback"
