"""Unit tests for the shared dynamic-obstacle acceptance contract."""

import math

import pytest

from slam_robot_navigation.dynamic_obstacle import (
    CostmapObservationWindow,
    DynamicObstacleCriteria,
    DynamicObstacleObservation,
    evaluate,
    failed_checks,
    NominalRouteDetour,
    point_in_target_frame,
)


def observation(**overrides):
    fields = {
        "goal_reached": True,
        "global_costmap_observed": True,
        "local_costmap_observed": True,
        "global_costmap_latency": 1.0,
        "local_costmap_latency": 0.4,
        "minimum_obstacle_clearance": 0.30,
        "crossing_lateral_separation": 0.80,
        "obstacle_on_nominal_route": True,
        "crossed_obstacle_station": True,
        "goal_error": 0.10,
        "recoveries": 0,
        "collision_actions": 0,
        "collision_monitor_available": True,
    }
    fields.update(overrides)
    return DynamicObstacleObservation(**fields)


def test_a_safe_observed_detour_passes():
    verdict, checks = evaluate(observation(), DynamicObstacleCriteria())

    assert verdict == "PASS"
    assert failed_checks(checks) == []


@pytest.mark.parametrize(
    ("field", "value", "expected"),
    (
        ("goal_reached", False, "goal_reached"),
        ("global_costmap_observed", False, "global_costmap_observed"),
        ("local_costmap_observed", False, "local_costmap_observed"),
        ("global_costmap_latency", 3.0, "global_costmap_latency"),
        ("local_costmap_latency", 1.0, "local_costmap_latency"),
        ("global_costmap_latency", -0.1, "global_costmap_latency"),
        ("local_costmap_latency", -0.1, "local_costmap_latency"),
        ("minimum_obstacle_clearance", math.inf, "kept_clearance"),
        ("minimum_obstacle_clearance", 0.05, "kept_clearance"),
        ("crossing_lateral_separation", 0.10, "detour_observed"),
        ("crossing_lateral_separation", None, "detour_observed"),
        ("obstacle_on_nominal_route", False, "detour_observed"),
        ("crossed_obstacle_station", False, "detour_observed"),
        ("goal_error", 0.80, "goal_error"),
        ("recoveries", 4, "recovery_budget"),
        ("collision_actions", 1, "collision_free"),
        ("collision_monitor_available", False, "collision_monitor_available"),
    ),
)
def test_each_failure_is_visible(field, value, expected):
    verdict, checks = evaluate(
        observation(**{field: value}), DynamicObstacleCriteria()
    )

    assert verdict == "FAIL"
    assert expected in failed_checks(checks)


def test_missing_numeric_measurements_fail_closed():
    verdict, checks = evaluate(
        observation(
            global_costmap_latency=math.inf,
            minimum_obstacle_clearance=-math.inf,
            goal_error=math.nan,
        ),
        DynamicObstacleCriteria(),
    )

    assert verdict == "FAIL"
    assert set(failed_checks(checks)) >= {
        "global_costmap_latency",
        "kept_clearance",
        "goal_error",
    }


def test_invalid_thresholds_are_rejected():
    with pytest.raises(ValueError, match="minimum_clearance"):
        DynamicObstacleCriteria(minimum_clearance=0.0)
    with pytest.raises(ValueError, match="maximum_goal_error"):
        DynamicObstacleCriteria(maximum_goal_error=math.nan)
    with pytest.raises(ValueError, match="maximum_recoveries"):
        DynamicObstacleCriteria(maximum_recoveries=-1)


def test_detour_monitor_measures_only_near_the_obstacle_crossing():
    monitor = NominalRouteDetour(
        (0.0, 0.0), (-4.0, -1.0), (-1.35, -0.34), 0.760
    )

    monitor.observe((0.0, 1.5))
    assert monitor.maximum_local_deviation == 0.0

    monitor.observe((-0.5, -0.125))
    monitor.observe((-1.35, 0.55))
    monitor.observe((-2.0, -0.5))

    assert monitor.obstacle_on_nominal_route
    assert monitor.crossed_obstacle_station
    assert monitor.maximum_local_deviation > 0.760


def test_shifted_obstacle_cannot_supply_detour_evidence():
    monitor = NominalRouteDetour(
        (0.0, 0.0), (-4.0, -1.0), (-1.35, 2.66), 0.760
    )

    monitor.observe((-0.5, -0.125))
    monitor.observe((-1.35, -0.34))
    monitor.observe((-2.0, -0.5))

    assert not monitor.obstacle_on_nominal_route
    assert monitor.crossed_obstacle_station


def test_off_center_obstacle_uses_interpolated_crossing_not_route_deviation():
    monitor = NominalRouteDetour((0, 0), (6, 0), (3.4, 0.35), 0.760)
    monitor.observe((3.3, -0.6))
    monitor.observe((3.5, -0.7))
    assert monitor.maximum_local_deviation < 0.760
    assert monitor.crossing_lateral_separation == pytest.approx(1.0)


def test_wide_excursion_does_not_make_a_close_crossing_a_detour():
    monitor = NominalRouteDetour((0, 0), (6, 0), (3.4, 0.35), 0.760)
    monitor.observe((2.8, -0.9))
    monitor.observe((3.4, 0.0))
    monitor.observe((3.6, -0.9))
    assert monitor.maximum_local_deviation > 0.760
    assert monitor.crossing_lateral_separation == pytest.approx(0.35)


def test_obstacle_projection_accounts_for_translation_and_rotation():
    assert point_in_target_frame(
        (4.0, 2.0), (3.0, 2.0, 0.0), (10.0, 5.0, math.pi / 2.0)
    ) == pytest.approx((10.0, 6.0))


def test_rolling_window_uses_spawn_when_no_outside_sample_was_seen():
    window = CostmapObservationWindow(rolling=True)
    assert window.observe(1.5, 1.0, inside=True) == pytest.approx(0.5)


def test_wait_before_local_window_entry_is_separate_but_never_resets():
    window = CostmapObservationWindow(rolling=True)
    assert window.observe(1.5, 1.0, inside=False) is None
    assert window.observe(3.0, 1.0, inside=True) == 0.0
    assert window.observe(3.5, 1.0, inside=False) is None
    assert window.observe(4.0, 1.0, inside=True) == 1.0


def test_global_window_never_excludes_time_from_spawn():
    window = CostmapObservationWindow(rolling=False)
    assert window.observe(1.5, 1.0, inside=False) is None
    assert window.observe(3.0, 1.0, inside=True) == 2.0
