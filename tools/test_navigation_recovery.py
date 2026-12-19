"""Counterexamples for the navigation checks, with no ROS or Gazebo dependency."""

from pathlib import Path

from navigation_recovery import evaluate_route, minimum_clearance


WORLD = Path(__file__).parents[1] / "src/slam_robot_gazebo/worlds/slam_world.sdf"
START = (0., 2., 0.)
END = (0., 0., 0.)
RELOCATED = (4., 0.8, 0.)


def replay(*, origin=RELOCATED, resume=2.5, speed=0., coast=0., missing=False):
    route = []
    for k in range(501):
        t = k / 50
        if t < 1:
            p = (0., 2. - t, 0.)
        elif t <= 2.5:
            p = (4. + coast * (t - 1.), 0.8, 0.)
        else:
            x = max(0., 4. - (t - 2.5) * 0.6)
            p = (x, x * 0.2, 0.)
        route.append((t, p))
    states = [(0., "tracking", 0.), (1.5, "lost", 1.5), (2., "tracking", 2.)]
    plans = [(0., START, END, 0.), (2.3, origin, END, 2.3)]
    commands = [] if missing else [(t, speed, 0.) for t in (1.4, 1.6, 1.8)]
    commands.append((resume, 0.2, 0.))
    return evaluate_route(WORLD, route, states, plans, commands, 1.)["checks"]


def test_success_requires_stop_and_new_path_in_order():
    assert all(replay().values())
    assert not replay(origin=START)["fresh_plan"]
    assert not replay(resume=2.1)["resume_after_plan"]
    assert not replay(missing=True)["stop_command"]
    assert not replay(speed=0.1)["stop_command"]
    assert not replay(coast=0.2)["actual_stop"]
    assert not replay(coast=0.6)["bounded_braking"]


def test_clearance_includes_cylinder_and_rotated_box():
    for obstacle in ((0.6, 3.4, 0.), (-0.8, -3.5, 0.)):
        assert minimum_clearance(WORLD, [(0., obstacle)]) < 0.
