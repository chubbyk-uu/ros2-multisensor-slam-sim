"""Independent scoring of one Nav2 goal in the static slam_world fixture."""

import math
import xml.etree.ElementTree as ET


def minimum_clearance(world, route):
    # Only this fixture has all collision poses directly in the world frame.
    model = ET.parse(world).find("world/model[@name='slam_environment']")
    if model is None or model.find("pose") is not None or model.find("link/pose") is not None:
        raise RuntimeError("expected untransformed slam_environment")
    nearest = math.inf
    for collision in model.findall("link/collision"):
        cx, cy, _, roll, pitch, yaw = map(float, collision.findtext("pose").split())
        if roll or pitch:
            raise RuntimeError("unsupported tilted collision")
        size = collision.findtext("geometry/box/size")
        if size:
            width, depth, _ = map(float, size.split())
            c, s = math.cos(yaw), math.sin(yaw)
            for _, (x, y, _) in route:
                dx, dy = x - cx, y - cy
                u = max(0., abs(c * dx + s * dy) - width / 2)
                v = max(0., abs(c * dy - s * dx) - depth / 2)
                nearest = min(nearest, math.hypot(u, v))
        else:
            radius = float(collision.findtext("geometry/cylinder/radius"))
            for _, (x, y, _) in route:
                nearest = min(nearest, math.hypot(x - cx, y - cy) - radius)
    if not math.isfinite(nearest):
        raise RuntimeError("no clearance samples")
    return nearest - 0.336  # Conservative radius of the Nav2 footprint.


def distance(a, b):
    return math.dist(a[:2], b[:2])


def valid_plan(plan, origin):
    _, start, end, _ = plan
    return distance(start, origin) <= 0.50 and math.hypot(*end[:2]) <= 0.35


def stationary(samples):
    if len(samples) < 3:
        return False
    first = samples[0][1]
    return all(distance(first, p) < 0.02 and abs(math.remainder(first[2] - p[2], math.tau))
               < 0.05 for _, p in samples)


def evaluate_route(world, route, states, plans, commands, moved):
    """Keep simulation-time geometry separate from wall-clock watchdogs."""
    start, finish = route[0], route[-1]
    clearance = minimum_clearance(world, route)
    error = math.hypot(*finish[1][:2])
    yaw = abs(finish[1][2])
    jumps = [(a, b) for a, b in zip(route, route[1:]) if distance(a[1], b[1]) > 3.]
    checks = {
        "initial_plan": bool(plans and valid_plan(plans[0], start[1])),
        "approach": distance(start[1], jumps[0][0][1] if jumps else finish[1]) >= 0.8,
        "truth_continuous": len(route) >= 3 and all(
            0 < b[0] - a[0] <= 0.1 for a, b in zip(route, route[1:])),
        "jump_count": len(jumps) == int(moved is not None),
        "clearance": clearance > 0.,
        "at_goal": error <= 0.35 and yaw <= 0.30,
        "stopped_at_goal": stationary([p for p in route if p[0] >= finish[0] - 0.5]),
        "tracking": bool(states and states[-1][1] == "tracking"),
    }
    report = {"checks": checks, "goal_error_m": error, "goal_yaw_deg": math.degrees(yaw),
              "min_clearance_m": clearance, "plans": len(plans)}
    if moved is None:
        checks["no_loss"] = all(s == "tracking" for _, s, _ in states)
        return report
    loss = next((t for _, s, t in states if t >= moved and s == "lost"), None)
    lock = next(((ts, t) for ts, s, t in states if loss and t > loss and s == "tracking"), None)
    checks["relocalized"] = bool(lock and jumps and loss - moved <= 3 and lock[1] - moved <= 15)
    if not lock or not jumps:
        return report
    before, (jump_time, relocated) = jumps[0]
    # Zero command does not imply immediate standstill: at 0.5 m/s the
    # simulated drive needs 0.625 s to brake at 0.8 m/s². Inspect the last
    # 0.2 s before relock, and bound the entire coast after the injection.
    braking = [p for p in route if jump_time <= p[0] <= lock[0]]
    resting = [p for p in braking if p[0] >= lock[0] - 0.2]
    coast = max((distance(relocated, p) for _, p in braking), default=None)
    plan = next((p for p in plans if p[3] >= lock[1]), None)
    new_plan = plan[3] if plan else None
    offset = distance(plan[1], resting[-1][1]) if plan and resting else None
    stopped = [(x, z) for t, x, z in commands if moved + 0.35 < t < lock[1]]
    resumed = next((t for t, x, z in commands if t >= lock[1] and (x or z)), None)
    checks.update(
        moved_during_approach=bool(plans and plans[0][3] < moved
                                   and distance(relocated, finish[1]) >= 0.8),
        stop_command=len(stopped) >= 3 and not any(x or z for x, z in stopped),
        actual_stop=stationary(resting) and resting[-1][0] - resting[0][0] >= 0.15,
        # 0.35 s to block, then v²/(2a), plus one grid cell of margin.
        bounded_braking=coast is not None and coast <= 0.5 * 0.35 + 0.5**2 / 1.6 + 0.05,
        fresh_plan=bool(plan and resting and plan[0] >= lock[0]
                        and valid_plan(plan, resting[-1][1]) and offset <= 0.20),
        resume_after_plan=bool(new_plan and resumed and resumed >= new_plan),
        continued_tracking=all(s == "tracking" for _, s, t in states if t >= lock[1]),
    )
    report.update(displacement_m=distance(before[1], relocated),
                  coast_m=coast, plan_origin_error_m=offset,
                  loss_s=loss - moved, relock_s=lock[1] - moved,
                  replan_s=new_plan - moved if new_plan else None,
                  resume_s=resumed - moved if resumed else None, zero_window_samples=len(stopped))
    return report
