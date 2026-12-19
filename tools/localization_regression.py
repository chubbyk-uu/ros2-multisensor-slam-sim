#!/usr/bin/env python3
"""Known map, unknown pose: real Gazebo starts, no first-sample alignment."""

import argparse
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import Spin
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
import tf2_ros


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "src/slam_robot_slam_3d/scripts"
stop_group = runpy.run_path(str(SCRIPTS / "exploration_campaign"))["end_process_group"]


def pose(p):
    q = p.orientation
    return (p.position.x, p.position.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))


def error(estimate, truth):
    dx, dy, da = (a - b for a, b in zip(estimate, truth))
    return math.hypot(dx, dy), abs(math.degrees(math.remainder(da, math.tau)))


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def score(samples, truth):
    # Only score estimates with a real, nearby world-frame sample.
    aligned = []
    for t, estimate in samples:
        if not truth:
            break
        when, actual = min(truth, key=lambda pair: abs(pair[0] - t))
        if abs(when - t) <= 0.035:
            aligned.append((t, *error(estimate, actual)))
    tail = [row for row in aligned if row[0] >= aligned[-1][0] - 3.0]
    ok = (len(tail) >= 4 and tail[-1][0] - tail[0][0] >= 2.0
          and all(0 < b[0] - a[0] < 0.8 for a, b in zip(tail, tail[1:]))
          and all(d <= 0.20 and a <= 5.0 for _, d, a in tail))
    return {
        "passed": ok, "samples": len(aligned), "tail_samples": len(tail),
        "position_m": max((d for _, d, _ in tail), default=None),
        "yaw_deg": max((a for _, _, a in tail), default=None),
    }


class Probe(Node):
    def __init__(self):
        super().__init__("localization_score", parameter_overrides=[
            Parameter("use_sim_time", value=True)])
        self.truth = deque(maxlen=4000)
        self.estimates = []
        self.create_subscription(
            Odometry, "/ground_truth/odom",
            lambda msg: self.truth.append((stamp(msg), pose(msg.pose.pose))), 100)

    def spin_until(self, predicate, deadline):
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.04)
            if predicate():
                return True
        return False

    def wait_active(self, node, deadline):
        lifecycle = self.create_client(GetState, f"/{node}/get_state")
        if not self.spin_until(lifecycle.service_is_ready, deadline):
            raise RuntimeError(f"{node} lifecycle unavailable")
        while time.monotonic() < deadline:
            state = lifecycle.call_async(GetState.Request())
            if not self.spin_until(state.done, deadline):
                break
            if state.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            self.spin_until(lambda: False, time.monotonic() + 0.2)
        raise RuntimeError(f"{node} did not activate")

    def amcl(self, deadline):
        scans = []
        self.create_subscription(LaserScan, "/scan", lambda m: scans.append(stamp(m)),
                                 qos_profile_sensor_data)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose",
            lambda m: self.estimates.append((stamp(m), pose(m.pose.pose))), 10)
        service = self.create_client(Empty, "/reinitialize_global_localization")
        pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.wait_active("amcl", deadline)
        if not self.spin_until(lambda: len(scans) >= 10 and service.service_is_ready()
                               and self.count_publishers("/particle_cloud") > 0, deadline):
            raise RuntimeError("no scans or AMCL service")
        # Allow the latched map to reach AMCL before requesting a uniform prior.
        self.spin_until(lambda: False, min(deadline, time.monotonic() + 0.5))
        future = service.call_async(Empty.Request())
        if not self.spin_until(future.done, deadline) or future.result() is None:
            raise RuntimeError("global initialization failed")
        self.estimates.clear()
        start = scans[-1]
        velocity = Twist()
        velocity.angular.z = 0.55
        try:
            while time.monotonic() < deadline and scans[-1] - start < 14:
                pub.publish(velocity)
                self.spin_until(lambda: False, time.monotonic() + 0.08)
        finally:
            pub.publish(Twist())
        self.spin_until(lambda: False, time.monotonic() + 0.4)
        report = score(self.estimates, self.truth)
        if not self.estimates or scans[-1] - self.estimates[-1][0] > 1.5:
            report.update(passed=False, reason="stale or absent AMCL pose")
        return report

    def kidnap(self, target, states, deadline):
        commands = []
        self.create_subscription(
            Twist, "/cmd_vel", lambda m: commands.append(
                (time.monotonic(), abs(m.linear.x) + abs(m.angular.z))), 20)
        spin = ActionClient(self, Spin, "/spin")
        self.wait_active("behavior_server", deadline)
        if not self.spin_until(spin.server_is_ready, deadline):
            raise RuntimeError("Nav2 spin action unavailable")
        goal = Spin.Goal()
        goal.target_yaw = 3.0
        goal.time_allowance.sec = 20
        handle = spin.send_goal_async(goal)
        if not self.spin_until(handle.done, deadline) or not handle.result().accepted:
            raise RuntimeError("Nav2 rejected spin")
        if not self.spin_until(lambda: commands and commands[-1][1] > 0.1 and self.truth,
                               min(deadline, time.monotonic() + 6)):
            raise RuntimeError("no Nav2 motion before teleport")
        before = self.truth[-1][1]
        t0 = time.monotonic()
        yaw = target["yaw"]
        request = ('name: "slam_robot", position: {'
                   f'x: {target["x"]}, y: {target["y"]}, z: 0.03'
                   "}, orientation: {"
                   f"z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}" + "}")
        # Only the simulator receives this request, never the localizer.
        proc = subprocess.Popen([
            "gz", "service", "-s", "/world/slam_world/set_pose",
            "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000", "--req", request],
            stdout=subprocess.PIPE, text=True)
        if not self.spin_until(lambda: error(before, self.truth[-1][1])[0] > 3.0,
                               min(deadline, t0 + 6)):
            proc.kill()
            proc.wait()
            raise RuntimeError("teleport not measured")
        moved = time.monotonic()
        displacement = error(before, self.truth[-1][1])[0]
        if not self.spin_until(lambda: states[-1][1] == "lost", min(deadline, moved + 3)):
            raise RuntimeError("loss not detected")
        lost = time.monotonic()
        handle.result().cancel_goal_async()
        output, _ = proc.communicate(timeout=4)
        if proc.returncode or "true" not in output:
            raise RuntimeError("set_pose failed")
        if not self.spin_until(lambda: states[-1][1] == "tracking", deadline):
            raise RuntimeError("did not reacquire")
        stationary = [v for t, v in commands if moved + 0.35 < t < lost]
        if not stationary or any(stationary):
            raise RuntimeError("no confirmed stop during loss")
        return {
            "displacement_m": displacement, "loss_s": lost - moved,
            "stopped_samples": len(stationary), "recovery_s": time.monotonic() - moved,
        }

    def custom(self, args, deadline):
        start = time.monotonic()
        states = []
        poses = {}
        buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(buffer, self)

        def diagnostic(msg):
            values = {i.key: i.value for s in msg.status for i in s.values}
            states.append((stamp(msg), values["localization_state"]))

        self.create_subscription(DiagnosticArray, "/custom_slam_3d/front_end_diagnostics",
                                 diagnostic, 10)
        self.create_subscription(Odometry, "/custom_slam_3d/laser_odom",
                                 lambda m: poses.update({stamp(m): pose(m.pose.pose)}), 10)
        initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        if args.mode == "manual":
            if not self.spin_until(lambda: states and states[-1][1] == "waiting"
                                   and initial.get_subscription_count(), deadline):
                raise RuntimeError("not waiting for manual pose")
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.pose.pose.orientation.w = 1.
            msg.pose.pose.position.x = 120.0
            initial.publish(msg)
            if not self.spin_until(lambda: states[-1][1] == "lost", deadline):
                raise RuntimeError("wrong pose not rejected")
            # Deliberately rough, supplied by the operator, not ground truth.
            x, y, yaw = args.hint
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            initial.publish(msg)
        if not self.spin_until(lambda: states and states[-1][1] == "tracking", deadline):
            return {"passed": False, "reason": "tracking timeout", "last": states[-1:] or None}
        first_tracking = time.monotonic() - start
        injection = {}
        if args.kidnap:
            if not self.spin_until(lambda: self.truth and states[-1][0] in poses, deadline):
                raise RuntimeError("no pre-teleport estimate")
            d, a = error(poses[states[-1][0]], self.truth[-1][1])
            if d > 0.20 or a > 5:
                raise RuntimeError("wrong initial lock")
            injection = self.kidnap(args.target, states, deadline)
        lock = states[-1][0]
        self.spin_until(lambda: states[-1][0] - lock >= 3.2, deadline)
        samples = [(t, poses[t]) for t, state in states
                   if t >= lock and state == "tracking" and t in poses]
        # Score the transform actually consumed by Nav2, not the prior or
        # the reported spawn. Look up at scan time, not future TF stamp.
        transforms = []
        for t, _ in samples:
            try:
                tr = buffer.lookup_transform(
                    "map", "base_footprint", rclpy.time.Time(seconds=t)).transform
            except tf2_ros.TransformException:
                continue
            p = PoseWithCovarianceStamped().pose.pose
            p.position.x, p.position.y = tr.translation.x, tr.translation.y
            p.orientation = tr.rotation
            transforms.append((t, pose(p)))
        report = score(transforms, self.truth)
        report.update(injection)
        if (not transforms or states[-1][0] - transforms[-1][0] > 0.3
                or any(d > 0.20 or a > 5.0 for d, a in (
                    error(estimate, min(self.truth, key=lambda row: abs(row[0] - t))[1])
                    for t, estimate in samples if self.truth))):
            report.update(passed=False, reason="missing TF or incorrect lock")
        report["states"] = [s for i, (_, s) in enumerate(states)
                            if not i or s != states[i - 1][1]]
        report["first_tracking_wall_s"] = round(first_tracking, 3)
        if any(state != "tracking" for t, state in states if t >= lock):
            report.update(passed=False, reason="unstable tracking")
        return report


def launch_command(args, world, spawn):
    if args.mode != "amcl":
        return [
            "ros2", "launch", "slam_robot_slam_3d", "custom_3d_navigation_simulation.launch.py",
            "gui:=false", "rviz:=false", "mode:=localization", "load_snapshot:=true",
            "save_on_shutdown:=false", f"snapshot_path:={args.snapshot.resolve()}",
            f"initialization:={args.mode}", f"world:={world}",
            *(f"spawn_{key}:={spawn[key]}" for key in ("x", "y", "yaw"))]
    return [
        "ros2", "launch", "slam_robot_bringup", "navigation_simulation.launch.py",
        "gui:=false", "use_rviz:=false", "set_initial_pose:=false",
        f"map:={args.map.resolve()}", f"world:={world}",
        *(f"spawn_{key}:={spawn[key]}" for key in ("x", "y", "yaw"))]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=17731)
    parser.add_argument("--mode", choices=["amcl", "manual", "global"], default="amcl")
    parser.add_argument("--snapshot", type=Path)
    parser.add_argument("--kidnap", action="store_true")
    parser.add_argument("--hint", nargs=3, type=float)
    parser.add_argument("--world", default="slam_world",
                        choices=["structured_loop_3d", "slam_world", "large_warehouse"])
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--case", type=int, help="Debug only: zero-based index in the sample")
    parser.add_argument("--map", type=Path, default=ROOT / "maps/reference/slam_map.yaml")
    args = parser.parse_args()
    if args.runs < 1 or args.seed < 1:
        parser.error("positive runs and seed required")
    if args.case is not None and not 0 <= args.case < args.runs:
        parser.error("case must be in range")
    if args.mode != "amcl" and not args.snapshot:
        parser.error("--snapshot required")
    if args.mode == "manual" and (args.runs != 1 or not args.hint):
        parser.error("manual requires --runs 1 and --hint X Y YAW")
    world = ROOT / f"src/slam_robot_gazebo/worlds/{args.world}.sdf"
    if args.kidnap and (args.runs != 1 or args.mode != "global"):
        parser.error("--kidnap requires --mode global --runs 1")
    sampling = json.loads(subprocess.check_output([
        "ros2", "run", "slam_robot_gazebo", "safe_spawn_sampler", "--world", str(world),
        "--count", str(args.runs + int(args.kidnap)), "--seed", str(args.seed),
        "--minimum-separation", "4" if args.kidnap else "2"], timeout=30))
    if args.kidnap:
        args.target = sampling["poses"][1]
    sampling["world"] = world.name
    args.output.mkdir(parents=True, exist_ok=False)
    results = []
    artifact = args.map if args.mode == "amcl" else args.snapshot
    digest = hashlib.sha256(artifact.read_bytes()).hexdigest()
    report = {
        "mode": args.mode, "sampling": sampling, "artifact_sha256": digest,
        "hint": args.hint, "kidnap": args.kidnap, "case": args.case,
        "world_sha256": hashlib.sha256(world.read_bytes()).hexdigest(),
        "results": results,
    }
    if args.mode == "amcl":
        import yaml
        image = args.map.parent / yaml.safe_load(args.map.read_text())["image"]
        report["image_sha256"] = hashlib.sha256(image.read_bytes()).hexdigest()
    for i, spawn in enumerate(sampling["poses"][:args.runs]):
        if args.case is not None and i != args.case:
            continue
        os.environ["GZ_PARTITION"] = f"relocation_{os.getpid()}_{i}"
        with (args.output / f"run-{i}.log").open("w") as log:
            start = time.monotonic()
            proc = subprocess.Popen(launch_command(args, world, spawn), stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
            try:
                rclpy.init()
                probe = Probe()
                try:
                    result = (probe.amcl(start + 60) if args.mode == "amcl"
                              else probe.custom(args, start + 60))
                except RuntimeError as exc:
                    result = {"passed": False, "reason": str(exc)}
                result["wall_s"] = round(time.monotonic() - start, 2)
                if proc.poll() is not None or result["wall_s"] > 60:
                    result.update(passed=False, reason="launch exited or timed out")
                probe.destroy_node()
            finally:
                rclpy.try_shutdown()
                stop_group(proc, proc.pid, 5)
        if hashlib.sha256(artifact.read_bytes()).hexdigest() != digest:
            result.update(passed=False, reason="modified map")
        results.append(result)
        print(i, result, flush=True)
        (args.output / "results.json").write_text(json.dumps(report, indent=2) + "\n")
    expected = args.runs if args.case is None else 1
    return int(len(results) != expected or not all(r["passed"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
