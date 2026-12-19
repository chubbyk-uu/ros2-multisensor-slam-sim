#!/usr/bin/env python3
"""Build and reload real maps for a symmetric-room localization challenge."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from localization_regression import error, pose, Probe, ROOT, score, stamp, stop_group
from nav_msgs.msg import Odometry
import rclpy
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import tf2_ros


WORLD = ROOT / "src/slam_robot_gazebo/worlds/twin_rooms.sdf"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare_world(output, symmetric):
    if not symmetric:
        return WORLD
    tree = ET.parse(WORLD)
    model = tree.find("world/model[@name='rooms']")
    model.remove(model.find("link[@name='landmark']"))
    world = output / "symmetric.sdf"
    tree.write(world)
    return world


class RoomProbe(Probe):
    def __init__(self):
        super().__init__()
        self.observations = []
        self.transforms = []
        self.commands = []
        self.searches = {}
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.create_subscription(DiagnosticArray, "/custom_slam_3d/front_end_diagnostics",
                                 self.diagnostic, 50)
        self.create_subscription(
            Odometry, "/custom_slam_3d/laser_odom",
            lambda m: self.estimates.append((stamp(m), pose(m.pose.pose))), 50)
        self.create_subscription(
            TFMessage, "/tf", lambda msg: self.transforms.extend(
                t for t in msg.transforms if t.header.frame_id == "map"
                and t.child_frame_id == "odom"), 100)
        self.create_subscription(
            Twist, "/cmd_vel", lambda m: self.commands.append(
                (time.monotonic(), abs(m.linear.x) + abs(m.angular.z))), 50)

    def diagnostic(self, msg):
        values = {i.key: i.value for s in msg.status for i in s.values}
        self.observations.append((stamp(msg), values.get("localization_state"),
                                  int(values["global_keyframes"])))
        count = int(values.get("global_search_count", 0))
        if count and count not in self.searches:
            self.searches[count] = {
                "result": values["global_search_result"],
                "best": float(values["global_search_best_score"]),
                "next": float(values["global_search_alternate_score"]),
                "separation_m": float(values.get("global_search_separation_m", 0)),
            }

    def require(self, predicate, timeout, reason):
        if not self.spin_until(predicate, time.monotonic() + timeout):
            raise RuntimeError(reason)

    def challenge_gate(self):
        # Only on the isolated simulator domain, with Nav2 autostart disabled.
        # Publish upstream of the gate, never on the robot command topic.
        command = self.create_publisher(Twist, "/custom_slam_3d/navigation_cmd_vel", 1)
        self.require(command.get_subscription_count, 3, "gate input not connected")
        if command.get_subscription_count() != 1 or self.count_publishers("/cmd_vel") != 1:
            raise RuntimeError("expected only the localization gate")
        start = len(self.commands)
        origin = self.truth[-1]
        msg = Twist()
        msg.linear.x = 0.1
        try:
            for _ in range(12):
                command.publish(msg)
                self.spin_until(lambda: False, time.monotonic() + 0.05)
        finally:
            command.publish(Twist())
        self.spin_until(lambda: False, time.monotonic() + 0.2)
        window = self.commands[start:]
        if len(window) < 10 or any(v != 0 for _, v in window):
            raise RuntimeError("gate allowed motion or stopped responding")
        if self.truth[-1][0] - origin[0] < 0.3 or any(
                error(p, origin[1])[0] > 0.01 for t, p in self.truth if t >= origin[0]):
            raise RuntimeError("robot moved or simulation stalled during ambiguity")
        return len(window)

    def localize(self, symmetric, spawn):
        self.require(lambda: self.truth and self.observations, 25, "no observations")
        d, a = error(self.truth[-1][1], spawn)
        if d > 0.1 or a > 2.:
            raise RuntimeError("wrong spawn")
        report = {}
        if symmetric:
            self.require(lambda: len(self.searches) >= 2 or self.estimates or self.transforms,
                         15, "no repeated global search")
            if self.estimates or self.transforms:
                raise RuntimeError("premature localization")
            report["gate_samples"] = self.challenge_gate()
            self.require(lambda: len(self.searches) >= 4 or self.estimates or self.transforms,
                         15, "no repeat search after gate challenge")
            if self.estimates or self.transforms or any(
                    state != "searching" for _, state, _ in self.observations):
                raise RuntimeError("accepted an ambiguous pose")
            gaps = [b[0] - a[0] for a, b in zip(self.commands, self.commands[1:])]
            if (len(self.commands) < 50 or any(v for _, v in self.commands)
                    or max(gaps) > 0.5 or time.monotonic() - self.commands[-1][0] > 0.5):
                raise RuntimeError("zero velocity output missing or interrupted")
            if not all(r["result"] == "ambiguous" and r["separation_m"] > 7
                       and r["next"] >= 0.65 and r["best"] - r["next"] < 0.06
                       for r in self.searches.values()):
                raise RuntimeError("two competing rooms not observed")
            report.update(held_scans=len(self.observations), zero_commands=len(self.commands))
            # This is an explicitly separate phase: operator supplies the room
            # centre and a rough heading, never the simulator's measured pose.
            initial = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
            self.require(initial.get_subscription_count, 4, "manual pose subscriber missing")
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            east = spawn[0] > 4
            msg.pose.pose.position.x = 8. if east else 0.
            yaw = 0.35 - (math.pi if east else 0.)
            msg.pose.pose.orientation.z = math.sin(yaw / 2)
            msg.pose.pose.orientation.w = math.cos(yaw / 2)
            if self.estimates or self.transforms or any(v for _, v in self.commands):
                raise RuntimeError("unexpected localization or motion before operator hint")
            initial.publish(msg)
        self.require(lambda: self.estimates and self.transforms, 20, "no validated pose")
        self.require(lambda: self.estimates[-1][0] - self.estimates[0][0] >= 3.2,
                     8, "tracking interrupted")
        if not symmetric and not any(s["result"] == "candidate" for s in self.searches.values()):
            raise RuntimeError("no global candidate")
        report.update(score(self.estimates, self.truth))
        transforms = self.map_poses(self.buffer, self.estimates)
        report["map_tf"] = score(transforms, self.truth)
        if not report["map_tf"]["passed"] or self.estimates[-1][0] - transforms[-1][0] > 0.3:
            report.update(passed=False, reason="missing, stale or incorrect map TF")
        if any(d > 0.2 or a > 5.0 for d, a in
               (error(p, self.truth[-1][1]) for _, p in self.estimates)):
            report.update(passed=False, reason="incorrect pose during tracking")
        return report

    def build(self):
        drive = self.create_publisher(Twist, "/cmd_vel", 5)
        save = self.create_client(Trigger, "/scan_to_map_odometry_3d/save_snapshot")
        self.require(lambda: self.estimates and self.observations and self.truth
                     and drive.get_subscription_count() and save.service_is_ready(),
                     30, "mapping not ready")
        # Straight pass through both rooms. Control by estimated motion, not world truth.
        velocity = Twist()
        velocity.linear.x = 0.4
        deadline = time.monotonic() + 35
        try:
            while self.estimates[-1][1][0] < 7.9:
                if time.monotonic() >= deadline or self.truth[-1][1][0] > 8.5:
                    raise RuntimeError("mapping pass missed the second room")
                drive.publish(velocity)
                self.spin_until(lambda: False, time.monotonic() + 0.05)
        finally:
            for _ in range(5):
                drive.publish(Twist())
                self.spin_until(lambda: False, time.monotonic() + 0.05)
        self.spin_until(lambda: False, time.monotonic() + 1.)
        position = self.truth[-1][1]
        drift, yaw = error(self.estimates[-1][1], position)
        count = self.observations[-1][2]
        if (count < 25 or error(position, (8., 0., 0.))[0] > 0.25 or drift > 0.1 or yaw > 2):
            raise RuntimeError(f"bad map: {position}, {drift=}, {yaw=}, {count=}")
        request = save.call_async(Trigger.Request())
        self.require(request.done, 10, "snapshot timeout")
        if not request.result().success:
            raise RuntimeError(request.result().message)
        return {"passed": True, "keyframes": count, "end_error_m": drift, "end_yaw_deg": yaw}


def run(output, world, case, spawn=None, symmetric=False):
    snapshot = output / "rooms.snapshot"
    mapping = spawn is None
    args = ["ros2", "launch", "slam_robot_slam_3d", "custom_3d_navigation_simulation.launch.py",
            "gui:=false", "rviz:=false", f"world:={world}", "save_on_shutdown:=false",
            "nav2_autostart:=false", f"snapshot_path:={snapshot}"]
    if not mapping:
        args += ["mode:=localization", "load_snapshot:=true", "initialization:=global",
                 f"spawn_x:={spawn[0]}", f"spawn_y:={spawn[1]}", f"spawn_yaw:={spawn[2]}"]
    os.environ["GZ_PARTITION"] = f"twin_{os.getpid()}_{case}"
    with (output / f"{case}.log").open("w") as log:
        launch = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        try:
            rclpy.init()
            probe = RoomProbe()
            try:
                result = probe.build() if mapping else probe.localize(symmetric, spawn)
                if launch.poll() is not None:
                    raise RuntimeError("launch exited during measurement")
            except RuntimeError as exc:
                result = {"passed": False, "reason": str(exc)}
            if not mapping:
                result.update(spawn=spawn, searches=list(probe.searches.values()))
            probe.destroy_node()
        finally:
            rclpy.try_shutdown()
            stop_group(launch, launch.pid, 5)
    print(case, result, flush=True)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--symmetric", action="store_true")
    args = parser.parse_args()
    if int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 0:
        parser.error("use an isolated non-default ROS_DOMAIN_ID")
    rclpy.init()
    check = rclpy.create_node("twin_room_domain_check")
    try:
        time.sleep(0.7)
        for topic in ("/clock", "/cmd_vel", "/custom_slam_3d/navigation_cmd_vel"):
            if check.count_publishers(topic) or check.count_subscribers(topic):
                parser.error(f"ROS domain already in use: {topic}")
    finally:
        check.destroy_node()
        rclpy.try_shutdown()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    world = prepare_world(output, args.symmetric)
    report = {"symmetric": args.symmetric, "world_sha256": digest(world)}
    report["mapping"] = run(output, world, "mapping")
    if report["mapping"]["passed"]:
        snapshot = output / "rooms.snapshot"
        report["snapshot_sha256"] = digest(snapshot)
        for case, spawn in [("west", (0.25, 0.15, 0.45)), ("east", (7.75, -0.15, 0.45 - math.pi))]:
            report[case] = run(output, world, case, spawn, args.symmetric)
            if digest(snapshot) != report["snapshot_sha256"]:
                report[case].update(passed=False, reason="modified snapshot")
    (output / "results.json").write_text(json.dumps(report, indent=2) + "\n")
    return int(not all(report.get(key, {}).get("passed") for key in ("mapping", "west", "east")))


if __name__ == "__main__":
    raise SystemExit(main())
