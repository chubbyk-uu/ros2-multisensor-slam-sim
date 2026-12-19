"""Exercise the actual ROS velocity relay with a frozen ROS clock, no simulator."""

import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
import rclpy


def main():
    rclpy.init()
    node = rclpy.create_node("gate_test")
    if node.count_subscribers("/cmd_vel") or node.count_publishers("/cmd_vel"):
        raise RuntimeError("use an isolated ROS_DOMAIN_ID; /cmd_vel already in use")
    status = node.create_publisher(
        DiagnosticArray, "/custom_slam_3d/front_end_diagnostics", 1)
    command = node.create_publisher(Twist, "/custom_slam_3d/navigation_cmd_vel", 1)
    received = []
    node.create_subscription(Twist, "/cmd_vel", lambda m: received.append(m.linear.x), 10)
    msg = Twist()
    msg.linear.x = 0.1

    def drive(label, duration):
        received.clear()
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if label:
                status.publish(DiagnosticArray(status=[DiagnosticStatus(
                    name="custom_slam_3d/scan_to_map_front_end",
                    values=[KeyValue(key="localization_state", value=label)])]))
            command.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.03)
            time.sleep(0.02)
        assert received, "no response from gate"
        return received[-5:]

    gate = subprocess.Popen(["ros2", "run", "slam_robot_slam_3d",
                             "localization_velocity_gate", "--ros-args",
                             "-p", "use_sim_time:=true"], start_new_session=True)
    try:
        assert not any(drive(None, 2.0))
        assert all(drive("tracking", 0.5))
        assert not any(drive("lost", 0.5))
        assert all(drive("tracking", 0.5))
        assert not any(drive(None, 1.0))
        print("startup / tracking / lost / recovered / frozen clock: PASS")
    finally:
        import os
        import signal
        os.killpg(gate.pid, signal.SIGINT)
        gate.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
