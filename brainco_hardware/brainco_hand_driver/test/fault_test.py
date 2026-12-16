"""The driver under ros2_control against `fake_hand.py`: damaged answers, a hand that goes away, touch.

Needs the built package sourced, a network namespace of its own (it creates `can0`) and the right to
make interfaces, for example a container with `--network none --cap-add NET_ADMIN` and
ROS_LOCALHOST_ONLY=1. Exits with 1 when a check fails.

Usage: fault_test.py [seconds under damaged answers]
"""

import json
import math
import pathlib
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from control_msgs.msg import DynamicJointState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

NAMESPACE = "/hand_left"
INDEX = "left_index_proximal_joint"
JOINTS = [f"left_{name}_joint" for name in (
    "thumb_proximal", "thumb_metacarpal", "index_proximal", "middle_proximal", "ring_proximal", "pinky_proximal")]
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
TOLERANCE = 0.01  # rad
failures = []


def check(name, ok, detail=""):
    print(f"{'ok    ' if ok else 'FAILED'} {name} {detail}", flush=True)
    if not ok:
        failures.append(name)


class FakeHand:
    """The process of `fake_hand.py` on `can0`."""

    def __init__(self):
        script = pathlib.Path(__file__).with_name("fake_hand.py")
        self._process = subprocess.Popen(
            [sys.executable, script, "can0", "126"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self._process.stdout.readline()

    def set(self, **faults):
        self._process.stdin.write(json.dumps(faults) + "\n")
        self._process.stdin.flush()

    def stop(self):
        self._process.kill()
        self._process.wait()


def start_driver():
    """Start ros2_control_node with the package's configuration and its two controllers."""
    config = pathlib.Path(get_package_share_directory("brainco_hand_driver")) / "config"
    links = "".join(
        f'<link name="{j}_link"/><joint name="{j}" type="revolute"><parent link="base"/><child link="{j}_link"/>'
        f'<limit lower="0" upper="1.5" effort="1" velocity="9"/></joint>' for j in JOINTS)
    pathlib.Path("/tmp/hand.xacro").write_text(
        f'<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="hand"><link name="base"/>{links}'
        f'<xacro:include filename="{config}/revo2_left.ros2_control.xacro"/>'
        f'<xacro:revo2_left_ros2_control name="Revo2LeftSystem" '
        f'initial_positions_file="{config}/revo2_left_initial_positions.yaml" '
        f'protocol_config_file="{config}/protocol_canfd_left.yaml"/></robot>')
    description = subprocess.check_output(["xacro", "/tmp/hand.xacro"], text=True)
    parameters = {f"{NAMESPACE}/{node}": value for node, value in yaml.safe_load(
        (config / "revo2_left_controllers.yaml").read_text()).items()}
    parameters[f"{NAMESPACE}/controller_manager"]["ros__parameters"]["robot_description"] = description
    pathlib.Path("/tmp/parameters.yaml").write_text(yaml.dump(parameters, width=10**9))
    bin_dir = pathlib.Path(get_package_prefix("controller_manager")) / "lib" / "controller_manager"
    driver = subprocess.Popen([
        bin_dir / "ros2_control_node", "--ros-args", "-r", f"__ns:={NAMESPACE}", "--params-file", "/tmp/parameters.yaml"])
    for controller in ("joint_state_broadcaster", "left_revo2_hand_position_controller"):
        subprocess.run([
            bin_dir / "spawner", controller, "-c", f"{NAMESPACE}/controller_manager", "-p", "/tmp/parameters.yaml"],
            check=True, timeout=40)
    return driver


class Client:
    """What a user of the hand sees: its states, and its command topic."""

    def __init__(self):
        self.node = rclpy.create_node("fault_test")
        self.times, self.index, self.current, self.touch, self.touch_times = [], math.nan, math.nan, {}, []
        self.node.create_subscription(JointState, f"{NAMESPACE}/joint_states", self._on_joints, qos_profile_sensor_data)
        self.node.create_subscription(
            DynamicJointState, f"{NAMESPACE}/dynamic_joint_states", self._on_dynamic, qos_profile_sensor_data)
        self._commands = self.node.create_publisher(
            Float64MultiArray, f"{NAMESPACE}/left_revo2_hand_position_controller/commands", 1)
        self.node.create_subscription(DynamicJointState, f"{NAMESPACE}/touch", self._on_touch, qos_profile_sensor_data)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_joints(self, message):
        self.times.append(time.monotonic())
        self.index = message.position[message.name.index(INDEX)]

    @staticmethod
    def _by_name(message):
        return {name: dict(zip(values.interface_names, values.values))
                for name, values in zip(message.joint_names, message.interface_values)}

    def _on_dynamic(self, message):
        self.current = self._by_name(message)["left_thumb_metacarpal_joint"]["current"]

    def _on_touch(self, message):
        self.touch = self._by_name(message)
        self.touch_times.append(time.monotonic())

    def command(self, position):
        self._commands.publish(Float64MultiArray(data=[position] * len(JOINTS)))

    def swing(self, name, seconds):
        """Open and close the hand for `seconds` and check that it arrives every time."""
        start, turns, arrived = time.monotonic(), 0, 0
        while time.monotonic() - start < seconds:
            for goal in (1.4, 0.0):
                self.command(goal)
                time.sleep(1.6)
                turns += 1
                arrived += abs(self.index - goal) < TOLERANCE
        times = [t for t in self.times if t >= start]
        gap = max((b - a for a, b in zip(times, times[1:])), default=math.inf)
        check(name, arrived == turns, f"{arrived} of {turns} arrived, longest gap of the states {1000 * gap:.0f} ms")

    def force(self):
        return [round(self.touch[f"left_{finger}_touch"]["normal_force"], 2) for finger in FINGERS]

    def touch_rate(self, seconds):
        """Messages on the touch topic per second, over the next `seconds`."""
        start = time.monotonic()
        time.sleep(seconds)
        return sum(t >= start for t in self.touch_times) / seconds


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    for command in ("link set lo up", "link set lo multicast on", "link add can0 type vcan",
                    "link set can0 mtu 72", "link set can0 up"):
        subprocess.run(["ip", *command.split()], check=True)
    hand = FakeHand()
    driver = start_driver()
    rclpy.init()
    client = Client()
    time.sleep(2)

    client.swing("no faults", 3)
    hand.set(damaged=0.06)
    client.swing("6 % damaged answers", seconds)
    hand.set(damaged=0.24)
    client.swing("24 % damaged answers", seconds)

    hand.set(damaged=0.0)
    client.command(1.0)
    time.sleep(1.5)
    hand.set(silent=True)
    time.sleep(5)
    hand.set(silent=False, moved_to=300)
    time.sleep(5)
    check("fingers stay after the hand came back", abs(client.index - math.radians(30)) < TOLERANCE, f"{client.index:.3f} rad")
    client.swing("commands after the hand came back", 3)

    hand.stop()
    subprocess.run(["ip", "link", "set", "can0", "down"], check=True)
    time.sleep(3)
    subprocess.run(["ip", "link", "set", "can0", "up"], check=True)
    hand = FakeHand()
    time.sleep(5)
    client.swing("after the interface was down", 3)

    check("motor current", abs(client.current + 0.099) < 1e-9, f"{client.current} A")
    check("touch at rest", client.force() == [0.0] * 5, client.force())
    hand.set(press=[843, 697, 685, 427, 327], damaged=0.06)
    time.sleep(1)
    check("touch pressed", client.force() == [8.43, 6.97, 6.85, 4.27, 3.27], client.force())
    rate = client.touch_rate(3)
    check("touch rate under damaged answers", rate > 40, f"{rate:.0f} Hz")
    hand.set(touch_silent=True, damaged=0.0)
    time.sleep(8)
    check("no touch messages when the sensors are silent", client.touch_rate(1) == 0)
    client.swing("fingers without the touch sensors", 3)

    driver.terminate()
    driver.wait(10)
    hand.stop()
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
