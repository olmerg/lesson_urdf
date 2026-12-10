# Copyright 2026 Olmer Garcia-Bedoya
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINT_NAMES = ('joint_1', 'joint_2', 'joint_3')


def default_scene() -> Path:
    package_dir = Path(get_package_share_directory('lesson_urdf'))
    return package_dir / 'mujoco' / 'scenes' / 'arm_scene.xml'


class MujocoRosBridge(Node):
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        super().__init__('mujoco_ros_bridge')
        self.model = model
        self.data = data
        self.joint_ids = [
            model.joint(name).id for name in JOINT_NAMES
        ]
        self.qpos_addresses = [
            model.jnt_qposadr[joint_id] for joint_id in self.joint_ids
        ]
        self.qvel_addresses = [
            model.jnt_dofadr[joint_id] for joint_id in self.joint_ids
        ]
        self.actuator_ids = [
            model.actuator(f'{name}_position').id for name in JOINT_NAMES
        ]
        self.state_publisher = self.create_publisher(
            JointState, '/joint_states', 10
        )
        self.command_subscription = self.create_subscription(
            JointState, '/joint_commands', self.apply_command, 10
        )
        self.get_logger().info(
            'MuJoCo bridge ready: /joint_states and /joint_commands'
        )

    def apply_command(self, message: JointState) -> None:
        if len(message.position) != len(message.name) and message.name:
            self.get_logger().error(
                'JointState command must contain one position per joint name'
            )
            return

        if message.name:
            positions = {
                name: position
                for name, position in zip(message.name, message.position)
            }
            unknown_joints = sorted(set(positions) - set(JOINT_NAMES))
            if unknown_joints:
                self.get_logger().error(
                    f'Unknown command joints: {unknown_joints}'
                )
                return
            values = [positions.get(name) for name in JOINT_NAMES]
            if any(value is None for value in values):
                self.get_logger().error(
                    'Command must include all three joints'
                )
                return
        else:
            values = list(message.position)
            if len(values) != len(JOINT_NAMES):
                self.get_logger().error(
                    'Positional command must contain exactly three positions'
                )
                return

        for actuator_id, value in zip(self.actuator_ids, values):
            minimum = self.model.actuator_ctrlrange[actuator_id, 0]
            maximum = self.model.actuator_ctrlrange[actuator_id, 1]
            self.data.ctrl[actuator_id] = max(
                minimum, min(maximum, float(value))
            )

    def publish_state(self) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINT_NAMES)
        message.position = [
            float(self.data.qpos[address]) for address in self.qpos_addresses
        ]
        message.velocity = [
            float(self.data.qvel[address]) for address in self.qvel_addresses
        ]
        self.state_publisher.publish(message)


def parse_arguments():
    parser = argparse.ArgumentParser(
        description='Bridge a MuJoCo planar arm to ROS 2.'
    )
    parser.add_argument('--model', type=Path, default=default_scene())
    parser.add_argument('--headless', action='store_true')
    parser.add_argument(
        '--state-rate',
        type=float,
        default=50.0,
        help='JointState publication frequency in hertz.',
    )
    arguments, ros_arguments = parser.parse_known_args()
    return arguments, ros_arguments


def run_bridge(arguments, ros_arguments) -> None:
    if not arguments.model.is_file():
        raise SystemExit(f'MJCF model not found: {arguments.model}')
    if arguments.state_rate <= 0.0:
        raise SystemExit('--state-rate must be positive')

    model = mujoco.MjModel.from_xml_path(str(arguments.model.resolve()))
    data = mujoco.MjData(model)
    rclpy.init(args=ros_arguments)
    bridge = MujocoRosBridge(model, data)
    state_period = 1.0 / arguments.state_rate
    next_state_at = time.monotonic()

    try:
        if arguments.headless:
            while rclpy.ok():
                step_started = time.monotonic()
                rclpy.spin_once(bridge, timeout_sec=0.0)
                mujoco.mj_step(model, data)
                if time.monotonic() >= next_state_at:
                    bridge.publish_state()
                    next_state_at += state_period
                remaining = model.opt.timestep - (
                    time.monotonic() - step_started
                )
                if remaining > 0.0:
                    time.sleep(remaining)
        else:
            with mujoco.viewer.launch_passive(model, data) as viewer:
                while rclpy.ok() and viewer.is_running():
                    step_started = time.monotonic()
                    rclpy.spin_once(bridge, timeout_sec=0.0)
                    mujoco.mj_step(model, data)
                    if time.monotonic() >= next_state_at:
                        bridge.publish_state()
                        next_state_at += state_period
                    viewer.sync()
                    remaining = model.opt.timestep - (
                        time.monotonic() - step_started
                    )
                    if remaining > 0.0:
                        time.sleep(remaining)
    finally:
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> None:
    arguments, ros_arguments = parse_arguments()
    run_bridge(arguments, ros_arguments)


if __name__ == '__main__':
    main()
