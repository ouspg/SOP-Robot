"""
i2head_bridge_node.py

Data-driven ROS2-to-Arduino serial bridge for InMoov i2Head PCA9685 servo control.

Loads ALL servo parameters from a YAML module definition file and sends
them to the Arduino firmware at startup. Firmware stays completely generic.

Usage:
  ros2 run inmoov_i2 i2head_bridge --ros-args \
    -p serial_port:=/dev/ttyACM0 \
    -p joint_config:=config/i2head.yaml
"""

import os
import time
from pathlib import Path
from typing import Any

import serial
import yaml
from core.util import run_node
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

DEFAULT_JOINT_CONFIG = str(Path(__file__).resolve().parent.parent / 'config' / 'i2head.yaml')


class I2HeadBridgeNode(Node):
    """
    Bridges JointTrajectory commands to Arduino over serial.
    All servo configuration comes from YAML - no hardcoded values.
    """

    def __init__(self):
        super().__init__('i2head_bridge')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('joint_config', DEFAULT_JOINT_CONFIG)
        self.declare_parameter('topic_name', '/i2head/joint_commands')
        self.declare_parameter('feedback_topic', '/i2head/feedback')
        self.declare_parameter('pwm_frequency', 50)

        serial_port = str(self.get_parameter('serial_port').value or '')
        baud_rate = int(self.get_parameter('baud_rate').value or 115200)
        config_path = str(self.get_parameter('joint_config').value or '')
        topic_name = str(self.get_parameter('topic_name').value or '/i2head/joint_commands')
        feedback_topic = str(self.get_parameter('feedback_topic').value or '/i2head/feedback')

        # --- Load full servo configuration from YAML ---
        self.servos: dict[str, dict[str, Any]] = {}  # joint_name -> servo config dict
        self.joint_map: dict[str, int] = {}  # joint_name -> channel
        self._last_sent_angle: dict[int, int] = {}  # channel -> last commanded degree
        self.num_channels = 0

        if config_path and os.path.isfile(config_path):
            with open(config_path) as f:
                config = yaml.safe_load(f)
            if isinstance(config, dict) and isinstance(config.get('servos'), dict):
                for joint_name, cfg in config['servos'].items():
                    self.servos[joint_name] = cfg
                    ch = int(cfg['channel'])
                    self.joint_map[joint_name] = ch
                    if ch >= self.num_channels:
                        self.num_channels = ch + 1
            self.get_logger().info(f'Loaded {len(self.servos)} joints from {config_path}')
        elif config_path:
            self.get_logger().warn(f'Joint config file not found: {config_path}')
        else:
            self.get_logger().warn('No joint config file specified. Use joint_config parameter.')

        # --- Serial connection ---
        self.serial: serial.Serial | None = None
        if serial_port:
            try:
                self.serial = serial.Serial(serial_port, baud_rate, timeout=2)
                self.get_logger().info(f'Serial port {serial_port} opened at {baud_rate} baud')
                time.sleep(2)  # Wait for Arduino reset

                self._wait_for_home_ok()
                self._flush_serial()
                self._send_config_to_arduino()
            except serial.SerialException as e:
                self.get_logger().error(f'Failed to open serial port {serial_port}: {e}')
                self.serial = None
        else:
            self.get_logger().warn('No serial port specified. Run with serial_port:=/dev/ttyACM0')

        # --- Publisher (feedback) ---
        self.feedback_pub = self.create_publisher(String, feedback_topic, 10)

        # --- Subscriber (joint commands) ---
        self.sub = self.create_subscription(
            JointTrajectory, topic_name, self.joint_command_callback, 10
        )
        self.get_logger().info(f'Subscribed to {topic_name}')
        self.get_logger().info(f'  Sub: {topic_name} (trajectory_msgs/JointTrajectory)')
        self.get_logger().info(f'  Pub: {feedback_topic} (std_msgs/String)')

    def _read_line(self) -> str:
        """Read a single stripped text line from Arduino."""
        if self.serial is None:
            return ''
        return self.serial.readline().decode(errors='replace').strip()

    def _wait_for_home_ok(self, max_lines: int = 20) -> bool:
        """Wait for Arduino startup/HOME sequence to finish with HOME_OK."""
        if self.serial is None:
            return False
        for _ in range(max_lines):
            feedback = self._read_line()
            if not feedback:
                self.get_logger().warn('Timed out waiting for Arduino HOME_OK; continuing.')
                return False
            self.get_logger().info(f'Arduino: {feedback}')
            if feedback == 'HOME_OK':
                return True
        self.get_logger().warn('Did not receive HOME_OK within expected lines.')
        return False

    def _flush_serial(self):
        """Read and discard any startup messages from Arduino."""
        if self.serial is None:
            return
        while self.serial.in_waiting:
            line = self._read_line()
            self.get_logger().info(f'Arduino: {line}')

    def _send_config_to_arduino(self):
        """
        Send every servo's full configuration to Arduino.
        Firmware stores these in runtime arrays - no hardcoded limits.
        """
        if self.serial is None:
            return
        if not self.servos:
            self.get_logger().warn('No servos configured; skipping CFG upload to Arduino.')
            return

        sent = 0
        for joint_name, cfg in self.servos.items():
            ch = cfg['channel']
            pulse_min = cfg.get('pulse_min', 500)
            pulse_max = cfg.get('pulse_max', 2500)
            angle_min = cfg.get('angle_min', 0)
            angle_max = cfg.get('angle_max', 180)
            home = cfg.get('home', 90)
            rev = 1 if cfg.get('reversed', False) else 0

            cmd = f'CFG:{ch}:{pulse_min}:{pulse_max}:{angle_min}:{angle_max}:{home}:{rev}\n'
            self.serial.write(cmd.encode())
            resp = self._read_line()
            self.get_logger().debug(f'  {joint_name} ({cmd.strip()}) -> {resp}')
            sent += 1

        self.serial.write(b'CFG_DONE\n')
        resp = self._read_line()
        self.get_logger().info(f'Config done: {resp}')

        # Move to home (firmware prints "Setting servos to HOME" then "HOME_OK")
        self.serial.write(b'HOME\n')
        self._wait_for_home_ok()
        self._last_sent_angle = {
            int(cfg['channel']): round(float(cfg.get('home', 90))) for cfg in self.servos.values()
        }

        self.get_logger().info(f'Configured {sent} servos on Arduino')

    def joint_command_callback(self, msg: JointTrajectory):
        """Convert JointTrajectory to channel:angle commands using YAML config."""
        if self.serial is None:
            return
        points = list(msg.points)
        if not points:
            return

        positions = list(points[0].positions)
        pairs: list[str] = []
        summary_parts: list[str] = []
        pending_angles: dict[int, int] = {}
        for i, joint_name in enumerate(msg.joint_names):
            cfg = self.servos.get(joint_name)
            if cfg is None:
                self.get_logger().warn(f'Unknown joint: {joint_name}, skipping')
                continue

            ch = cfg['channel']
            angle = positions[i] if i < len(positions) else 0.0
            angle_deg = round(angle)
            if self._last_sent_angle.get(ch) == angle_deg:
                continue

            pending_angles[ch] = angle_deg
            pairs.append(f'{ch}:{angle_deg}')
            summary_parts.append(f'{joint_name}={angle_deg}°')

        if not pairs:
            return

        cmd = ','.join(pairs) + '\n'
        joint_summary = ', '.join(summary_parts)
        self.get_logger().info(f'Bridge command: {joint_summary}')

        try:
            self.serial.write(cmd.encode())
            feedback = self._read_line()
            self._last_sent_angle.update(pending_angles)
            if feedback:
                fb_msg = String()
                fb_msg.data = feedback
                self.feedback_pub.publish(fb_msg)
        except serial.SerialException as e:
            self.get_logger().error(f'Serial error: {e}')

    def destroy_node(self):
        if self.serial and self.serial.is_open:
            self.serial.close()
        super().destroy_node()


def main(args=None):
    run_node(I2HeadBridgeNode)


if __name__ == '__main__':
    main()
