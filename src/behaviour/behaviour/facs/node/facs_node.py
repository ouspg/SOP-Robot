import os
from typing import Any

import yaml
from builtin_interfaces.msg import Duration
from core.util import run_node
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from interface.msg import FacsAU


class ActiveAU:
    """
    Tracks a single AU's current activation state.

    intensity: 0.0 (neutral) to 1.0 (full activation)
    priority:  higher value wins when multiple AUs compete
    """

    def __init__(self, au_id: int, intensity: float, priority: int, duration_ns: int):
        self.au_id = au_id
        self.intensity = intensity
        self.priority = priority
        self.duration_ns = duration_ns


class FACSNode(Node):
    """
    FACS expression manager for i2head.

    Receives Action Unit activations or named expressions,
    blends them additively, and publishes servo positions
    as JointTrajectory to /i2head/joint_commands.

    All AU→servo mappings come from the YAML config file —
    no servo names are hardcoded in this node.
    """

    def __init__(self):
        super().__init__('facs')

        self.declare_parameter('facs_config', '')
        self.declare_parameter('au_topic', '/facs/au')
        self.declare_parameter('expression_topic', '/facs/expression')
        self.declare_parameter('command_topic', '/i2head/joint_commands')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('neutral_after_sec', 3.0)

        config_path = str(self.get_parameter('facs_config').value or '')
        au_topic = str(self.get_parameter('au_topic').value or '/facs/au')
        expr_topic = str(self.get_parameter('expression_topic').value or '/facs/expression')
        cmd_topic = str(self.get_parameter('command_topic').value or '/i2head/joint_commands')
        self.neutral_after_sec = float(self.get_parameter('neutral_after_sec').value or 0.0)

        # AU definitions: au_id → {servo_name: {neutral, activated}}
        self.au_defs: dict[int, dict[str, Any]] = {}
        # Expression definitions: name → {aus: {au_id: intensity}, duration, sequence}
        self.expr_defs: dict[str, dict[str, Any]] = {}
        # Currently active AUs (au_id → ActiveAU)
        self.active_aus: dict[int, ActiveAU] = {}
        # Servos moved from neutral since last neutral reset (servo_name -> neutral angle)
        self._touched_servos: dict[str, float] = {}
        self.last_expression_time = 0.0
        self._neutral_timer = None
        self._seq_timer = None
        self._seq_steps: list[dict[str, Any]] = []
        self._seq_index = 0
        self._seq_name = ''

        self._load_config(config_path)

        self.cmd_pub = self.create_publisher(JointTrajectory, cmd_topic, 10)
        self.create_subscription(FacsAU, au_topic, self.au_callback, 10)
        self.create_subscription(String, expr_topic, self.expression_callback, 10)

        expr_list = ', '.join(sorted(self.expr_defs.keys()))
        self.get_logger().info(
            f'Node [facs] initialized. {len(self.au_defs)} AUs, '
            f'{len(self.expr_defs)} expressions: [{expr_list}]'
        )
        self.get_logger().info(f'  Sub: {au_topic} (interface/msg/FacsAU)')
        self.get_logger().info(f'  Sub: {expr_topic} (std_msgs/String)')
        self.get_logger().info(f'  Pub: {cmd_topic} (trajectory_msgs/JointTrajectory)')

    def _load_config(self, path: str):
        """Load AU and expression definitions from a YAML file."""
        if not path:
            self.get_logger().warn('No facs_config parameter set — no AUs loaded')
            return

        if not os.path.isfile(path):
            self.get_logger().warn(f'FACS config not found: {path}')
            return

        with open(path) as f:
            data = yaml.safe_load(f) or {}

        facs = data.get('facs', {}) if isinstance(data, dict) else {}

        for key, cfg in facs.get('action_units', {}).items():
            if isinstance(key, str) and key.startswith('au_'):
                au_id = int(key[3:])
                self.au_defs[au_id] = cfg

        for name, cfg in facs.get('expressions', {}).items():
            self.expr_defs[name] = cfg

        self.get_logger().info(
            f'Loaded {len(self.au_defs)} AUs, {len(self.expr_defs)} expressions from {path}'
        )

    def _cancel_sequence(self):
        """Cancel any active expression sequence timer."""
        if self._seq_timer is not None:
            self._seq_timer.cancel()
            self._seq_timer = None
        self._seq_steps = []
        self._seq_index = 0
        self._seq_name = ''

    def _cancel_neutral_timer(self):
        """Cancel any pending return-to-neutral timer."""
        if self._neutral_timer is not None:
            self._neutral_timer.cancel()
            self._neutral_timer = None

    def au_callback(self, msg: FacsAU):
        """
        Handle a single AU activation command.

        Intensity 0.0 resets the AU's servos to neutral and removes the AU;
        otherwise it is stored and blended with any other active AUs.
        """
        if msg.au_id not in self.au_defs:
            self.get_logger().warn(f'Unknown AU: {msg.au_id}')
            return

        intensity = max(0.0, min(1.0, float(msg.intensity)))
        self.get_logger().info(
            f'AU {msg.au_id}: intensity={intensity:.2f}, priority={msg.priority}'
        )

        self.active_aus[msg.au_id] = ActiveAU(
            msg.au_id, intensity, int(msg.priority), int(msg.duration_nanosecs)
        )

        self._blend_and_publish()

        if intensity <= 0.0:
            self.active_aus.pop(msg.au_id, None)

    def expression_callback(self, msg: String):
        """
        Handle a named expression (e.g. "smile", "blink").

        Expressions can be static (set of AUs) or sequenced
        (list of timed steps, e.g. blink: close → open).
        """
        name = msg.data.strip().lower()
        if name not in self.expr_defs:
            self.get_logger().warn(f"Unknown expression: '{name}'")
            return

        self._cancel_sequence()
        self.get_logger().info(f'Expression begin: {name}')
        expr = self.expr_defs[name]

        if 'sequence' in expr:
            self._execute_sequence(name, expr['sequence'])
        else:
            self._apply_expression_aus(expr.get('aus', {}), expr.get('duration', 0.3))
            if name == 'neutral':
                self._cancel_neutral_timer()
                self.active_aus.clear()
                self._touched_servos.clear()
            else:
                self._schedule_neutral()
            self.get_logger().info(f'Expression end: {name}')

    def _apply_expression_aus(self, au_map: dict[int, float], duration_sec: float):
        """Clear all active AUs and apply a new set (used by expressions)."""
        prev_touched = dict(self._touched_servos)
        self.active_aus.clear()
        self._touched_servos.clear()
        duration_ns = int(duration_sec * 1e9)
        for au_id, intensity in au_map.items():
            if au_id in self.au_defs:
                clamped = max(0.0, min(1.0, float(intensity)))
                self.active_aus[au_id] = ActiveAU(au_id, clamped, 2, duration_ns)
        self._blend_and_publish(reset_servos=prev_touched)

    def _execute_sequence(self, name: str, steps: list[dict[str, Any]]):
        """Start a multi-step expression sequence (e.g. blink = close + open)."""
        self._cancel_sequence()
        self._seq_name = name
        self._seq_steps = list(steps)
        self._seq_index = 0
        self._execute_seq_step()

    def _execute_seq_step(self):
        """Execute one step of a sequence, schedule the next if any."""
        if self._seq_timer is not None:
            self._seq_timer.cancel()
            self._seq_timer = None

        if self._seq_index >= len(self._seq_steps):
            self.get_logger().info(f'Expression end: {self._seq_name}')
            self._schedule_neutral()
            return

        step = self._seq_steps[self._seq_index]
        dur = float(step.get('duration', 0.15))
        self._apply_expression_aus(step.get('aus', {}), dur)
        self._seq_index += 1

        if self._seq_index < len(self._seq_steps):
            self._seq_timer = self.create_timer(dur + 0.05, self._execute_seq_step)
        else:
            self.get_logger().info(f'Expression end: {self._seq_name}')
            self._schedule_neutral()

    def _blend_and_publish(self, reset_servos: dict[str, float] | None = None):
        """
        Blend all active AUs into servo angles and publish JointTrajectory.

        Blending rules:
        - AUs are grouped by priority; only the highest-priority group is used.
        - Within that group, AU effects are summed additively starting from neutral.
        - Any servos in reset_servos not overridden by active AUs return to neutral.
        """
        blended: dict[str, float] = dict(reset_servos) if reset_servos else {}
        duration_ns = 100_000_000

        if self.active_aus:
            # Group AUs by priority
            priority_groups: dict[int, list[ActiveAU]] = {}
            for au in self.active_aus.values():
                priority_groups.setdefault(au.priority, []).append(au)

            # Only the highest-priority level is expressed
            top_priority = max(priority_groups.keys())
            active_group = priority_groups[top_priority]
            max_dur = max(au.duration_ns for au in active_group)
            if max_dur > 0:
                duration_ns = max_dur

            for au in active_group:
                cfg = self.au_defs.get(au.au_id)
                if not cfg:
                    self.get_logger().info(f'AU config not found for: {au.au_id}')
                    continue
                for srv, scfg in cfg.get('servos', {}).items():
                    neutral = float(scfg.get('neutral', 90.0))
                    activated = float(scfg.get('activated', neutral))
                    if srv not in blended:
                        blended[srv] = neutral
                    blended[srv] += (activated - neutral) * au.intensity
                    if au.intensity > 0.0:
                        self._touched_servos[srv] = neutral

        if not blended:
            return

        msg = JointTrajectory()
        msg.joint_names = list(blended.keys())
        point = JointTrajectoryPoint()
        point.positions = [blended[j] for j in msg.joint_names]
        point.time_from_start = Duration(
            sec=duration_ns // 1_000_000_000,
            nanosec=duration_ns % 1_000_000_000,
        )
        msg.points = [point]
        self.cmd_pub.publish(msg)

    def _schedule_neutral(self):
        """Set a timer to return to neutral expression after a delay."""
        self.last_expression_time = self.get_clock().now().nanoseconds / 1e9
        if self.neutral_after_sec <= 0:
            return
        self._cancel_neutral_timer()
        self._neutral_timer = self.create_timer(self.neutral_after_sec, self._return_to_neutral)

    def _return_to_neutral(self):
        """Clear all AUs and publish neutral pose for all moved servos."""
        self._cancel_neutral_timer()

        reset_servos = dict(self._touched_servos)
        for au in self.active_aus.values():
            au.intensity = 0.0
        self._blend_and_publish(reset_servos=reset_servos)
        self.active_aus.clear()
        self._touched_servos.clear()


def main(args=None):
    run_node(FACSNode)


if __name__ == '__main__':
    main()
