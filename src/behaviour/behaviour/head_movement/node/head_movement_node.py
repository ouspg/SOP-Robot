import math
import random
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from core.util import run_node
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from face_tracker_msgs.msg import Faces
from interface.msg import HeadMovementGoal


class HeadMovementNode(Node):
    """
    Arbitrates prioritized head/eye movement goals and gesture commands.

    Converts relative angular errors from `/head_move_goal` into clamped joint
    targets and dispatches trajectories to:
    - i2Head bridge (`/i2head/joint_commands`, degrees) when `i2head_enabled` is True
    - ros2_control `FollowJointTrajectory` action servers when available

    When no faces have been detected for `idle_face_timeout` seconds, a timer
    generates random idle head/eye movements at the lowest priority (similar to
    the old face_tracker_movement node's idle behaviour).
    """

    NO_ACTIVE_PRIORITY = 0

    def __init__(self):
        super().__init__('head_movement')

        # Priority levels (from behaviour README)
        self.declare_parameter('priority_idle', 1)
        self.declare_parameter('priority_face_track', 2)
        self.declare_parameter('priority_gesture', 3)

        # Camera-angle-to-servo coefficients (from behaviour README)
        self.declare_parameter('coeff_head_pan', -1.04387)
        self.declare_parameter('coeff_head_pitch', -2.67659)
        self.declare_parameter('coeff_eye_horizontal', -2.67659)
        self.declare_parameter('coeff_eye_vertical', 4.01489)

        # Joint limits in radians (from behaviour README)
        self.declare_parameter('head_pan_min_rad', -0.7)
        self.declare_parameter('head_pan_max_rad', 0.7)
        self.declare_parameter('head_pitch_min_rad', -0.3)
        self.declare_parameter('head_pitch_max_rad', 0.3)
        self.declare_parameter('eye_h_min_rad', -0.2)
        self.declare_parameter('eye_h_max_rad', 0.2)
        self.declare_parameter('eye_v_min_rad', -0.15)
        self.declare_parameter('eye_v_max_rad', 0.15)

        # ros2_control joint names & trajectory timing (from behaviour README)
        self.declare_parameter('head_joint_names', ['head_pan_joint', 'head_pitch_joint'])
        self.declare_parameter('eye_joint_names', ['eye_horizontal_joint', 'eye_vertical_joint'])
        self.declare_parameter('default_trajectory_duration', 0.3)

        # i2Head bridge output configuration (degrees)
        self.declare_parameter('i2head_enabled', True)
        self.declare_parameter('i2head_eyes_enabled', True)
        self.declare_parameter('i2head_joint_commands_topic', '/i2head/joint_commands')
        self.declare_parameter('i2head_head_pan_joint', 'head_pan')
        self.declare_parameter('i2head_head_pan_home_deg', 90.0)
        self.declare_parameter('i2head_head_pan_min_deg', 60.0)
        self.declare_parameter('i2head_head_pan_max_deg', 120.0)
        self.declare_parameter('i2head_eye_left_h_joint', 'left_eye_horizontal')
        self.declare_parameter('i2head_eye_left_v_joint', 'left_eye_vertical')
        self.declare_parameter('i2head_eye_right_h_joint', 'right_eye_horizontal')
        self.declare_parameter('i2head_eye_right_v_joint', 'right_eye_vertical')
        self.declare_parameter('i2head_eye_h_home_deg', 90.0)
        self.declare_parameter('i2head_eye_h_min_deg', 40.0)
        self.declare_parameter('i2head_eye_h_max_deg', 140.0)
        self.declare_parameter('i2head_eye_v_home_deg', 90.0)
        self.declare_parameter('i2head_eye_v_min_deg', 50.0)
        self.declare_parameter('i2head_eye_v_max_deg', 130.0)

        # Gesture command subscription toggle (can be disabled when HeadGestureNode handles it)
        self.declare_parameter('enable_gesture_commands', True)

        # Idle movement (similar to face_tracker_movement idle behaviour)
        self.declare_parameter('enable_idle_movement', True)
        self.declare_parameter('idle_check_interval', 5.0)
        self.declare_parameter('idle_face_timeout', 2.0)
        self.declare_parameter('idle_full_pan_movement_time', 4.0)
        self.declare_parameter('idle_min_movement_time', 0.75)
        self.declare_parameter('idle_delay_min', 0.5)
        self.declare_parameter('idle_delay_max', 1.5)

        self.priority_idle = self._get_int_param('priority_idle', 1)
        self.priority_face_track = self._get_int_param('priority_face_track', 2)
        self.priority_gesture = self._get_int_param('priority_gesture', 3)

        self.coeff_head_pan = self._get_float_param('coeff_head_pan', -1.04387)
        self.coeff_head_pitch = self._get_float_param('coeff_head_pitch', -2.67659)
        self.coeff_eye_horizontal = self._get_float_param('coeff_eye_horizontal', -2.67659)
        self.coeff_eye_vertical = self._get_float_param('coeff_eye_vertical', 4.01489)

        self.head_pan_min_rad = self._get_float_param('head_pan_min_rad', -0.7)
        self.head_pan_max_rad = self._get_float_param('head_pan_max_rad', 0.7)
        self.head_pitch_min_rad = self._get_float_param('head_pitch_min_rad', -0.3)
        self.head_pitch_max_rad = self._get_float_param('head_pitch_max_rad', 0.3)
        self.eye_h_min_rad = self._get_float_param('eye_h_min_rad', -0.2)
        self.eye_h_max_rad = self._get_float_param('eye_h_max_rad', 0.2)
        self.eye_v_min_rad = self._get_float_param('eye_v_min_rad', -0.15)
        self.eye_v_max_rad = self._get_float_param('eye_v_max_rad', 0.15)

        self.head_joint_names = self._get_str_list_param(
            'head_joint_names', ['head_pan_joint', 'head_pitch_joint']
        )
        self.eye_joint_names = self._get_str_list_param(
            'eye_joint_names', ['eye_horizontal_joint', 'eye_vertical_joint']
        )
        self.default_trajectory_duration = self._get_float_param(
            'default_trajectory_duration', 0.3
        )

        self.i2head_enabled = self._get_bool_param('i2head_enabled', True)
        self.i2head_eyes_enabled = self._get_bool_param('i2head_eyes_enabled', True)
        self.i2head_topic = self._get_str_param(
            'i2head_joint_commands_topic', '/i2head/joint_commands'
        )
        self.i2head_head_pan_joint = self._get_str_param('i2head_head_pan_joint', 'head_pan')
        self.i2head_head_pan_home_deg = self._get_float_param('i2head_head_pan_home_deg', 90.0)
        self.i2head_head_pan_min_deg = self._get_float_param('i2head_head_pan_min_deg', 60.0)
        self.i2head_head_pan_max_deg = self._get_float_param('i2head_head_pan_max_deg', 120.0)
        self.i2head_eye_left_h_joint = self._get_str_param(
            'i2head_eye_left_h_joint', 'left_eye_horizontal'
        )
        self.i2head_eye_left_v_joint = self._get_str_param(
            'i2head_eye_left_v_joint', 'left_eye_vertical'
        )
        self.i2head_eye_right_h_joint = self._get_str_param(
            'i2head_eye_right_h_joint', 'right_eye_horizontal'
        )
        self.i2head_eye_right_v_joint = self._get_str_param(
            'i2head_eye_right_v_joint', 'right_eye_vertical'
        )
        self.i2head_eye_h_home_deg = self._get_float_param('i2head_eye_h_home_deg', 90.0)
        self.i2head_eye_h_min_deg = self._get_float_param('i2head_eye_h_min_deg', 40.0)
        self.i2head_eye_h_max_deg = self._get_float_param('i2head_eye_h_max_deg', 140.0)
        self.i2head_eye_v_home_deg = self._get_float_param('i2head_eye_v_home_deg', 90.0)
        self.i2head_eye_v_min_deg = self._get_float_param('i2head_eye_v_min_deg', 50.0)
        self.i2head_eye_v_max_deg = self._get_float_param('i2head_eye_v_max_deg', 130.0)
        self.enable_gesture_commands = self._get_bool_param('enable_gesture_commands', True)

        self.enable_idle_movement = self._get_bool_param('enable_idle_movement', True)
        self.idle_check_interval = self._get_float_param('idle_check_interval', 5.0)
        self.idle_face_timeout = self._get_float_param('idle_face_timeout', 2.0)
        self.idle_full_pan_movement_time = self._get_float_param(
            'idle_full_pan_movement_time', 4.0
        )
        self.idle_min_movement_time = self._get_float_param('idle_min_movement_time', 0.75)
        self.idle_delay_min = self._get_float_param('idle_delay_min', 0.5)
        self.idle_delay_max = self._get_float_param('idle_delay_max', 1.5)

        # Current joint positions in radians (0.0 corresponds to home/center)
        self.head_pan_rad = 0.0
        self.head_pitch_rad = 0.0
        self.eye_h_rad = 0.0
        self.eye_v_rad = 0.0
        self._has_head_controller_state = False
        self._has_eyes_controller_state = False

        # Priority arbitration state
        self.active_priority = self.NO_ACTIVE_PRIORITY
        self._priority_expiry: float | None = None

        # Idle movement state
        self._last_face_time: float | None = None
        self._idling = False

        # Action clients for ros2_control head & eye controllers
        self.head_action_client = ActionClient(
            self, FollowJointTrajectory, '/head_controller/follow_joint_trajectory'
        )
        self.eyes_action_client = ActionClient(
            self, FollowJointTrajectory, '/eyes_controller/follow_joint_trajectory'
        )

        # Direct JointTrajectory publisher for i2Head bridge
        self.i2head_pub = (
            self.create_publisher(JointTrajectory, self.i2head_topic, 10)
            if self.i2head_enabled
            else None
        )

        # Subscriptions
        self.create_subscription(HeadMovementGoal, '/head_move_goal', self.move_goal_callback, 10)
        self.create_subscription(
            JointTrajectoryControllerState,
            '/head_controller/controller_state',
            self.head_state_callback,
            5,
        )
        self.create_subscription(
            JointTrajectoryControllerState,
            '/eyes_controller/controller_state',
            self.eyes_state_callback,
            5,
        )
        if self.enable_gesture_commands:
            self.create_subscription(
                String, '/head_gesture_command', self.head_gesture_callback, 10
            )
        self.create_subscription(Faces, '/faces', self.faces_callback, 10)

        # Idle movement timer: fires long after the face timeout, so it only runs
        # when no face has been tracked recently (like face_tracker_movement).
        # The callback also checks recency, so an early tick never idles during tracking.
        self.idle_timer = self.create_timer(self.idle_check_interval, self.idle_timer_callback)
        if not self.enable_idle_movement:
            self.idle_timer.cancel()
            self.get_logger().info('  Idle movement: disabled')
        else:
            self.get_logger().info('  Idle movement: enabled')

        self.get_logger().info('Node [head_movement] initialized.')
        self.get_logger().info('  Sub: /head_move_goal (interface/msg/HeadMovementGoal)')
        if self.enable_gesture_commands:
            self.get_logger().info('  Sub: /head_gesture_command (std_msgs/msg/String)')
        self.get_logger().info('  Sub: /head_controller/controller_state')
        self.get_logger().info('  Sub: /eyes_controller/controller_state')
        self.get_logger().info('  Sub: /faces (face_tracker_msgs/msg/Faces)')
        self.get_logger().info('  Action: /head_controller/follow_joint_trajectory')
        self.get_logger().info('  Action: /eyes_controller/follow_joint_trajectory')
        if self.i2head_enabled:
            self.get_logger().info(
                f'  Pub: {self.i2head_topic} (trajectory_msgs/msg/JointTrajectory)'
            )

    def _get_float_param(self, name: str, default: float) -> float:
        val = self.get_parameter(name).value
        return default if val is None else float(val)

    def _get_int_param(self, name: str, default: int) -> int:
        val = self.get_parameter(name).value
        return default if val is None else int(val)

    def _get_bool_param(self, name: str, default: bool) -> bool:
        val = self.get_parameter(name).value
        return default if val is None else bool(val)

    def _get_str_param(self, name: str, default: str) -> str:
        val = self.get_parameter(name).value
        return default if val is None else str(val)

    def _get_str_list_param(self, name: str, default: list[str]) -> list[str]:
        val = self.get_parameter(name).value
        return list(default) if val is None else [str(item) for item in val]

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def _clamp(value: float, min_val: float, max_val: float) -> float:
        return max(min_val, min(max_val, value))

    @staticmethod
    def _to_duration(duration_sec: float) -> Duration:
        total_ns = max(0, round(duration_sec * 1_000_000_000))
        sec, nanosec = divmod(total_ns, 1_000_000_000)
        return Duration(sec=sec, nanosec=nanosec)

    @property
    def head_pan_deg(self) -> float:
        return self._clamp(
            self.i2head_head_pan_home_deg + math.degrees(self.head_pan_rad),
            self.i2head_head_pan_min_deg,
            self.i2head_head_pan_max_deg,
        )

    @property
    def eye_h_deg(self) -> float:
        return self._clamp(
            self.i2head_eye_h_home_deg + math.degrees(self.eye_h_rad),
            self.i2head_eye_h_min_deg,
            self.i2head_eye_h_max_deg,
        )

    @property
    def eye_v_deg(self) -> float:
        return self._clamp(
            self.i2head_eye_v_home_deg + math.degrees(self.eye_v_rad),
            self.i2head_eye_v_min_deg,
            self.i2head_eye_v_max_deg,
        )

    def _expire_priority_if_elapsed(self, now: float) -> None:
        if self._priority_expiry is not None and now >= self._priority_expiry:
            self.active_priority = self.NO_ACTIVE_PRIORITY
            self._priority_expiry = None

    def head_state_callback(self, msg: JointTrajectoryControllerState) -> None:
        positions = list(msg.actual.positions)
        if not positions:
            return
        self._has_head_controller_state = True
        joint_names = list(msg.joint_names)
        if joint_names:
            name_to_pos = dict(zip(joint_names, positions, strict=False))
            if self.head_joint_names:
                pan_val = name_to_pos.get(self.head_joint_names[0])
                if pan_val is not None and not math.isnan(pan_val):
                    self.head_pan_rad = float(pan_val)
            if len(self.head_joint_names) > 1:
                pitch_val = name_to_pos.get(self.head_joint_names[1])
                if pitch_val is not None and not math.isnan(pitch_val):
                    self.head_pitch_rad = float(pitch_val)
        else:
            if not math.isnan(positions[0]):
                self.head_pan_rad = float(positions[0])
            if len(positions) > 1 and not math.isnan(positions[1]):
                self.head_pitch_rad = float(positions[1])

    def eyes_state_callback(self, msg: JointTrajectoryControllerState) -> None:
        positions = list(msg.actual.positions)
        if not positions:
            return
        self._has_eyes_controller_state = True
        joint_names = list(msg.joint_names)
        if joint_names:
            name_to_pos = dict(zip(joint_names, positions, strict=False))
            if self.eye_joint_names:
                h_val = name_to_pos.get(self.eye_joint_names[0])
                if h_val is not None and not math.isnan(h_val):
                    self.eye_h_rad = float(h_val)
            if len(self.eye_joint_names) > 1:
                v_val = name_to_pos.get(self.eye_joint_names[1])
                if v_val is not None and not math.isnan(v_val):
                    self.eye_v_rad = float(v_val)
        else:
            if not math.isnan(positions[0]):
                self.eye_h_rad = float(positions[0])
            if len(positions) > 1 and not math.isnan(positions[1]):
                self.eye_v_rad = float(positions[1])

    def move_goal_callback(self, msg: HeadMovementGoal) -> None:
        now = self._now_sec()
        self._expire_priority_if_elapsed(now)

        priority = int(msg.priority)
        if priority < self.active_priority:
            self.get_logger().debug(
                f'Ignoring goal with priority {priority} < active {self.active_priority}'
            )
            return

        has_head_move = (
            msg.head_yaw_pan_target != 0.0 or msg.head_pitch_tilt_vertical_target != 0.0
        )
        has_eye_move = (
            msg.eye_shift_horizontal_target != 0.0 or msg.eye_shift_vertical_target != 0.0
        )
        if not has_head_move and not has_eye_move:
            return

        duration_sec = (
            msg.duration_nanosecs / 1e9
            if msg.duration_nanosecs > 0
            else self.default_trajectory_duration
        )

        self.active_priority = priority
        self._priority_expiry = now + duration_sec

        if has_head_move:
            self.head_pan_rad = self._clamp(
                self.head_pan_rad + msg.head_yaw_pan_target * self.coeff_head_pan,
                self.head_pan_min_rad,
                self.head_pan_max_rad,
            )
            self.head_pitch_rad = self._clamp(
                self.head_pitch_rad + msg.head_pitch_tilt_vertical_target * self.coeff_head_pitch,
                self.head_pitch_min_rad,
                self.head_pitch_max_rad,
            )
            self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration_sec)

        if has_eye_move:
            self.eye_h_rad = self._clamp(
                self.eye_h_rad + msg.eye_shift_horizontal_target * self.coeff_eye_horizontal,
                self.eye_h_min_rad,
                self.eye_h_max_rad,
            )
            self.eye_v_rad = self._clamp(
                self.eye_v_rad + msg.eye_shift_vertical_target * self.coeff_eye_vertical,
                self.eye_v_min_rad,
                self.eye_v_max_rad,
            )
            self._send_eye_trajectory(self.eye_h_rad, self.eye_v_rad, duration_sec)

    def _publish_i2head_joints(
        self, joint_names: list[str], positions_deg: list[float], duration_sec: float
    ) -> None:
        if self.i2head_pub is None:
            return
        msg = JointTrajectory()
        msg.joint_names = joint_names
        point = JointTrajectoryPoint()
        point.positions = positions_deg
        point.time_from_start = self._to_duration(duration_sec)
        msg.points = [point]
        self.i2head_pub.publish(msg)

    def _send_action_trajectory(
        self,
        action_client: ActionClient,
        joint_names: list[str],
        positions_rad: list[float],
        duration_sec: float,
    ) -> None:
        if not joint_names or not action_client.server_is_ready():
            return
        goal_msg = FollowJointTrajectory.Goal()
        point = JointTrajectoryPoint(
            positions=positions_rad[: len(joint_names)],
            time_from_start=self._to_duration(duration_sec),
        )
        goal_msg.trajectory = JointTrajectory(
            joint_names=list(joint_names),
            points=[point],
        )
        action_client.send_goal_async(goal_msg)

    def _send_head_trajectory(self, pan_rad: float, pitch_rad: float, duration_sec: float) -> None:
        if self.i2head_enabled:
            pan_deg = self._clamp(
                self.i2head_head_pan_home_deg + math.degrees(pan_rad),
                self.i2head_head_pan_min_deg,
                self.i2head_head_pan_max_deg,
            )
            # Keep internal radian state aligned with the physical i2Head stop to prevent wind-up.
            if not self._has_head_controller_state:
                self.head_pan_rad = math.radians(pan_deg - self.i2head_head_pan_home_deg)
            self._publish_i2head_joints([self.i2head_head_pan_joint], [pan_deg], duration_sec)

        self._send_action_trajectory(
            self.head_action_client,
            self.head_joint_names,
            [pan_rad, pitch_rad],
            duration_sec,
        )

    def _send_eye_trajectory(
        self, eye_h_rad: float, eye_v_rad: float, duration_sec: float
    ) -> None:
        if self.i2head_enabled and self.i2head_eyes_enabled:
            eye_h_deg = self._clamp(
                self.i2head_eye_h_home_deg + math.degrees(eye_h_rad),
                self.i2head_eye_h_min_deg,
                self.i2head_eye_h_max_deg,
            )
            eye_v_deg = self._clamp(
                self.i2head_eye_v_home_deg + math.degrees(eye_v_rad),
                self.i2head_eye_v_min_deg,
                self.i2head_eye_v_max_deg,
            )
            if not self._has_eyes_controller_state:
                self.eye_h_rad = math.radians(eye_h_deg - self.i2head_eye_h_home_deg)
                self.eye_v_rad = math.radians(eye_v_deg - self.i2head_eye_v_home_deg)
            self._publish_i2head_joints(
                [
                    self.i2head_eye_left_h_joint,
                    self.i2head_eye_left_v_joint,
                    self.i2head_eye_right_h_joint,
                    self.i2head_eye_right_v_joint,
                ],
                [eye_h_deg, eye_v_deg, eye_h_deg, eye_v_deg],
                duration_sec,
            )

        self._send_action_trajectory(
            self.eyes_action_client,
            self.eye_joint_names,
            [eye_h_rad, eye_v_rad],
            duration_sec,
        )

    def head_gesture_callback(self, msg: String) -> None:
        parts = [part.strip() for part in msg.data.split(',') if part.strip()]
        if not parts:
            return

        command = parts[0].lower()
        kwargs: dict[str, float] = {}
        for part in parts[1:]:
            if '=' not in part:
                continue
            key, raw_val = part.split('=', 1)
            try:
                kwargs[key.strip().lower()] = float(raw_val.strip())
            except ValueError:
                self.get_logger().warn(f'Ignoring invalid gesture parameter: {part}')

        if command == 'shake':
            self.get_logger().info('Executing gesture: shake')
            self._execute_shake(
                magnitude=kwargs.get('magnitude', 0.35),
                duration=kwargs.get('duration', self.default_trajectory_duration),
                repetitions=max(1, int(kwargs.get('repetitions', 3))),
                delay=kwargs.get('delay'),
            )
            self.get_logger().info('Gesture complete: shake')
        elif command == 'nod':
            self.get_logger().info('Executing gesture: nod')
            self._execute_nod(
                magnitude=kwargs.get('magnitude', 0.2),
                duration=kwargs.get('duration', self.default_trajectory_duration),
                repetitions=max(1, int(kwargs.get('repetitions', 2))),
                delay=kwargs.get('delay'),
            )
            self.get_logger().info('Gesture complete: nod')
        else:
            self.get_logger().warn(f'Unknown gesture: {command}')

    def faces_callback(self, msg: Faces) -> None:
        # Recently detected faces mean we are tracking; suppress idle movement.
        if msg.faces:
            self._last_face_time = self._now_sec()
            self._idling = False

    def _recent_faces(self, now: float) -> bool:
        return (
            self._last_face_time is not None
            and now - self._last_face_time <= self.idle_face_timeout
        )

    def idle_timer_callback(self) -> None:
        now = self._now_sec()
        self._expire_priority_if_elapsed(now)

        # A face has been tracked recently - stay with the face instead of idling.
        if self._recent_faces(now):
            return

        # A higher-priority movement (face tracking or gesture) is still active.
        if self.active_priority >= self.priority_face_track:
            return

        if not self.enable_idle_movement:
            return

        if not self._idling:
            self.get_logger().debug('Start idling...')
        self._idling = True

        # Max travel distance: idle moves span at most 2/3 of the full pan range,
        # like in face_tracker_movement.
        max_travel_distance = abs(self.head_pan_min_rad) + abs(self.head_pan_max_rad)
        max_idle_movement = 2 / 3 * max_travel_distance

        # Random pan goal near the current position, within the joint limits.
        goal_pan_rad = random.uniform(
            max(self.head_pan_min_rad, self.head_pan_rad - max_idle_movement),
            min(self.head_pan_max_rad, self.head_pan_rad + max_idle_movement),
        )
        pan_travel = abs(self.head_pan_rad - goal_pan_rad)

        # Scale movement time by the travel distance: a full pan takes
        # idle_full_pan_movement_time seconds, with an idle_min_movement_time floor.
        movement_time = max(
            pan_travel / max_travel_distance * self.idle_full_pan_movement_time,
            self.idle_min_movement_time,
        )

        # Eyes are biased to look in the direction of the head movement and drift
        # vertically around the center with a Gaussian distribution.
        if pan_travel > 1e-6:
            eye_h_target_rad = math.copysign(
                random.uniform(self.eye_h_max_rad / 6, self.eye_h_max_rad),
                goal_pan_rad - self.head_pan_rad,
            )
        else:
            eye_h_target_rad = random.uniform(self.eye_h_min_rad, self.eye_h_max_rad)

        eye_v_center = (self.eye_v_min_rad + self.eye_v_max_rad) / 2
        eye_v_std = (self.eye_v_max_rad - self.eye_v_min_rad) / 6
        eye_v_target_rad = random.gauss(eye_v_center, eye_v_std)

        # Idle moves are relative goals, so the priority arbitration clamping in
        # move_goal_callback behaves the same as for face tracking.
        goal = HeadMovementGoal()
        goal.priority = self.priority_idle
        goal.head_yaw_pan_target = goal_pan_rad - self.head_pan_rad
        goal.head_pitch_tilt_vertical_target = 0.0
        goal.eye_shift_horizontal_target = eye_h_target_rad - self.eye_h_rad
        goal.eye_shift_vertical_target = eye_v_target_rad - self.eye_v_rad
        goal.duration_nanosecs = int(movement_time * 1_000_000_000)
        self.move_goal_callback(goal)

        # Next idle movement after the movement itself plus a natural-looking
        # random delay.
        self.idle_timer.timer_period_ns = int(
            (movement_time + random.uniform(self.idle_delay_min, self.idle_delay_max))
            * 1_000_000_000
        )
        self.idle_timer.reset()

    def _execute_shake(
        self,
        magnitude: float = 0.35,
        duration: float = 0.3,
        repetitions: int = 3,
        delay: float | None = None,
    ) -> None:
        step_sleep = delay if delay is not None else duration + 0.05
        original_pan = self.head_pan_rad
        self.active_priority = self.priority_gesture
        self._priority_expiry = None
        try:
            for _ in range(repetitions):
                self.head_pan_rad = self._clamp(
                    original_pan + magnitude, self.head_pan_min_rad, self.head_pan_max_rad
                )
                self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration)
                time.sleep(step_sleep)

                self.head_pan_rad = self._clamp(
                    original_pan - magnitude, self.head_pan_min_rad, self.head_pan_max_rad
                )
                self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration)
                time.sleep(step_sleep)

            self.head_pan_rad = original_pan
            self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration)
        finally:
            self.active_priority = self.NO_ACTIVE_PRIORITY
            self._priority_expiry = None

    def _execute_nod(
        self,
        magnitude: float = 0.2,
        duration: float = 0.3,
        repetitions: int = 2,
        delay: float | None = None,
    ) -> None:
        step_sleep = delay if delay is not None else duration + 0.05
        original_pitch = self.head_pitch_rad
        self.active_priority = self.priority_gesture
        self._priority_expiry = None
        try:
            for _ in range(repetitions):
                self.head_pitch_rad = self._clamp(
                    original_pitch + magnitude, self.head_pitch_min_rad, self.head_pitch_max_rad
                )
                self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration)
                time.sleep(step_sleep)

                self.head_pitch_rad = self._clamp(
                    original_pitch - magnitude, self.head_pitch_min_rad, self.head_pitch_max_rad
                )
                self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration)
                time.sleep(step_sleep)

            self.head_pitch_rad = original_pitch
            self._send_head_trajectory(self.head_pan_rad, self.head_pitch_rad, duration)
        finally:
            self.active_priority = self.NO_ACTIVE_PRIORITY
            self._priority_expiry = None


def main(args=None):
    run_node(HeadMovementNode)


if __name__ == '__main__':
    main()
