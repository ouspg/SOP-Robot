import math
import random
from unittest.mock import MagicMock, patch

import pytest
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from behaviour.face_track.node.face_track_node import FaceTrackNode
from behaviour.head_movement.node.head_movement_node import HeadMovementNode
from face_tracker_msgs.msg import Face, Faces, Point2
from interface.msg import HeadMovementGoal


def _make_faces_msg(*faces: Face) -> Faces:
    return Faces(faces=list(faces))


def _make_face(center_x: int = 640, center_y: int = 480, size: int = 100) -> Face:
    half = size // 2
    return Face(
        top_left=Point2(x=center_x - half, y=center_y - half),
        bottom_right=Point2(x=center_x + half, y=center_y + half),
        diagonal=float(size),
    )


def _create_node_with_params(params: dict[str, object] | None = None) -> HeadMovementNode:
    orig_init = Node.__init__

    def init_with_params(node_self, name, **kwargs):
        overrides = list(kwargs.get('parameter_overrides') or [])
        for key, value in (params or {}).items():
            overrides.append(Parameter(key, value=value))
        kwargs['parameter_overrides'] = overrides
        orig_init(node_self, name, **kwargs)

    Node.__init__ = init_with_params  # type: ignore[method-assign]
    try:
        return HeadMovementNode()
    finally:
        Node.__init__ = orig_init  # type: ignore[method-assign]


def _make_goal(
    priority: int = 2,
    head_pan: float = 0.0,
    head_pitch: float = 0.0,
    eye_h: float = 0.0,
    eye_v: float = 0.0,
    duration_ns: int = 0,
) -> HeadMovementGoal:
    goal = HeadMovementGoal()
    goal.priority = priority
    goal.head_yaw_pan_target = head_pan
    goal.head_pitch_tilt_vertical_target = head_pitch
    goal.eye_shift_horizontal_target = eye_h
    goal.eye_shift_vertical_target = eye_v
    goal.duration_nanosecs = duration_ns
    return goal


class TestReadmeParameters:
    def setup_method(self):
        self.node = HeadMovementNode()

    def teardown_method(self):
        self.node.destroy_node()

    def test_readme_default_parameters(self):
        assert self.node.priority_idle == 1
        assert self.node.priority_face_track == 2
        assert self.node.priority_gesture == 3
        assert self.node.coeff_head_pan == pytest.approx(-1.04387)
        assert self.node.coeff_head_pitch == pytest.approx(-2.67659)
        assert self.node.coeff_eye_horizontal == pytest.approx(-2.67659)
        assert self.node.coeff_eye_vertical == pytest.approx(4.01489)
        assert self.node.head_pan_min_rad == pytest.approx(-0.7)
        assert self.node.head_pan_max_rad == pytest.approx(0.7)
        assert self.node.head_pitch_min_rad == pytest.approx(-0.3)
        assert self.node.head_pitch_max_rad == pytest.approx(0.3)
        assert self.node.eye_h_min_rad == pytest.approx(-0.2)
        assert self.node.eye_h_max_rad == pytest.approx(0.2)
        assert self.node.eye_v_min_rad == pytest.approx(-0.15)
        assert self.node.eye_v_max_rad == pytest.approx(0.15)
        assert self.node.head_joint_names == ['head_pan_joint', 'head_pitch_joint']
        assert self.node.eye_joint_names == ['eye_horizontal_joint', 'eye_vertical_joint']
        assert self.node.default_trajectory_duration == pytest.approx(0.3)


class TestPriorityArbitration:
    def setup_method(self):
        self.node = HeadMovementNode()
        self.mock_pub = MagicMock()
        self.node.i2head_pub = self.mock_pub

    def teardown_method(self):
        self.node.destroy_node()

    def test_lower_priority_ignored(self):
        self.node.active_priority = self.node.priority_face_track
        self.node.move_goal_callback(_make_goal(priority=self.node.priority_idle, head_pan=0.2))
        assert self.mock_pub.publish.call_count == 0
        assert self.node.head_pan_rad == 0.0

    def test_equal_priority_accepted(self):
        self.node.active_priority = self.node.priority_face_track
        self.node.move_goal_callback(
            _make_goal(priority=self.node.priority_face_track, head_pan=0.2)
        )
        assert self.mock_pub.publish.call_count == 1
        assert self.node.head_pan_rad != 0.0

    def test_higher_priority_preempts_lower(self):
        self.node.active_priority = self.node.priority_idle
        self.node.move_goal_callback(
            _make_goal(priority=self.node.priority_face_track, head_pan=0.2)
        )
        assert self.node.active_priority == self.node.priority_face_track
        assert self.mock_pub.publish.call_count == 1

    def test_gesture_priority_blocks_face_track(self):
        self.node.active_priority = self.node.priority_gesture
        self.node.move_goal_callback(
            _make_goal(priority=self.node.priority_face_track, head_pan=0.2)
        )
        assert self.mock_pub.publish.call_count == 0

    def test_expired_priority_allows_lower_priority(self):
        with patch.object(self.node, '_now_sec', return_value=10.0):
            self.node.move_goal_callback(
                _make_goal(
                    priority=self.node.priority_face_track,
                    head_pan=0.1,
                    duration_ns=200_000_000,
                )
            )
        assert self.node.active_priority == self.node.priority_face_track

        # Still active at t=10.1 -> idle ignored
        with patch.object(self.node, '_now_sec', return_value=10.1):
            self.node.move_goal_callback(
                _make_goal(priority=self.node.priority_idle, head_pan=0.1)
            )
        assert self.mock_pub.publish.call_count == 1

        # Expired at t=10.25 -> idle accepted
        with patch.object(self.node, '_now_sec', return_value=10.25):
            self.node.move_goal_callback(
                _make_goal(priority=self.node.priority_idle, head_pan=0.1)
            )
        assert self.mock_pub.publish.call_count == 2
        assert self.node.active_priority == self.node.priority_idle


class TestMoveGoalI2Head:
    def setup_method(self):
        self.node = HeadMovementNode()
        self.mock_pub = MagicMock()
        self.node.i2head_pub = self.mock_pub

    def teardown_method(self):
        self.node.destroy_node()

    def test_head_pan_delta_publishes_degrees(self):
        self.node.move_goal_callback(_make_goal(priority=2, head_pan=0.2))
        assert self.mock_pub.publish.call_count == 1
        traj = self.mock_pub.publish.call_args[0][0]
        assert list(traj.joint_names) == ['head_pan']
        expected_deg = 90.0 + math.degrees(0.2 * (-1.04387))
        assert traj.points[0].positions[0] == pytest.approx(expected_deg, abs=1e-4)
        assert traj.points[0].time_from_start.sec == 0
        assert traj.points[0].time_from_start.nanosec == 300_000_000

    def test_head_pan_clamped_to_i2head_limits_without_windup(self):
        self.node.move_goal_callback(_make_goal(priority=2, head_pan=10.0))
        traj = self.mock_pub.publish.call_args[0][0]
        assert traj.points[0].positions[0] == pytest.approx(60.0)
        assert self.node.head_pan_deg == pytest.approx(60.0)
        # Moving back immediately moves off the 60 deg stop
        self.node.move_goal_callback(_make_goal(priority=2, head_pan=-0.2))
        traj_back = self.mock_pub.publish.call_args[0][0]
        assert traj_back.points[0].positions[0] > 60.0

    def test_eye_deltas_publish_four_i2head_eye_joints(self):
        self.node.move_goal_callback(_make_goal(priority=2, eye_h=0.05, eye_v=0.02))
        assert self.mock_pub.publish.call_count == 1
        traj = self.mock_pub.publish.call_args[0][0]
        assert list(traj.joint_names) == [
            'left_eye_horizontal',
            'left_eye_vertical',
            'right_eye_horizontal',
            'right_eye_vertical',
        ]
        expected_h = 90.0 + math.degrees(0.05 * (-2.67659))
        expected_v = 90.0 + math.degrees(0.02 * 4.01489)
        assert traj.points[0].positions[0] == pytest.approx(expected_h, abs=1e-4)
        assert traj.points[0].positions[1] == pytest.approx(expected_v, abs=1e-4)
        assert traj.points[0].positions[2] == pytest.approx(expected_h, abs=1e-4)
        assert traj.points[0].positions[3] == pytest.approx(expected_v, abs=1e-4)

    def test_custom_duration_nanosecs_used(self):
        self.node.move_goal_callback(
            _make_goal(priority=2, head_pan=0.1, duration_ns=1_250_000_000)
        )
        traj = self.mock_pub.publish.call_args[0][0]
        assert traj.points[0].time_from_start.sec == 1
        assert traj.points[0].time_from_start.nanosec == 250_000_000

    def test_zero_goal_does_not_publish(self):
        self.node.move_goal_callback(_make_goal(priority=2))
        assert self.mock_pub.publish.call_count == 0

    def test_i2head_eyes_disabled_only_publishes_head(self):
        node = _create_node_with_params({'i2head_eyes_enabled': False})
        try:
            mock_pub = MagicMock()
            node.i2head_pub = mock_pub
            node.move_goal_callback(_make_goal(priority=2, head_pan=0.2, eye_v=0.05))
            assert mock_pub.publish.call_count == 1
            assert list(mock_pub.publish.call_args[0][0].joint_names) == ['head_pan']
        finally:
            node.destroy_node()


class TestRos2ControlActionAndState:
    def setup_method(self):
        self.node = _create_node_with_params({'i2head_enabled': False})
        self.mock_head_client = MagicMock()
        self.mock_head_client.server_is_ready.return_value = True
        self.mock_eyes_client = MagicMock()
        self.mock_eyes_client.server_is_ready.return_value = True
        self.node.head_action_client = self.mock_head_client
        self.node.eyes_action_client = self.mock_eyes_client

    def teardown_method(self):
        self.node.destroy_node()

    def test_sends_head_and_eye_action_goals_in_radians(self):
        self.node.move_goal_callback(
            _make_goal(priority=2, head_pan=0.2, head_pitch=0.05, eye_h=0.05, eye_v=0.02)
        )
        assert self.mock_head_client.send_goal_async.call_count == 1
        head_goal = self.mock_head_client.send_goal_async.call_args[0][0]
        assert list(head_goal.trajectory.joint_names) == ['head_pan_joint', 'head_pitch_joint']
        assert head_goal.trajectory.points[0].positions[0] == pytest.approx(0.2 * (-1.04387))
        assert head_goal.trajectory.points[0].positions[1] == pytest.approx(0.05 * (-2.67659))

        assert self.mock_eyes_client.send_goal_async.call_count == 1
        eye_goal = self.mock_eyes_client.send_goal_async.call_args[0][0]
        assert list(eye_goal.trajectory.joint_names) == [
            'eye_horizontal_joint',
            'eye_vertical_joint',
        ]
        assert eye_goal.trajectory.points[0].positions[0] == pytest.approx(0.05 * (-2.67659))
        assert eye_goal.trajectory.points[0].positions[1] == pytest.approx(0.02 * 4.01489)

    def test_clamps_to_readme_radian_limits(self):
        self.node.move_goal_callback(_make_goal(priority=2, head_pan=10.0, head_pitch=-10.0))
        assert self.node.head_pan_rad == pytest.approx(-0.7)
        assert self.node.head_pitch_rad == pytest.approx(0.3)

    def test_controller_state_updates_and_ignores_nan(self):
        head_state = JointTrajectoryControllerState()
        head_state.joint_names = ['head_pan_joint', 'head_pitch_joint']
        head_state.actual = JointTrajectoryPoint(positions=[0.25, float('nan')])
        self.node.head_state_callback(head_state)
        assert self.node.head_pan_rad == pytest.approx(0.25)
        assert self.node.head_pitch_rad == pytest.approx(0.0)

        eyes_state = JointTrajectoryControllerState()
        eyes_state.joint_names = ['eye_horizontal_joint', 'eye_vertical_joint']
        eyes_state.actual = JointTrajectoryPoint(positions=[-0.1, 0.05])
        self.node.eyes_state_callback(eyes_state)
        assert self.node.eye_h_rad == pytest.approx(-0.1)
        assert self.node.eye_v_rad == pytest.approx(0.05)


class TestGestures:
    def setup_method(self):
        self.node = HeadMovementNode()
        self.mock_pub = MagicMock()
        self.node.i2head_pub = self.mock_pub
        self.mock_head_client = MagicMock()
        self.mock_head_client.server_is_ready.return_value = True
        self.node.head_action_client = self.mock_head_client

    def teardown_method(self):
        self.node.destroy_node()

    @patch('behaviour.head_movement.node.head_movement_node.time.sleep')
    def test_shake_oscillates_and_returns_to_origin(self, _mock_sleep):
        self.node.head_gesture_callback(String(data='shake'))
        # 3 repetitions * 2 directions + 1 return to origin = 7 commands
        assert self.mock_pub.publish.call_count == 7
        assert self.node.head_pan_rad == pytest.approx(0.0)
        assert self.node.active_priority == self.node.NO_ACTIVE_PRIORITY

    @patch('behaviour.head_movement.node.head_movement_node.time.sleep')
    def test_nod_oscillates_pitch_and_returns_to_origin(self, _mock_sleep):
        self.node.head_gesture_callback(String(data='nod'))
        # 2 repetitions * 2 directions + 1 return to origin = 5 commands
        assert self.mock_head_client.send_goal_async.call_count == 5
        assert self.node.head_pitch_rad == pytest.approx(0.0)
        assert self.node.active_priority == self.node.NO_ACTIVE_PRIORITY

    def test_unknown_gesture_does_nothing(self):
        self.node.head_gesture_callback(String(data='wave'))
        assert self.mock_pub.publish.call_count == 0


class TestFaceTrackToI2HeadPipeline:
    """Verifies FaceTrackNode -> HeadMovementNode -> /i2head/joint_commands end-to-end."""

    def setup_method(self):
        self.face_track = FaceTrackNode()
        self.head_movement = HeadMovementNode()
        self.i2head_pub = MagicMock()
        self.head_movement.i2head_pub = self.i2head_pub

        # Wire FaceTrackNode publisher directly into HeadMovementNode callback
        mock_goal_pub = MagicMock()
        mock_goal_pub.publish.side_effect = self.head_movement.move_goal_callback
        self.face_track.goal_publisher = mock_goal_pub

    def teardown_method(self):
        self.face_track.destroy_node()
        self.head_movement.destroy_node()

    def test_off_center_face_drives_i2head_head_pan(self):
        face = Face(
            top_left=Point2(x=980, y=440),
            bottom_right=Point2(x=1080, y=520),
            diagonal=128.0,
            face_id='person_1',
            speaking='',
        )
        self.face_track.face_list_callback(Faces(faces=[face]))

        head_msgs = [
            call[0][0]
            for call in self.i2head_pub.publish.call_args_list
            if list(call[0][0].joint_names) == ['head_pan']
        ]
        assert len(head_msgs) == 1
        pan_deg = head_msgs[0].points[0].positions[0]
        assert 60.0 <= pan_deg <= 120.0
        assert pan_deg != pytest.approx(90.0)
        # Convention: a positive camera error turns the camera *toward* the
        # face, so the face moves to the image center. With coeff_head_pan
        # negative and the i2head pan increasing toward its 120 deg limit, the
        # camera must rotate toward the 60 deg side: pan_deg below home.
        assert pan_deg < 90.0


class TestIdleMovement:
    def setup_method(self):
        self.node = HeadMovementNode()
        self.mock_pub = MagicMock()
        self.node.i2head_pub = self.mock_pub

    def teardown_method(self):
        self.node.destroy_node()

    def _run_idle(self, now: float = 0.0) -> None:
        with patch.object(self.node, '_now_sec', return_value=now):
            self.node.idle_timer_callback()

    def test_recent_faces_suppress_idle(self):
        self.node.faces_callback(_make_faces_msg(_make_face()))
        last_face_time = self.node._last_face_time
        assert last_face_time is not None
        self._run_idle(now=last_face_time + 1.0)
        assert self.mock_pub.publish.call_count == 0

    def test_no_faces_after_timeout_triggers_idle(self):
        self.node.faces_callback(_make_faces_msg(_make_face()))
        last_face_time = self.node._last_face_time
        assert last_face_time is not None
        self._run_idle(now=last_face_time + self.node.idle_face_timeout + 0.1)
        assert self.mock_pub.publish.call_count >= 1

    def test_higher_priority_blocks_idle(self):
        self.node.active_priority = self.node.priority_face_track
        self.node._priority_expiry = None
        self._run_idle()
        assert self.mock_pub.publish.call_count == 0

    def test_idle_moves_within_limits_and_resets_timer(self):
        random.seed(42)
        self._run_idle()
        assert self.mock_pub.publish.call_count >= 1
        assert self.node.head_pan_min_rad <= self.node.head_pan_rad <= self.node.head_pan_max_rad
        assert self.node.eye_h_min_rad <= self.node.eye_h_rad <= self.node.eye_h_max_rad
        assert self.node.eye_v_min_rad <= self.node.eye_v_rad <= self.node.eye_v_max_rad
        # Timer was rescheduled to movement time + random delay
        min_period = int(self.node.idle_min_movement_time * 1e9)
        assert self.node.idle_timer.timer_period_ns >= min_period

    def test_idle_goal_uses_idle_priority(self):
        goals: list[HeadMovementGoal] = []
        original = self.node.move_goal_callback

        def capture(msg: HeadMovementGoal) -> None:
            goals.append(msg)
            original(msg)

        self.node.move_goal_callback = capture  # type: ignore[method-assign]
        self._run_idle()
        assert goals
        assert all(goal.priority == self.node.priority_idle for goal in goals)

    def test_seed_random_idle_movement_publishes_head(self):
        random.seed(42)
        self._run_idle()
        head_msgs = [
            call[0][0]
            for call in self.mock_pub.publish.call_args_list
            if list(call[0][0].joint_names) == ['head_pan']
        ]
        assert len(head_msgs) == 1
        assert head_msgs[0].points[0].positions[0] != pytest.approx(90.0)

    def test_idle_movement_disabled_prevents_movement(self):
        node = _create_node_with_params({'enable_idle_movement': False})
        try:
            assert node.idle_timer.is_canceled()
            mock_pub = MagicMock()
            node.i2head_pub = mock_pub
            with patch.object(node, '_now_sec', return_value=0.0):
                node.idle_timer_callback()
            assert mock_pub.publish.call_count == 0
        finally:
            node.destroy_node()
