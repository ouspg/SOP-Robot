from unittest.mock import MagicMock, patch

from std_msgs.msg import String

from behaviour.gesture.node.head_gesture_node import HeadGestureNode


class TestClamp:
    def setup_method(self):
        self.node = HeadGestureNode()

    def teardown_method(self):
        self.node.destroy_node()

    def test_within_limits(self):
        assert self.node._clamp(90.0, 60.0, 120.0) == 90.0

    def test_below_min(self):
        assert self.node._clamp(10.0, 60.0, 120.0) == 60.0

    def test_above_max(self):
        assert self.node._clamp(200.0, 60.0, 120.0) == 120.0

    def test_at_min(self):
        assert self.node._clamp(60.0, 60.0, 120.0) == 60.0

    def test_at_max(self):
        assert self.node._clamp(120.0, 60.0, 120.0) == 120.0


class TestInitJointState:
    def setup_method(self):
        self.node = HeadGestureNode()

    def teardown_method(self):
        self.node.destroy_node()

    def test_sets_defaults(self):
        self.node.head_pan_deg = None
        self.node.eye_h_deg = None
        self.node.eye_v_deg = None
        self.node.jaw_deg = None
        self.node._init_joint_state()
        assert self.node.head_pan_deg == self.node.HEAD_PAN_HOME_DEG
        assert self.node.eye_h_deg == self.node.EYE_H_HOME_DEG
        assert self.node.eye_v_deg == self.node.EYE_V_HOME_DEG
        assert self.node.jaw_deg == self.node.JAW_HOME_DEG

    def test_does_not_override_existing(self):
        self.node.head_pan_deg = 75.0
        self.node._init_joint_state()
        assert self.node.head_pan_deg == 75.0


class TestGestures:
    def setup_method(self):
        self.node = HeadGestureNode()
        self.mock_pub = MagicMock()
        self.node.joint_cmd_pub = self.mock_pub

    def teardown_method(self):
        self.node.destroy_node()

    @patch('behaviour.gesture.node.head_gesture_node.time.sleep')
    def test_shake_publishes_only_head_pan_and_returns_home(self, _mock_sleep):
        self.node.head_gesture_callback(String(data='shake'))
        calls = self.mock_pub.publish.call_args_list
        assert len(calls) == self.node.SHAKE_REPETITIONS * 2 + 1
        for call in calls:
            traj = call[0][0]
            assert list(traj.joint_names) == ['head_pan']
            pos = traj.points[0].positions[0]
            assert self.node.HEAD_PAN_MIN_DEG <= pos <= self.node.HEAD_PAN_MAX_DEG
        assert calls[-1][0][0].points[0].positions[0] == self.node.HEAD_PAN_HOME_DEG

    @patch('behaviour.gesture.node.head_gesture_node.time.sleep')
    def test_glance_publishes_only_eye_joints(self, _mock_sleep):
        self.node.head_gesture_callback(String(data='glance'))
        calls = self.mock_pub.publish.call_args_list
        assert len(calls) == 2
        for call in calls:
            traj = call[0][0]
            assert list(traj.joint_names) == [
                'left_eye_horizontal',
                'left_eye_vertical',
                'right_eye_horizontal',
                'right_eye_vertical',
            ]

    @patch('behaviour.gesture.node.head_gesture_node.time.sleep')
    def test_eyeroll_publishes_five_eye_steps(self, _mock_sleep):
        self.node.head_gesture_callback(String(data='eyeroll'))
        calls = self.mock_pub.publish.call_args_list
        assert len(calls) == 5

    def test_unknown_gesture_does_not_publish(self):
        self.node.head_gesture_callback(String(data='unknown_cmd'))
        assert self.mock_pub.publish.call_count == 0
