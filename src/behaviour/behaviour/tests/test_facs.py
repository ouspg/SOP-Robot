from pathlib import Path
from unittest.mock import MagicMock

from rclpy.parameter import Parameter
from std_msgs.msg import String

from behaviour.facs.node.facs_node import FACSNode
from interface.msg import FacsAU

REPO_ROOT = Path(__file__).resolve().parents[4]
FACS_CONFIG = str(REPO_ROOT / 'config' / 'i2head_facs.yaml')


class TestFACSNode:
    def setup_method(self):
        from rclpy.node import Node

        orig_init = Node.__init__

        def init_with_param(node_self, name, **kwargs):
            overrides = list(kwargs.get('parameter_overrides') or [])
            overrides.append(Parameter('facs_config', Parameter.Type.STRING, FACS_CONFIG))
            kwargs['parameter_overrides'] = overrides
            orig_init(node_self, name, **kwargs)

        Node.__init__ = init_with_param  # type: ignore[method-assign]
        try:
            self.node = FACSNode()
        finally:
            Node.__init__ = orig_init  # type: ignore[method-assign]

        self.mock_pub = MagicMock()
        self.node.cmd_pub = self.mock_pub

    def teardown_method(self):
        self.node.destroy_node()

    def test_loads_config(self):
        assert len(self.node.au_defs) == 8
        assert 'smile' in self.node.expr_defs
        assert 'neutral' in self.node.expr_defs

    def test_au_callback_uses_duration_nanosecs_and_clears_zero(self):
        msg = FacsAU()
        msg.au_id = 12
        msg.intensity = 0.5
        msg.priority = 3
        msg.duration_nanosecs = 300_000_000

        self.node.au_callback(msg)
        traj = self.mock_pub.publish.call_args[0][0]
        positions = dict(zip(traj.joint_names, traj.points[0].positions, strict=True))
        assert positions['left_mouth_corner'] == 105.0
        assert positions['right_mouth_corner'] == 105.0
        assert traj.points[0].time_from_start.nanosec == 300_000_000

        # Deactivating AU 12 resets its servos to neutral and removes it from active_aus
        msg_zero = FacsAU()
        msg_zero.au_id = 12
        msg_zero.intensity = 0.0
        msg_zero.priority = 3
        msg_zero.duration_nanosecs = 200_000_000
        self.node.au_callback(msg_zero)
        traj_zero = self.mock_pub.publish.call_args[0][0]
        pos_zero = dict(zip(traj_zero.joint_names, traj_zero.points[0].positions, strict=True))
        assert pos_zero['left_mouth_corner'] == 90.0
        assert 12 not in self.node.active_aus

    def test_switching_expressions_resets_previous_servos(self):
        self.node.expression_callback(String(data='smile'))
        self.node.expression_callback(String(data='surprised'))

        traj = self.mock_pub.publish.call_args[0][0]
        positions = dict(zip(traj.joint_names, traj.points[0].positions, strict=True))
        # Smile servos returned to neutral when switching to surprised
        assert positions['upper_lip'] == 90.0
        assert positions['left_mouth_corner'] == 90.0
        assert positions['right_mouth_corner'] == 90.0
        # Surprised servos activated
        assert positions['mouth_jaw'] == 90.0
        assert positions['left_brow'] == 120.0

    def test_neutral_resets_upper_lip(self):
        self.node.expression_callback(String(data='smile'))
        self.node.expression_callback(String(data='neutral'))

        traj = self.mock_pub.publish.call_args[0][0]
        positions = dict(zip(traj.joint_names, traj.points[0].positions, strict=True))
        assert positions['upper_lip'] == 90.0
        assert positions['left_mouth_corner'] == 90.0
        assert self.node._neutral_timer is None

    def test_sequence_cancels_timer_at_end(self):
        steps = [
            {'aus': {12: 1.0}, 'duration': 0.05},
            {'aus': {12: 0.0}, 'duration': 0.05},
        ]
        self.node._execute_sequence('test_seq', steps)
        assert self.node._seq_timer is not None
        # Simulate second timer callback
        self.node._execute_seq_step()
        assert self.node._seq_timer is None
        assert self.mock_pub.publish.call_count == 2
