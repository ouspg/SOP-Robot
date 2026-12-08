import math
from collections.abc import Sequence

from core.util import run_node
from rclpy.node import Node

from face_tracker_msgs.msg import Face, Faces
from interface.msg import HeadMovementGoal


class FaceTrackNode(Node):
    def __init__(self):
        super().__init__('face_track')

        self.declare_parameter('camera_diagonal_fov', 1.19555054)
        self.declare_parameter('camera_resolution_x', 1280)
        self.declare_parameter('camera_resolution_y', 960)
        self.declare_parameter('priority_face_track', 2)
        self.declare_parameter('tracking_goal_min_interval', 0.1)
        self.declare_parameter('head_movement_threshold', 0.15)
        self.declare_parameter('centering_tolerance', 0.03)
        self.declare_parameter('centering_gain', 0.5)
        # How much of the remaining angular error one movement step consumes.
        # Must stay in (0, 1) so the closed loop converges without overshoot.
        self.centering_gain = min(
            1.0,
            max(
                0.01,
                float(self.get_parameter('centering_gain').value or 0.5),
            ),
        )

        camera_diagonal_fov = float(self.get_parameter('camera_diagonal_fov').value or 1.19555054)
        camera_resolution_x = int(self.get_parameter('camera_resolution_x').value or 1280)
        camera_resolution_y = int(self.get_parameter('camera_resolution_y').value or 960)
        self.priority_face_track = int(self.get_parameter('priority_face_track').value or 2)
        self.tracking_goal_min_interval = float(
            self.get_parameter('tracking_goal_min_interval').value or 0.1
        )
        self.head_movement_threshold = float(
            self.get_parameter('head_movement_threshold').value or 0.15
        )
        # Movement is scaled with a proportional gain so the head and eyes
        # approach the center smoothly. The tolerance defines when the face is
        # close enough to the center to stop moving.
        self.centering_tolerance = float(self.get_parameter('centering_tolerance').value or 0.03)

        self.angle_per_pixel = camera_diagonal_fov / math.sqrt(
            camera_resolution_x**2 + camera_resolution_y**2
        )
        self.middle_x = camera_resolution_x / 2
        self.middle_y = camera_resolution_y / 2

        self.goal_publisher = self.create_publisher(HeadMovementGoal, '/head_move_goal', 10)
        self.get_logger().info(f'Publisher [{self.goal_publisher.topic_name}] added.')

        self.create_subscription(Faces, '/faces', self.face_list_callback, 2)

        self.last_published_tracking_goal = 0.0
        self.get_logger().info('Node [face_track] initialized (i2head).')
        self.get_logger().info('  Sub: /faces (face_tracker_msgs/Faces)')
        self.get_logger().info('  Pub: /head_move_goal (interface/msg/HeadMovementGoal)')

    def __get_face_area(self, face: Face) -> float:
        width = face.bottom_right.x - face.top_left.x
        height = face.bottom_right.y - face.top_left.y
        return max(0.0, width * height)

    def __select_face_to_track(self, face_list: Sequence[Face]) -> Face | None:
        if not face_list:
            return None
        return max(face_list, key=self.__get_face_area)

    def face_list_callback(self, msg: Faces):
        current_time = self.get_clock().now().nanoseconds / 1e9

        if (current_time - self.last_published_tracking_goal) < self.tracking_goal_min_interval:
            return

        face_to_track = self.__select_face_to_track(list(msg.faces))

        if face_to_track is None:
            return

        width = face_to_track.bottom_right.x - face_to_track.top_left.x
        height = face_to_track.bottom_right.y - face_to_track.top_left.y

        center_x = face_to_track.top_left.x + (width / 2)
        center_y = face_to_track.top_left.y + (height / 2)

        pixel_error_x = center_x - self.middle_x
        pixel_error_y = center_y - self.middle_y

        angle_error_x = pixel_error_x * self.angle_per_pixel
        angle_error_y = pixel_error_y * self.angle_per_pixel

        # Proportional control law: a command is the fraction of the remaining
        # angular error that the next movement step should consume, so the
        # face's angular error shrinks by (1 - centering_gain) per step and the
        # closed loop converges to the image center. The sign convention is
        # shared with HeadMovementNode, whose camera-angle-to-servo
        # coefficients map a positive command to a camera rotation that moves
        # the face toward the center (verified by the physics simulation in
        # tests/test_face_track.py).
        head_pan_target = 0.0
        eye_horizontal_target = 0.0
        eye_vertical_target = 0.0

        if abs(angle_error_x) > self.head_movement_threshold:
            # Large horizontal error - turn the head toward the face
            head_pan_target = angle_error_x * self.centering_gain
        elif abs(angle_error_x) > self.centering_tolerance:
            # Small horizontal error - center the face with the eyes
            eye_horizontal_target = angle_error_x * self.centering_gain
        # Otherwise the horizontal error is within the dead zone.

        # The vertical axis is centered independently of the horizontal one.
        if abs(angle_error_y) > self.centering_tolerance:
            eye_vertical_target = angle_error_y * self.centering_gain

        goal_msg = HeadMovementGoal()
        goal_msg.priority = self.priority_face_track
        goal_msg.head_yaw_pan_target = head_pan_target
        goal_msg.head_pitch_tilt_vertical_target = 0.0
        goal_msg.eye_shift_horizontal_target = eye_horizontal_target
        goal_msg.eye_shift_vertical_target = eye_vertical_target
        goal_msg.duration_nanosecs = 0

        if head_pan_target == 0.0 and eye_horizontal_target == 0.0 and eye_vertical_target == 0.0:
            # The face is already centered - nothing to do.
            return

        self.get_logger().info(
            f'Head yaw= {goal_msg.head_yaw_pan_target:.4f} | '
            f'Eyes [hor= {goal_msg.eye_shift_horizontal_target:.4f}, '
            f'vert= {goal_msg.eye_shift_vertical_target:.4f}]'
        )

        self.goal_publisher.publish(goal_msg)
        self.last_published_tracking_goal = current_time


def main(args=None):
    run_node(FaceTrackNode)


if __name__ == '__main__':
    main()
