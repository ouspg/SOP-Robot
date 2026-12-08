import math
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from face_tracker_msgs.msg import Point2


class MockFace:
    """Minimal mock for Face msg."""

    def __init__(self, x1=0, y1=0, x2=100, y2=100, face_id=0):
        self.top_left = Point2(x=x1, y=y1)
        self.bottom_right = Point2(x=x2, y=y2)
        self.face_id = face_id
        self.diagonal = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


class MockFacesMsg:
    """Minimal mock for Faces msg."""

    def __init__(self, faces=None):
        self.faces = faces if faces else []


class TestGetFaceArea:
    def setup_method(self):
        from behaviour.face_track.node.face_track_node import FaceTrackNode

        self.instance = FaceTrackNode()

    def teardown_method(self):
        self.instance.destroy_node()

    def test_small_face(self):
        face = MockFace(x1=0, y1=0, x2=50, y2=50)
        area = self.instance._FaceTrackNode__get_face_area(face)  # type: ignore[attr-defined]
        assert area == 2500.0

    def test_large_face(self):
        face = MockFace(x1=0, y1=0, x2=500, y2=500)
        area = self.instance._FaceTrackNode__get_face_area(face)  # type: ignore[attr-defined]
        assert area == 250000.0

    def test_zero_area_face(self):
        face = MockFace(x1=10, y1=10, x2=10, y2=10)
        area = self.instance._FaceTrackNode__get_face_area(face)  # type: ignore[attr-defined]
        assert area == 0.0

    def test_negative_coordinates(self):
        face = MockFace(x1=-50, y1=-50, x2=50, y2=50)
        area = self.instance._FaceTrackNode__get_face_area(face)  # type: ignore[attr-defined]
        assert area == 10000.0


class TestSelectFaceToTrack:
    def setup_method(self):
        from behaviour.face_track.node.face_track_node import FaceTrackNode

        self.instance = FaceTrackNode()

    def teardown_method(self):
        self.instance.destroy_node()

    def test_empty_list(self):
        result = self.instance._FaceTrackNode__select_face_to_track([])  # type: ignore[attr-defined]
        assert result is None

    def test_single_face(self):
        face = MockFace(x1=0, y1=0, x2=100, y2=100, face_id=1)
        result = self.instance._FaceTrackNode__select_face_to_track([face])  # type: ignore[attr-defined]
        assert result == face

    def test_largest_face_selected(self):
        small = MockFace(x1=0, y1=0, x2=50, y2=50, face_id=1)
        large = MockFace(x1=0, y1=0, x2=200, y2=200, face_id=2)
        result = self.instance._FaceTrackNode__select_face_to_track([small, large])  # type: ignore[attr-defined]
        assert result.face_id == 2


class TestPixelToAngle:
    def setup_method(self):
        from behaviour.face_track.node.face_track_node import FaceTrackNode

        self.instance = FaceTrackNode()

    def teardown_method(self):
        self.instance.destroy_node()

    def test_center_face_zero_angle(self):
        face = MockFace(x1=620, y1=460, x2=660, y2=500)
        errors = self._calculate_errors(face)
        assert abs(errors[0]) < 0.01
        assert abs(errors[1]) < 0.01

    def test_face_left_of_center(self):
        face = MockFace(x1=100, y1=460, x2=200, y2=500)
        errors = self._calculate_errors(face)
        assert errors[0] < 0

    def test_face_right_of_center(self):
        face = MockFace(x1=1000, y1=460, x2=1100, y2=500)
        errors = self._calculate_errors(face)
        assert errors[0] > 0

    def _calculate_errors(self, face):
        cx = face.top_left.x + (face.bottom_right.x - face.top_left.x) / 2
        cy = face.top_left.y + (face.bottom_right.y - face.top_left.y) / 2
        dx = cx - self.instance.middle_x
        dy = cy - self.instance.middle_y
        return dx * self.instance.angle_per_pixel, dy * self.instance.angle_per_pixel


class TestRoutingDecision:
    """Tests that face_list_callback routes errors correctly:
    - large horizontal error → head pan
    - small horizontal error → eyes
    - vertical error always → eyes
    - head pitch always 0 (no tilt axis)
    """

    def setup_method(self):
        from behaviour.face_track.node.face_track_node import FaceTrackNode

        self.instance = FaceTrackNode()
        self.mock_pub = MagicMock()
        self.instance.goal_publisher = self.mock_pub
        self.instance.last_published_tracking_goal = 0.0

    def teardown_method(self):
        self.instance.destroy_node()

    def test_large_horizontal_triggers_head(self):
        self.instance.face_list_callback(self._make_faces(100, 480))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        assert goal.head_yaw_pan_target != 0.0
        assert goal.eye_shift_horizontal_target == 0.0

    def test_small_horizontal_goes_to_eyes(self):
        # cx=600 -> 0.0299 rad is *below* the 0.03 tolerance (dead zone); use
        # cx=590 -> 0.0374 rad: inside the head threshold, outside the tolerance
        self.instance.face_list_callback(self._make_faces(590, 480))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        assert goal.head_yaw_pan_target == 0.0
        assert goal.eye_shift_horizontal_target != 0.0

    def test_vertical_always_goes_to_eyes(self):
        self.instance.face_list_callback(self._make_faces(640, 200))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        assert goal.eye_shift_vertical_target != 0.0

    def test_head_pitch_always_zero(self):
        self.instance.face_list_callback(self._make_faces(100, 100))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        assert goal.head_pitch_tilt_vertical_target == 0.0

    def test_no_faces_does_not_publish(self):
        self.instance.face_list_callback(MockFacesMsg([]))  # type: ignore[arg-type]
        assert self.mock_pub.publish.call_count == 0

    def _make_faces(self, cx, cy, half_w=20, half_h=20):
        face = MockFace(
            x1=cx - half_w,
            y1=cy - half_h,
            x2=cx + half_w,
            y2=cy + half_h,
        )
        return MockFacesMsg([face])


class TestCenteringMovement:
    """The behavior under test: when a face is detected, the head and eyes
    move so that the face ends up at the center of the image.

    Node -> HeadMovementNode -> hardware contract:

    - face_track computes the signed error in *camera angle*:
      error = (face_center - image_middle) * angle_per_pixel.
    - The command tells HeadMovementNode how much camera angle the next
      movement should consume: head command = error * gain, converted by
      HeadMovementNode to a joint delta (delta = command * coeff) and sent to
      the servos.
    - Head: the servo coefficients are defined as joint_rad = camera_rad *
      coeff (joint limits / camera limits, README), so commanding the error
      rotates the camera by exactly the commanded camera angle; the head's
      15° joint range covers the full 60° camera FOV (gear ratio ~0.25) and
      the i2Head's 30° servo range covers 12° of it.
    - Eyes: the eye servos are 4x geared down, so an eye command moves the
      image by 1/4 of the commanded camera angle.
    - Every joint limit clamps at physical end travel, so a command that
      cannot be fully executed simply moves less.

    These tests are deliberately end-to-end: an earlier implementation negated
    the horizontal command and a second one sized head commands in joint-space
    (15% of the error per step). Both passed every per-field unit test; only
    the closed-loop simulation below exposes them.
    """

    # HeadMovementNode camera-angle-to-servo coefficients (see behaviour README).
    COEFF_HEAD_PAN = -1.04387
    COEFF_HEAD_PITCH = -2.67659
    COEFF_EYE_HORIZONTAL = -2.67659
    COEFF_EYE_VERTICAL = 4.01489

    # HeadMovementNode joint limits in radians (see behaviour README / node
    # parameters) exist but are not needed here: the effector camera travel
    # below already bounds each step.

    # The head servo's usable travel in *camera angle* (rad): the i2Head
    # head servo turns 30 deg (pan 60..120); with 57.3 deg of joint range
    # covering the 60 deg camera FOV, that is 12 deg of camera rotation.
    HEAD_PAN_CAMERA_TRAVEL_RAD = math.radians(12.0)
    # Vertical is a fixed axis on i2Head (pitch commands are ignored).
    HEAD_PITCH_CAMERA_TRAVEL_RAD = 0.0
    # The eye servos turn 80 deg (40..120) with a 4x gear reduction:
    # usable camera travel = 20 deg / 4 = 5 deg.
    EYE_H_CAMERA_TRAVEL_RAD = math.radians(5.0)
    EYE_V_CAMERA_TRAVEL_RAD = math.radians(5.0)

    def setup_method(self):
        from behaviour.face_track.node.face_track_node import FaceTrackNode

        self.instance = FaceTrackNode()
        self.mock_pub = MagicMock()
        self.instance.goal_publisher = self.mock_pub
        self.instance.last_published_tracking_goal = 0.0

    def teardown_method(self):
        self.instance.destroy_node()

    @staticmethod
    def _effector_shift(command, gear_ratio, travel_rad):
        """Camera angle (rad) the hardware actually rotates for a command.

        A command is a camera angle; the hardware consumes at most its travel
        window, and gear_ratio scales eye commands to their smaller optical
        travel (head = 1.0, eyes = 1/4).
        """
        return math.copysign(
            min(abs(command) * gear_ratio, travel_rad),
            command,
        )

    def _apply_goal(self, goal, cx, cy):
        """Simulate HeadMovementNode + hardware moving by `goal` and return
        the new face center in pixels.

        The commanded angle is a camera angle the camera should rotate toward
        the face; rotating toward the face moves the face toward the image
        center by exactly the commanded camera angle (a positive command moves
        a face right of center left).
        """
        head_cam_x = self._effector_shift(
            goal.head_yaw_pan_target, 1.0, self.HEAD_PAN_CAMERA_TRAVEL_RAD
        )
        eye_cam_x = self._effector_shift(
            goal.eye_shift_horizontal_target, 0.25, self.EYE_H_CAMERA_TRAVEL_RAD
        )
        eye_cam_y = self._effector_shift(
            goal.eye_shift_vertical_target, 0.25, self.EYE_V_CAMERA_TRAVEL_RAD
        )
        cx -= (head_cam_x + eye_cam_x) / self.instance.angle_per_pixel
        cy -= eye_cam_y / self.instance.angle_per_pixel
        return cx, cy

    def test_head_goal_moves_camera_toward_face(self):
        # Face right of center -> positive head command turns the camera
        # toward it, moving the face left toward the center.
        self.instance.face_list_callback(self._make_faces(1100, 480))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        cx, _cy = self._apply_goal(goal, 1100, 480)
        assert cx < 1100

    def test_eye_goals_move_camera_toward_face(self):
        # Face left and below center -> eye commands must shift the face
        # right and up toward the center.
        self.instance.face_list_callback(self._make_faces(500, 700))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        cx, cy = self._apply_goal(goal, 500, 700)
        assert cx > 500
        assert cy < 700

    def test_face_within_tolerance_does_not_publish(self):
        # Face centered within the tolerance -> no movement command. (Note: the
        # vertical axis keeps its own dead zone independent of the horizontal
        # one, but a fully-centered face with both errors inside the tolerance
        # must not publish.)
        self.instance.face_list_callback(  # type: ignore[arg-type]
            self._make_faces(640, 480 + 20)
        )
        assert self.mock_pub.publish.call_count == 0

    def test_centering_gain_scales_eye_movement(self):
        self.instance.face_list_callback(self._make_faces(590, 480))  # type: ignore[arg-type]
        goal = self.mock_pub.publish.call_args[0][0]
        expected_error_x = (590 - self.instance.middle_x) * self.instance.angle_per_pixel
        assert goal.eye_shift_horizontal_target == pytest.approx(
            expected_error_x * self.instance.centering_gain
        )

    def test_gain_stays_in_convergent_range(self):
        # A gain of 0 would never move; above 1 would overshoot every cycle.
        assert 0.0 < self.instance.centering_gain < 1.0

    def test_repeated_goals_converge_to_center(self):
        """Closes the control loop on a simulated robot: publish a goal, let
        the simulated hardware move the face by exactly what HeadMovementNode
        would command, and feed the next frame back in. The face must reach
        the center and the node must then stop publishing."""
        cx, cy = 1040.0, 680.0  # face starts far off-center (right and below)
        start_error = math.hypot(cx - 640, cy - 480)
        goals = 0
        for _ in range(200):
            self.instance.last_published_tracking_goal = 0.0
            self.mock_pub.reset_mock()
            # Face center stays a float: quantizing to whole pixels would
            # create an extra +/-0.5 px dead zone of its own.
            self.instance.face_list_callback(  # type: ignore[arg-type]
                self._make_faces(cx, cy)
            )
            if self.mock_pub.publish.call_count == 0:
                break
            goal = self.mock_pub.publish.call_args[0][0]
            prev = (cx, cy)
            cx, cy = self._apply_goal(goal, cx, cy)
            error_px = math.hypot(cx - 640, cy - 480)
            assert error_px < math.hypot(prev[0] - 640, prev[1] - 480) + 1e-9, (
                'The centering loop diverged: the commanded movement moved the face '
                'away from the image center. Check the error-sign convention in '
                'face_track_node.py against the coefficients in head_movement_node.'
            )
            goals += 1

        assert goals > 0, 'no movement was ever commanded toward the off-center face'
        assert goals < 50, f'centering took too many goals: {goals}'
        # The loop stopped because the face reached the centering dead zone:
        # each axis is independently inside the tolerance (the node only
        # commands movement per-axis, so per-axis is the contract).
        final_error_x = abs(cx - self.instance.middle_x) * self.instance.angle_per_pixel
        final_error_y = abs(cy - self.instance.middle_y) * self.instance.angle_per_pixel
        assert final_error_x <= self.instance.centering_tolerance
        assert final_error_y <= self.instance.centering_tolerance
        assert math.hypot(cx - 640, cy - 480) < start_error

    def _make_faces(self, cx, cy, half_w=20, half_h=20):
        if isinstance(cx, float) or isinstance(cy, float):
            # Float simulation geometry: Point2 is int-typed and would quantize
            # the face to whole pixels, adding its own +/-0.5 px dead zone.
            return MockFacesMsg(
                [
                    SimpleNamespace(
                        top_left=SimpleNamespace(x=cx - half_w, y=cy - half_h),
                        bottom_right=SimpleNamespace(x=cx + half_w, y=cy + half_h),
                    )
                ]
            )
        face = MockFace(
            x1=cx - half_w,
            y1=cy - half_h,
            x2=cx + half_w,
            y2=cy + half_h,
        )
        return MockFacesMsg([face])
