"""
i2e_webcam_node.py

This Module implements i2eyes Webcam Sensor Node
"""

import cv2
from core.sensor import SensorBase, SensorNodeBase
from core.util import run_node
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

bridge = CvBridge()


class I2eCv2Webcam:
    """
    cv2Webcam wrapper
    """

    def __init__(
        self,
        video_in: int | str,
        width: int,
        height: int,
        fps: int,
        node: Node | None = None,
    ):
        # Some OpenCV builds omit the optional Python logging API.
        set_log_level = getattr(cv2, 'setLogLevel', None)
        if callable(set_log_level):
            set_log_level(2)

        self.node = node
        self.capture = cv2.VideoCapture(video_in)

        if not self.is_valid():
            if self.node:
                self.node.get_logger().error(f'Cannot open webcam at index {video_in}!')
            return

        if self.node:
            self.node.get_logger().info(f'Webcam opened at index {video_in}')

        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.capture.set(cv2.CAP_PROP_FPS, fps)
        fourcc_fn = getattr(cv2, 'VideoWriter_fourcc', cv2.VideoWriter.fourcc)
        self.capture.set(cv2.CAP_PROP_FOURCC, fourcc_fn('M', 'J', 'P', 'G'))
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def is_valid(self) -> bool:
        return self.capture.isOpened()

    def close(self) -> None:
        if not self.is_valid():
            return

        self.capture.release()
        cv2.destroyAllWindows()


class I2eWebcamSensor(SensorBase):
    """
    i2eyes Sensor for webcam Image
    """

    # pylint: disable=too-few-public-methods

    def __init__(self, sensor_name: str, node: Node) -> None:
        super().__init__(sensor_name, node)

        topic_name = str(self.node.get_parameter('topic_name').value or '/i2e_webcam')
        raw_camera_index = self.node.get_parameter('camera_index').value
        camera_index: int | str = 0 if raw_camera_index is None else raw_camera_index
        camera_width = int(self.node.get_parameter('camera_width').value or 1280)
        camera_height = int(self.node.get_parameter('camera_height').value or 960)
        camera_fps = int(self.node.get_parameter('camera_fps').value or 30)

        self.node.get_logger().info(
            f'Webcam config: index={camera_index}, '
            f'{camera_width}x{camera_height} @ {camera_fps}fps, '
            f'topic={topic_name}'
        )

        self.publisher = self.node.create_publisher(Image, topic_name, 1)
        self.webcam = I2eCv2Webcam(camera_index, camera_width, camera_height, camera_fps, node)

    def read(self) -> None:
        if not self.webcam.is_valid():
            self.node.get_logger().error('Webcam not valid, skipping read')
            return

        try:
            success, frame = self.webcam.capture.read()
            if not success or frame is None:
                self.node.get_logger().warn('Failed to read frame from webcam')
                return
        except Exception as e:
            self.node.get_logger().error(f'Webcam read error: {e}')
            return

        try:
            data = bridge.cv2_to_imgmsg(frame, 'bgr8')
            self.publisher.publish(data)
        except Exception as e:
            self.node.get_logger().error(f'Publish error: {e}')


class I2eWebcamNode(SensorNodeBase):
    """
    i2eyes Node for handling webcam sensor
    """

    def __init__(self, *args, **kwargs) -> None:
        super().__init__('i2e_webcam', *args, **kwargs)

        self.declare_parameter('topic_name', '/i2e_webcam')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('camera_width', 1280)
        self.declare_parameter('camera_height', 960)
        self.declare_parameter('camera_fps', 30)

        self.add_sensor('webcam', I2eWebcamSensor)

        camera_fps = int(self.get_parameter('camera_fps').value or 30)
        self.timer = self.create_timer(1 / camera_fps, self.read_sensors)


def main():
    """
    Run I2eWebcamNode
    """
    run_node(I2eWebcamNode)
