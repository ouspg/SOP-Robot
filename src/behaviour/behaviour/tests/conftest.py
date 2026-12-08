import pytest
import rclpy


@pytest.fixture(scope='package', autouse=True)
def rclpy_lifecycle():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()
