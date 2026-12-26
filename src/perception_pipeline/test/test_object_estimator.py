"""Checks the object estimator's 3D geometry against scenes with a known answer."""

import numpy as np
import pytest
import rclpy
from vision_msgs.msg import Detection2D

from perception_pipeline.nodes.object_estimator.object_estimator_node import ObjectEstimatorNode

SIZE = (0.10, 0.20)            # every object is 10 x 20 cm
NEAR, FAR = 0.5, 1.0           # meters


@pytest.fixture(scope='module')
def node():
    rclpy.init()
    node = ObjectEstimatorNode()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def view(node, u, distance):
    """2D box of an object centered at pixel column u, as the camera would see it."""
    det = Detection2D()
    det.bbox.center.position.x = float(u)
    det.bbox.center.position.y = node.cy
    det.bbox.size_x = SIZE[0] * node.fx / distance
    det.bbox.size_y = SIZE[1] * node.fy / distance
    return det


def scene(near_value, far_value):
    """Depth image with the near object on the left half and the far one on the right."""
    depth = np.full((480, 640), near_value, np.float32)
    depth[:, 320:] = far_value
    return depth


@pytest.mark.parametrize('inverse_depth, depth_scale, depth', [
    (True, NEAR, scene(1.0, NEAR / FAR)),   # MiDaS style: 1 at the closest point, less further away
    (False, 1.0, scene(NEAR, FAR)),         # depth camera: meters
])
def test_distance_and_size(node, inverse_depth, depth_scale, depth):
    node.inverse_depth, node.depth_scale = inverse_depth, depth_scale

    near = node.estimate_object_state(view(node, 160, NEAR), depth)
    far = node.estimate_object_state(view(node, 480, FAR), depth)

    assert near.position[2] == pytest.approx(NEAR, rel=1e-3)
    assert far.position[2] == pytest.approx(FAR, rel=1e-3)
    # Same real size, whatever the distance
    assert near.dimensions[:2] == pytest.approx(SIZE, rel=1e-3)
    assert far.dimensions[:2] == pytest.approx(SIZE, rel=1e-3)
    # Left and right of the optical axis
    assert near.position[0] < 0 < far.position[0]


def test_projection_round_trip(node):
    u, v, z = 200.0, 300.0, 0.8
    node.depth_scale = 1.0
    x, y, _ = node.pixel_to_3d(u, v, z)
    assert (x * node.fx / z + node.cx, y * node.fy / z + node.cy) == pytest.approx((u, v))
