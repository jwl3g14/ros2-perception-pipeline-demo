#!/usr/bin/env python3
"""
Launch the perception pipeline: tracker + depth -> object estimator -> grasp -> viz.

Usage:
  ros2 launch perception_pipeline perception.launch.py                 # camera of the simulated arm
  ros2 launch perception_pipeline perception.launch.py source:=image   # photo of a shop shelf, no simulator
  ros2 launch perception_pipeline perception.launch.py source:=webcam fx:=600 fy:=600 cx:=320 cy:=240
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Settings that depend on the image source. Each one can be overridden on the command line.
SOURCES = {
    # Camera in robot.urdf.xacro: 640x480, 80 deg horizontal FOV. From the arm's starting pose the
    # shelf front is 0.6 m away. The simulated cans are not in the drinks model, so this uses stock
    # YOLOv8n, which Ultralytics downloads on first use.
    'gazebo': {
        'model_path': '/ros_ws/external_data/models/yolov8n.pt',
        'confidence': 0.3,
        'fx': 381.36, 'fy': 381.36, 'cx': 320.5, 'cy': 240.5,
        'depth_scale': 0.6,
    },
    # data/test_images: phone photos (25 mm equivalent lens) cropped to 1280x960. depth_scale is
    # set so that a 500 ml bottle comes out about 23 cm tall.
    'image': {
        'model_path': '/ros_ws/models/cold_drinks.pt',
        'confidence': 0.5,
        'fx': 1232.6, 'fy': 1232.6, 'cx': 640.0, 'cy': 260.7,
        'depth_scale': 0.47,
    },
    # Placeholder intrinsics: calibrate your camera and pass its values.
    'webcam': {
        'model_path': '/ros_ws/models/cold_drinks.pt',
        'confidence': 0.5,
        'fx': 600.0, 'fy': 600.0, 'cx': 320.0, 'cy': 240.0,
        'depth_scale': 1.0,
    },
}


def launch_setup(context, *args, **kwargs):
    """Build the nodes once the launch arguments are known."""
    source = LaunchConfiguration('source').perform(context)
    if source not in SOURCES:
        raise RuntimeError(f"Unknown source '{source}'. Use one of: {', '.join(SOURCES)}")

    settings = dict(SOURCES[source])
    for key, default in settings.items():
        value = LaunchConfiguration(key).perform(context)
        if value:
            settings[key] = type(default)(value)
    intrinsics = {key: settings[key] for key in ('fx', 'fy', 'cx', 'cy')}

    def node(executable, **params):
        return Node(package='perception_pipeline', executable=executable,
                    parameters=[params] if params else [], output='screen')

    nodes = []
    if source == 'image':
        nodes.append(node('camera_node', source='sim',
                          image_path=LaunchConfiguration('image_path').perform(context)))
    elif source == 'webcam':
        nodes.append(node('camera_node', source='webcam'))

    return nodes + [
        node('tracker_node', model_path=settings['model_path'],
             confidence_threshold=settings['confidence']),
        node('depth_node'),
        node('object_estimator_node', depth_scale=settings['depth_scale'], **intrinsics),
        node('grasp_node', **intrinsics),
        node('viz_node', **intrinsics),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='gazebo',
                              description='Where images come from: gazebo, image or webcam'),
        DeclareLaunchArgument('image_path',
                              default_value='/ros_ws/data/test_images/shelf_soft_drinks.jpg',
                              description='Photo to use with source:=image'),
        *[DeclareLaunchArgument(key, default_value='',
                                description=f'Override {key} for the chosen source')
          for key in SOURCES['gazebo']],
        OpaqueFunction(function=launch_setup),
    ])
