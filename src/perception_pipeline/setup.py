from glob import glob

from setuptools import find_packages, setup

package_name = 'perception_pipeline'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jin Wei Lim',
    maintainer_email='jwl3g14@users.noreply.github.com',
    description='Camera-to-grasp perception pipeline for ROS 2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = perception_pipeline.nodes.camera:main',
            'depth_node = perception_pipeline.nodes.depth:main',
            'detector_node = perception_pipeline.nodes.detector:main',
            'tracker_node = perception_pipeline.nodes.tracker:main',
            'teleop_node = perception_pipeline.nodes.teleop:main',
            'object_estimator_node = perception_pipeline.nodes.object_estimator:main',
            'grasp_node = perception_pipeline.nodes.grasp:main',
            'viz_node = perception_pipeline.nodes.viz:main',
        ],
    },
)
