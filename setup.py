from setuptools import setup
import os
from glob import glob

package_name = 'traffic_robot'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        # ament index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # package.xml
        ('share/' + package_name, ['package.xml']),
        # launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        # worlds
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        # urdf / xacro
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.xacro') + glob('urdf/*.urdf')),
        # config  (nav2 params, map, rviz)
        (os.path.join('share', package_name, 'config'),
            glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Traffic robot delivery simulation – single package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # Traffic light state machine
            'traffic_light_controller = traffic_robot.traffic_light_controller:main',
            # Delivery mission behavior
            'robot_behavior = traffic_robot.robot_behavior:main',
        ],
    },
)
