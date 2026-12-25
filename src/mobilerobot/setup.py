import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mobilerobot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tien',
    maintainer_email='tdo3539@gmail.com',
    description='Mobile robot Gazebo Harmonic simulation package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'wheel_teleop = mobilerobot.wheel_teleop:main',
            'wheel_odometry = mobilerobot.wheel_odometry:main',
            'go_to_goal = mobilerobot.go_to_goal:main',
            'obstacle_avoidance = mobilerobot.obstacle_avoidance:main',
            'wander_avoidance = mobilerobot.wander_avoidance:main',
        ],
    },
)
