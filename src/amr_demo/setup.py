import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf') + glob('urdf/*.xacro')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/meshes', glob('meshes/*.stl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='AMR mobile-manipulation demo: mecanum base, Nav2, task executive',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'counter_publisher = amr_demo.counter_publisher:main',
		'counter_subscriber = amr_demo.counter_subscriber:main',
		'fake_lidar = amr_demo.fake_lidar:main',
                'keyboard_teleop = amr_demo.keyboard_teleop:main',
                'obstacle_avoidance = amr_demo.obstacle_avoidance:main',
                'mission_executive = amr_demo.mission_executive:main',
                'send_task = amr_demo.send_task:main',
                'red_object_detector = amr_demo.red_object_detector:main',
                'colour_object_detector = amr_demo.colour_object_detector:main',
                'manipulation_server = amr_demo.manipulation_server:main',
        ],
    },
)
