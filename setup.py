from setuptools import setup
import os
from glob import glob

package_name = 'r5a_car'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('lib', package_name), []),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@r5a',
    description='R5A C30D chassis + LD14P lidar ROS2 nodes',
    license='MIT',
    entry_points={
        'console_scripts': [
            'c30d_driver = r5a_car.c30d_driver:main',
            'ld14p_driver = r5a_car.ld14p_driver:main',
            'avoidance = r5a_car.avoidance:main',
            'web_bridge = r5a_car.web_bridge:main',
        ],
    },
)
