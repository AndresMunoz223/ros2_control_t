from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'agv_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),            
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        # the map lives in config/map, so it has to be installed explicitly:
        # a flat glob over config/ matches only the directory and installs nothing
        (os.path.join('share', package_name, 'config', 'map'), glob(os.path.join('config', 'map', '*')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eia',
    maintainer_email='andresfmc223@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'position_controller_pose = agv_navigation.position_controler_node_pose:main',
            'position_controller_path = agv_navigation.position_controler_node_path:main',
            'goal_pose_selector = agv_navigation.goal_pose_selector:main',
            'a_star = agv_navigation.gbfs_node:main'
            ],
    },
)
