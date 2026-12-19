import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'bot_autonomy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='akt',
    maintainer_email='adithyakrishnat.004@gmail.com',
    description='Autonomy for the bot: finds the objects with the LiDAR and camera, and delivers them',
    license='MIT',
    entry_points={
        'console_scripts': [
            'object_detector = bot_autonomy.object_detector:main',
            'mission = bot_autonomy.mission:main',
        ],
    },
)
