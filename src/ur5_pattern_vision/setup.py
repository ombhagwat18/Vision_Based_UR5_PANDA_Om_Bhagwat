import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ur5_pattern_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Om Bhagwat',
    maintainer_email='user@example.com',
    description='OpenCV pattern recognition for the UR5 wrist camera',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pattern_recognizer_node = ur5_pattern_vision.pattern_recognizer_node:main',
            'observation_mover_node = ur5_pattern_vision.observation_mover_node:main',
        ],
    },
)