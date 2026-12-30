import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'pattern_coordinator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Om Bhagwat',
    maintainer_email='user@example.com',
    description='Runs request, draw, observe, recognise, compare rounds',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'coordinator_node = pattern_coordinator.coordinator_node:main',
        ],
    },
)