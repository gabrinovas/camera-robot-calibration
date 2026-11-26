# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

from setuptools import find_packages, setup

package_name = 'camera_robot_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['config/*.yaml']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Gabriel Novas',
    maintainer_email='gabriel.novas@aimen.es',
    description='Robot- and camera-agnostic intrinsic and camera-robot calibration',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hand_eye_report = camera_robot_calibration.cli.hand_eye_report:main',
            'intrinsic_report = camera_robot_calibration.cli.intrinsic_report:main',
            'make_board = camera_robot_calibration.cli.make_board:main',
        ],
    },
)
