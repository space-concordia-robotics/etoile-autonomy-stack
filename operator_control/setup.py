from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'operator_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='Etoile Autonomy Stack',
    maintainer_email='maintainer@todo.todo',
    description='Joystick teleop for the Etoile rover.',
    license='GPL-3.0-or-later',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rover_vkb = operator_control.rover_vkb:main',
            'rover_ps4 = operator_control.rover_ps4:main',
            'joy_button_probe = operator_control.joy_button_probe:main',
            'joy_button_probe_ps4 = operator_control.joy_button_probe_ps4:main',
            'ps4_calibrate = operator_control.ps4_calibrate:main',
        ],
    },
)
