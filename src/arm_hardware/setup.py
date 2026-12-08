from setuptools import find_packages, setup
from glob import glob
import os


package_name = 'arm_hardware'


setup(
    name=package_name,

    version='0.0.0',

    packages=find_packages(
        exclude=['test']
    ),

    data_files=[

        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        (
            'share/' + package_name,
            ['package.xml']
        ),

        (
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.launch.py')
        ),

    ],

    install_requires=[
        'setuptools'
    ],

    zip_safe=True,

    maintainer='shahd',

    maintainer_email='shahd@todo.todo',

    description=(
        'ROS 2 serial hardware bridge '
        'for a two-servo robotic arm'
    ),

    license='Apache-2.0',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={

        'console_scripts': [

            'serial_bridge = '
            'arm_hardware.serial_bridge:main',

        ],

    },
)

