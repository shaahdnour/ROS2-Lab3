from setuptools import find_packages, setup

package_name = 'arm_controller'

setup(

    name=package_name,

    version='0.0.1',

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

    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='Project Team',

    maintainer_email='maintainer@example.com',

    description='ROS 2 robotic arm controller and GUI',

    license='TODO',

    entry_points={

        'console_scripts': [

            'trajectory_publisher = arm_controller.trajectory_publisher:main',

            'arm_gui = arm_controller.arm_gui:main',

        ],

    },

)

