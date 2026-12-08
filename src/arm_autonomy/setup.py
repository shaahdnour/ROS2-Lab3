from setuptools import find_packages, setup

package_name = 'arm_autonomy'

setup(
    name=package_name,
    version='0.0.0',

    packages=find_packages(exclude=['test']),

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

    maintainer='shahd',

    maintainer_email='shahd@todo.todo',

    description='Autonomous robotic arm control and kinematics',

    license='Apache-2.0',

    extras_require={
        'test': [
            'pytest',
        ],
    },

    entry_points={
        'console_scripts': [

            'forward_kinematics = arm_autonomy.forward_kinematics:main',

            'fk_verification = arm_autonomy.fk_verification:main',

            'inverse_kinematics = arm_autonomy.inverse_kinematics:main',

            'ik_verification = arm_autonomy.ik_verification:main',

            'arm_motion_test = arm_autonomy.arm_motion_test:main',

            'gripper_control_test = arm_autonomy.gripper_control_test:main',

            'pick_and_place_server = arm_autonomy.pick_and_place_server:main',

        ],
    },
)
