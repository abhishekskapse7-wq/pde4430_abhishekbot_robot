from setuptools import find_packages, setup

package_name = 'abhishekbot_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abhishekmdx',
    maintainer_email='AK3015@live.mdx.ac.uk',
    description='Drive AbhishekBot, operate both jaws and stop the base on stale commands.',
    license='Unspecified',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'teleop_with_flaps = abhishekbot_teleop.teleop_with_flaps:main',
            'check_forks = abhishekbot_teleop.check_forks:main',
            'check_control = abhishekbot_teleop.check_control:main',
            'gripper_targets = abhishekbot_teleop.gripper_targets:main',
            'drive_watchdog = abhishekbot_teleop.drive_watchdog:main',
        ],
    },
)
