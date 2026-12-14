from setuptools import find_packages, setup

package_name = 'abhishekbot_navigation'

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
    description='Run a two-goal Nav2 Simple Commander trial on the saved arena map.',
    license='Unspecified',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'two_goals = abhishekbot_navigation.two_goals:main'
        ],
    },
)
