from setuptools import find_packages, setup

package = 'abhishekbot_perception'
setup(
    name=package,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    description=('Detect objects and the loading bay, '
                 'then use the jaws or forks to deliver each load.'),
    entry_points={'console_scripts': [
        'large_sphere = abhishekbot_perception.large_sphere:main',
        'search_sphere = abhishekbot_perception.search:main',
        'detect_bay = abhishekbot_perception.bay:main',
        'blue_pick = abhishekbot_perception.blue_pick:main',
        'pick_place = abhishekbot_perception.pick_place:main',
        'wait_for_map = abhishekbot_perception.wait_for_map:main',
        'payload_scan = abhishekbot_perception.payload_scan:main',
    ]},
)
