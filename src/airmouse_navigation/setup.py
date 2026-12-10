from setuptools import setup

package_name = 'airmouse_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team Roxx Air Vehicles',
    maintainer_email='team@roxx-airvehicles.example',
    description='WFD+A* exploration planner, pure-pursuit follower and mission FSM.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wfd_astar_planner = airmouse_navigation.wfd_astar_planner:main',
            'path_follower_node = airmouse_navigation.path_follower_node:main',
            'mission_manager = airmouse_navigation.mission_manager:main',
        ],
    },
)
