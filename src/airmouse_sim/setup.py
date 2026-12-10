from setuptools import setup

package_name = 'airmouse_sim'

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
    description='15x15 m maze simulator: raycast LiDAR, mock VIO and Spatial-YOLO.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_maze_harness = airmouse_sim.sim_maze_harness:main',
        ],
    },
)
