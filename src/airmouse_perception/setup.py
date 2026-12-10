from setuptools import setup

package_name = 'airmouse_perception'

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
    description='OAK-D Lite DepthAI bridge (stereo/IMU/Spatial-YOLO/MJPEG) and Basalt VIO wrapper.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'oakd_bridge_node = airmouse_perception.oakd_bridge_node:main',
            'basalt_wrapper_node = airmouse_perception.basalt_wrapper_node:main',
        ],
    },
)
