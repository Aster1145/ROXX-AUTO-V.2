from setuptools import setup

package_name = 'airmouse_fc_bridge'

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
    description='pymavlink 2 bridge to ArduPilot (serial/UDP) + ROXX GCS telemetry relay.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mavlink_bridge_node = airmouse_fc_bridge.mavlink_bridge_node:main',
            'gcs_telemetry_relay = airmouse_fc_bridge.gcs_telemetry_relay:main',
        ],
    },
)
