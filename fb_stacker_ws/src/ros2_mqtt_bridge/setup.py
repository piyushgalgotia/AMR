from setuptools import setup

package_name = 'ros2_mqtt_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shubhisingh',
    maintainer_email='shubhi@futuristicsbots.com',
    description='ROS 2 to MQTT bridge for robot state communication',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mqtt_bridge = ros2_mqtt_bridge.mqtt_bridge:main',
        ],
    },
)
