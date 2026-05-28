from setuptools import find_packages, setup


package_name = 'stacker_lift_control'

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
    maintainer='fbots',
    maintainer_email='fbots@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lift_controller = stacker_lift_control.lift_controller:main',
            'lift_controller_v2 = stacker_lift_control.lift_controller_v2:main',
        ],
    },
)
