from setuptools import setup

package_name = 'byd_bopt_pallet_picker'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yugvir',
    maintainer_email='yugvir@futuristicbots.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'correct_heading = byd_bopt_pallet_picker.correct_heading:main',
            'correct_heading_v2 = byd_bopt_pallet_picker.correct_heading_v2:main',
            'drive_ahead = byd_bopt_pallet_picker.drive_ahead:main',
            'drive_back = byd_bopt_pallet_picker.drive_back:main',
            'spin_left = byd_bopt_pallet_picker.spin_left:main',
            'spin_right = byd_bopt_pallet_picker.spin_right:main',
            'turn_right = byd_bopt_pallet_picker.turn_right:main',
            'drive_for_parking = byd_bopt_pallet_picker.drive_for_parking:main',

            'drive_for_pallet = byd_bopt_pallet_picker.drive_for_pallet:main',
            'drive_to_drop_pallet = byd_bopt_pallet_picker.drive_to_drop_pallet:main',
            'drive_slight_ahead = byd_bopt_pallet_picker.drive_slight_ahead:main',
            'drive_slight_back = byd_bopt_pallet_picker.drive_slight_back:main',
            'spin_slight_left = byd_bopt_pallet_picker.spin_slight_left:main',
            'spin_slight_right = byd_bopt_pallet_picker.spin_slight_right:main',
        ],
    },
)
