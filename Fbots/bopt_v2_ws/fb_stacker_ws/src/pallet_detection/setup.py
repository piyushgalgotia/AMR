from setuptools import setup

package_name = 'pallet_detection'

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
            'pallet_detection = pallet_detection.pallet_detection:main',
            'pallet_detection_tag = pallet_detection.pallet_detection_tag:main',
            'pallet_check = pallet_detection.pallet_check:forktip_main',
            'forktip_check = pallet_detection.forktip_check:main',
            'forktip_check_continuous = pallet_detection.forktip_check_continuous:main',


            'pallet_detection_tag_continuous = pallet_detection.pallet_detection_tag_continuous:main',
        ],
    },
)
