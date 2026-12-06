from setuptools import find_packages, setup

package_name = 'driver_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gwc2027',
    maintainer_email='gwc2027@example.com',
    description='gwc2027 hardware interface package',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_node = driver_control.imu_node:main',
            'chassis_node = driver_control.chassis_node:main',
        ],
    },
)
