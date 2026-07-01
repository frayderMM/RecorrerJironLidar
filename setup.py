import os
from glob import glob
from setuptools import setup

package_name = 'capytown_lidar_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Bray',
    maintainer_email='bray@example.com',
    description='Navegacion autonoma por pasillo con LiDAR 2D (centrado + evasion reactiva), odometria como respaldo.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_nav_node = capytown_lidar_nav.lidar_nav_node:main',
        ],
    },
)
