import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'pon_gxh_tuzjelzo_kozpont'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='matepongracz03',
    maintainer_email='mate.pongracz03@gmail.com',
    description='Mobilrobotos hoterkep-epito szimulacio ROS 2 alatt',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'szimulacio_node = pon_gxh_tuzjelzo_kozpont.szimulacio_node:main',
            'hoterkep_epito_node = pon_gxh_tuzjelzo_kozpont.hoterkep_epito_node:main',
            'riaszto_node = pon_gxh_tuzjelzo_kozpont.riaszto_node:main',
        ],
    },
)
