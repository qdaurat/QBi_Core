from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'qbi_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='qdaurat',
    maintainer_email='qdaurat@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hardware_node = qbi_hardware.hardware_node:main',
            'pushup_node = qbi_hardware.pushup_node:main',
            'wide_stance = qbi_hardware.wide_stance:main',
            'marching_node = qbi_hardware.marching_node:main',
            'walking_node = qbi_hardware.walking_node:main',
            'feetech_cli = qbi_hardware.Feetech.cli:main',
        ],
    },
)
