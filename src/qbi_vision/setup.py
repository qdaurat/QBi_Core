from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'qbi_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='qdaurat',
    maintainer_email='qdaurat@gmail.com',
    description='Vision pipeline: camera calibration, human detection, tracking',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vision_node = qbi_vision.vision_node:main',
            'calibrate_camera = qbi_vision.scripts.calibrate_camera:main',
        ],
    },
)
