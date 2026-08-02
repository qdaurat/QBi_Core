from setuptools import find_packages, setup

package_name = 'qbi_behavior'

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
    maintainer='qdaurat',
    maintainer_email='qdaurat@gmail.com',
    description='High-level QBi behaviors: search, follow, interact',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'looking_for_person = qbi_behavior.looking_for_person:main',
            'following_person = qbi_behavior.following_person:main',
        ],
    },
)
