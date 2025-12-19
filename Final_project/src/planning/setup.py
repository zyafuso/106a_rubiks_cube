import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ee106a-tah',
    maintainer_email='danielmunicio360@gmail.com',
    description='Lab 7 Planning Package',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'main = planning.main:main',
            'static_tf_transform = planning.static_tf_transform:main',
            'ik = planning.ik:main',
            'transform_cube_pose = planning.transform_cube_pose:main',
        ],
    },
)
