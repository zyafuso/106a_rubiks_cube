from setuptools import setup
import os
from glob import glob

package_name = 'usb_cam'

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
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='Simple USB Camera Driver',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'usb_cam_node = usb_cam.camera_node:main',
        ],
    },
)