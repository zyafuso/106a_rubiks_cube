from setuptools import setup
import os
from glob import glob

package_name = 'perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@berkeley.edu',
    description='Perception package',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'process_pointcloud = perception.process_pointcloud:main',
            'mock_camera = perception.mock_camera:main',
            'sensor_fusion_node = perception.fusion_sense:main',
            'fused_cloud_generator = perception.fused_cloud_generator:main',
            'extrinsic_calibrator = perception.extrinsic_calibrator:main',
            'intrinsic_calibrator = perception.intrinsic_calibrator:main',
        ],
    },
)