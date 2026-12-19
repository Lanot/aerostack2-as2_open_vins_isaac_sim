from glob import glob
from setuptools import find_packages, setup

package_name = 'as2_open_vins_isaac_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),

        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),

        ('share/' + package_name + '/config/rviz', glob('config/rviz/*.rviz')),

        # quad-iris
        ('share/' + package_name + '/meshes', glob('meshes/*.dae')),
        ('share/' + package_name + '/config/quad-iris', glob('config/quad-iris/*.yaml')),
        ('share/' + package_name + '/config/quad-iris/mono', glob('config/quad-iris/mono/*.yaml')),
        ('share/' + package_name + '/config/quad-iris/stereo', glob('config/quad-iris/stereo/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tolik',
    maintainer_email='lanot.biz@gmail.com',
    description='OpenVINS integration for Aerostack2 and Isaac Sim',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gps_to_tf = as2_open_vins_isaac_sim.gps_to_tf:main',
        ],
    },
)
