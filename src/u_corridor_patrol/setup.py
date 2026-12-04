from glob import glob
from setuptools import setup

package_name = 'u_corridor_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yu',
    maintainer_email='yu@todo.todo',
    description='Conservative U-corridor patrol controller for WheelTec.',
    license='TODO',
    entry_points={
        'console_scripts': ['corridor_patrol = u_corridor_patrol.corridor_node:main'],
    },
)
