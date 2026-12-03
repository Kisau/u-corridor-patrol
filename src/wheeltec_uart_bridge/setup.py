from glob import glob
from setuptools import setup

package_name = 'wheeltec_uart_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yu',
    maintainer_email='yu@todo.todo',
    description='WheelTec STM32 UART command and feedback bridge.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheeltec_uart_bridge_node = wheeltec_uart_bridge.wheeltec_uart_bridge_node:main',
        ],
    },
)
