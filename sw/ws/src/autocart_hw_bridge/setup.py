from glob import glob

from setuptools import setup

package_name = 'autocart_hw_bridge'

setup(
    name=package_name,
    version='1.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/test', glob('test/test_vectors.json')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    extras_require={'test': ['pytest']},   # colcon test -> pytest
    maintainer='AutoCart team',
    maintainer_email='autocart@example.com',
    description='AutoCart ESP32 <-> ROS 2 bridge (PROTO 1.1)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge = autocart_hw_bridge.bridge_node:main',
            'scan_mask = autocart_hw_bridge.scan_mask_node:main',
            'fake_esp32 = autocart_hw_bridge.fake_esp32:main',
            'status = autocart_hw_bridge.status_cli:main',
        ],
    },
)
