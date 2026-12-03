from glob import glob

from setuptools import setup

package_name = 'autocart_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'numpy', 'pyyaml'],
    zip_safe=True,
    maintainer='AutoCart team',
    maintainer_email='autocart@example.com',
    description='AutoCart perception nodes',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tag_targets = autocart_perception.tag_targets_node:main',
            'tof_align = autocart_perception.tof_align_node:main',
            'cliff_guard = autocart_perception.cliff_guard_node:main',
            'speed_governor = autocart_perception.speed_governor_node:main',
            'scan_stub = autocart_perception.scan_stub_node:main',
        ],
    },
)
