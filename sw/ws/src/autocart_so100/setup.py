from glob import glob

from setuptools import setup

package_name = 'autocart_so100'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='AutoCart team',
    maintainer_email='autocart@example.com',
    description='SO-ARM100 module: STS3215 driver, calibration jig, kinematics and verified waypoint chains',
    license='MIT',
    entry_points={
        'console_scripts': [
            'so100_driver = autocart_so100.driver_node:main',
            'so100_calibrate = autocart_so100.calibrate:main',
            'head_driver = autocart_so100.head_driver_node:main',
            'head_calibrate = autocart_so100.head_calibrate:main',
        ],
    },
)
