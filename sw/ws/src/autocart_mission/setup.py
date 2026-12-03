from glob import glob

from setuptools import setup

package_name = 'autocart_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='AutoCart team',
    maintainer_email='autocart@example.com',
    description='AutoCart order mission state machine + REST stub',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission = autocart_mission.mission_node:main',
        ],
    },
)
