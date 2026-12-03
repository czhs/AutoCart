from glob import glob

from setuptools import setup

package_name = 'autocart_sim_bridge'

setup(
    name=package_name,
    version='1.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'mujoco', 'numpy', 'pyyaml'],
    zip_safe=True,
    extras_require={'test': ['pytest']},   # colcon test -> pytest
    maintainer='AutoCart team',
    maintainer_email='autocart@example.com',
    description='AutoCart MuJoCo sim behind the hardware ROS interface',
    license='MIT',
    entry_points={
        'console_scripts': [
            'autocart_sim = autocart_sim_bridge.sim_node:main',
            'fil_standin = autocart_sim_bridge.fil_standin:main',
        ],
    },
)
