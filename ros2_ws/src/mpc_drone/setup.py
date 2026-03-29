from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mpc_drone'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'models/quadrotor'), glob('models/quadrotor/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dinhhung',
    maintainer_email='dinhhung@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mpc_node = mpc_drone.mpc_node:main',
            'mpc_node_px4 = mpc_drone.mpc_node_px4:main',  
            'mpc_node_px4_gate = mpc_drone.mpc_node_px4_gate:main',
            'gate_publisher = mpc_drone.gate_publisher:main',
            'gate_mover = mpc_drone.gate_mover:main',
        ],
    },
)
