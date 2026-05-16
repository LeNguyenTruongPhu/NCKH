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
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models/quadrotor'), glob('models/quadrotor/*')),
        (os.path.join('share', package_name, 'models/gate'), glob('models/gate/*.sdf')),
        (os.path.join('share', package_name, 'models/gate/materials/textures'),
            glob('models/gate/materials/textures/*')),
        (os.path.join('share', package_name, 'models/tree'), glob('models/tree/*')),
        (os.path.join('share', package_name, 'models/tree_pine'), glob('models/tree_pine/*')),
        (os.path.join('share', package_name, 'models/tree_bush'), glob('models/tree_bush/*')),
        (os.path.join('share', package_name, 'models/rock'), glob('models/rock/*')),
        (os.path.join('share', package_name, 'models/grass_patch'), glob('models/grass_patch/*')),
        (os.path.join('share', package_name, 'models/ground'), glob('models/ground/*')),
        (os.path.join('share', package_name, 'models/dhtl_sign/materials/textures'),
            glob('models/dhtl_sign/materials/textures/*')),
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
            'mpc_node_gate = mpc_drone.mpc_node_gate:main',
            'mpc_node_px4 = mpc_drone.mpc_node_px4:main',  
            'mpc_node_px4_gate = mpc_drone.mpc_node_px4_gate:main',
            'gate_spawner = mpc_drone.gate_spawner:main',
            'gate_publisher = mpc_drone.gate_publisher:main',
            'gate_mover = mpc_drone.gate_mover:main',
            'gate_detector = mpc_drone.gate_detector:main',
            'scenery_spawner = mpc_drone.scenery_spawner:main',
        ],
    },
)
