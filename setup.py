import os

from glob import glob
from setuptools import find_packages, setup

package_name = 'openarm_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'model') , glob(os.path.join('model',  '*.urdf'))),
        (os.path.join('share', package_name, 'model') , glob(os.path.join('model',  '*.xml'))),
        (os.path.join('share', package_name, 'model', 'meshes') , glob(os.path.join('model', 'meshes',  '*')))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='umeow',
    maintainer_email='umeow0716',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sim_control = openarm_control.sim_control_node:main',
            'ee_control = openarm_control.ee_control_node:main'
        ],
    },
)
