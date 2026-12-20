from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'tpbmo_swarm'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='siddhardha',
    maintainer_email='siddhardha@local.dev',
    description='TP-BMO and BMO multi-TurtleBot swarm light localization in Gazebo Harmonic.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tpbmo_controller = tpbmo_swarm.tpbmo_controller:main',
            'generate_plots = tpbmo_swarm.generate_plots:main',
            'run_benchmarks = tpbmo_swarm.run_benchmarks:main',
        ],
    },
)
