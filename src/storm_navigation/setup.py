from setuptools import setup
import os
from glob import glob

package_name = 'storm_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'maps', 'labirinto'), glob('maps/labirinto/*')),
        (os.path.join('share', package_name, 'maps', 'poligoni'), glob('maps/poligoni/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='STORM team',
    maintainer_email='rob@example.com',
    description='Nav2 + TEB configuration and evaluation tools for STORM robot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_to_tf = storm_navigation.odom_to_tf:main',
            'evaluator = storm_navigation.evaluator:main',
            'run_evaluation = storm_navigation.run_evaluation:main',
            'benchmark_runner = storm_navigation.benchmark_runner:main',
        ],
    },
)
