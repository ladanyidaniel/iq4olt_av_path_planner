from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'parkolohaz_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.[pxy][yma]*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.txt')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ladányi Dániel',
    maintainer_email='todo@todo.com',
    description='Parkolóház-labirintus útvonaltervezés A*-gal és pure pursuit követéssel',
    license='GNU General Public License v3.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_publisher = parkolohaz_planner.map_publisher:main',
            'planner = parkolohaz_planner.planner_node:main',
            'vehicle_sim = parkolohaz_planner.vehicle_sim:main',
            'pure_pursuit = parkolohaz_planner.pure_pursuit_node:main',
            'world_viz = parkolohaz_planner.world_viz:main',
        ],
    },
)
