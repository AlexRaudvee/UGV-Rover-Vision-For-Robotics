from glob import glob

from setuptools import setup

package_name = 'l3s1_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'maze_tf = l3s1_mapping.maze_tf:main',
        'maze_route = l3s1_mapping.maze_route:main',
        'maze_drive = l3s1_mapping.maze_drive:main',
        'maze_explore = l3s1_mapping.maze_explore:main',
    ]},
)
