from glob import glob
from setuptools import setup

package_name = 'unified_manip'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name] + [package_name + '.' + p for p in ('controllers', 'planners', 'grippers', 'perception', 'pick_place')],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config/arms', glob('config/arms/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', ['config/ompl_planning.yaml']),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['manager = unified_manip.manager_node:main', 'fake_joint_states = unified_manip.fake_joint_states:main', 'perception = unified_manip.perception.pointcloud_node:main', 'pick_place = unified_manip.pick_place.node:main', 'gazebo_sync = unified_manip.gazebo_sync:main']},
)
