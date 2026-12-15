from glob import glob
from setuptools import setup

package_name = 'unified_manip'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.controllers', package_name + '.planners'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config/arms', glob('config/arms/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['manager = unified_manip.manager_node:main']},
)
