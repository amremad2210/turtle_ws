from setuptools import find_packages, setup
from glob import glob

package_name = 'turtle_shapes'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amremad2210',
    maintainer_email='amremad2210@todo.todo',
    description='Draw parametric shapes in turtlesim.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
        'shape_node = turtle_shapes.shape_node:main',
        'turtle_commander = turtle_shapes.turtle_commander:main',
        ],
    },
)
