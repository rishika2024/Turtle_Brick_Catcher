from setuptools import find_packages, setup

package_name = 'turtle_brick'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/run_turtle.launch.py']),
        ('share/' + package_name + '/launch', ['launch/show_turtle.launch.py']),
        ('share/' + package_name + '/launch', ['launch/turtle_arena.launch.py']),
        ('share/' + package_name + '/launch', ['launch/run_turtle.launch.xml']),
        ('share/' + package_name + '/launch', ['launch/show_turtle.launch.xml']),
        ('share/' + package_name + '/launch', ['launch/turtle_arena.launch.xml']),
        ('share/' + package_name + '/urdf', ['urdf/turtle.urdf.xacro']),
        ('share/' + package_name + '/urdf', ['urdf/turtle.xacro']),
        ('share/' + package_name + '/rviz', ['rviz/turtle_robot.rviz']),
        ('share/' + package_name + '/rviz', ['rviz/arena.rviz']),
        ('share/' + package_name + '/config', ['config/turtle.yaml']),
        ('share/' + package_name + '/test', ['test/test_brick_launch.py']),
    ],
   
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rishika2024',
    maintainer_email='berarishika@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
             'turtle_robot = turtle_brick.turtle_robot:main',
             'arena = turtle_brick.arena:main',
             'catcher = turtle_brick.catcher:main'
        ],
    },
)
