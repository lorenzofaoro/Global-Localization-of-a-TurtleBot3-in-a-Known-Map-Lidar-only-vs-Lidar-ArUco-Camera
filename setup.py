from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_localizer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lorenzo',
    maintainer_email='lorenzo@todo.todo',
    description='Global localization (lidar, optional camera + ArUco) and navigation of a TurtleBot3 with Nav2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'global_localizer = robot_localizer.global_localizer:main',
            'run_trials = robot_localizer.run_trials:main',
            'aruco_localizer = robot_localizer.aruco_localizer:main',
            'camera_localizer = robot_localizer.camera_localizer:main',
            'run_trials_camera = robot_localizer.run_trials_camera:main',
        ],
    },
)
