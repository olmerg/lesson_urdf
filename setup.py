from setuptools import setup
from glob import glob

package_name = 'lesson_urdf'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
        ('share/' + package_name + '/meshes/collision', glob('meshes/collision/*')),
        ('share/' + package_name + '/meshes/visual', glob('meshes/visual/*')),
        ('share/' + package_name + '/mujoco',
            glob('mujoco/*.md') + glob('mujoco/*.sh')),
        ('share/' + package_name + '/mujoco/models', glob('mujoco/models/*')),
        ('share/' + package_name + '/mujoco/scenes', glob('mujoco/scenes/*')),
        ('share/' + package_name + '/mujoco/experiments',
            glob('mujoco/experiments/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Olmer Garcia-Bedoya',
    maintainer_email='olmer@gmail.com',
    description='ROS 2 kinematics laboratory with a planar 3-DOF manipulator.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mujoco_simulator = lesson_urdf.mujoco_simulator:main',
            'mujoco_ros_bridge = lesson_urdf.mujoco_ros_bridge:main',
        ],
    },
)
