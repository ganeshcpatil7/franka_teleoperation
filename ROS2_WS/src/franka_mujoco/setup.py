from setuptools import find_packages, setup
import glob

package_name = 'franka_mujoco'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/franka_mujoco/franka_emika_panda', glob.glob('franka_emika_panda/*.xml')),
        ('share/franka_mujoco/franka_emika_panda/assets', glob.glob('franka_emika_panda/assets/*')),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ganesh',
    maintainer_email='ganesh@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        	'franka_mujoco_node = franka_mujoco.franka_mujoco_node:main',
            'moveit_dual_ik_node = franka_mujoco.moveit_dual_ik_node:main',
            'perception_control_node = franka_mujoco.perception_control_node:main',
        ],
    },
)
