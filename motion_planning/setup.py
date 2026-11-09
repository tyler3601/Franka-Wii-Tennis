from setuptools import find_packages, setup

package_name = 'motion_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['launch/pickplace.launch.xml']),
        ('share/' + package_name, ['config/planning_scene.yaml']),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['motion_planning/motion_planning_interface.py']),
        ('share/' + package_name, ['motion_planning/motion_planning.py']),
        ('share/' + package_name, ['motion_planning/robot_state.py']),
        ('share/' + package_name, ['motion_planning/planning_scene.py']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jonathan Wu',
    maintainer_email='zihongw2023@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pick_node = motion_planning.pick_node:main'
        ],
    },
)
