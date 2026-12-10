from setuptools import find_packages, setup

package_name = 'wii'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/camera.launch.xml',
                                               'launch/swing_controller.launch.xml',
                                               'launch/wii.launch.xml']),
        ('share/' + package_name + '/resources', ['resources/replay_template.png',
                                                  'resources/win_template.png']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='osmanmansurov',
    maintainer_email='ozzymansurov@gmail.com',
    description='A Ros2 Package for controlling a Franka Robot to play Wii Tennis',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'image_detection = wii.image_detection:main',
            'sample_publisher = wii.sample_publisher:main',
            'screen_projector = wii.screen_projector:main',
            'swing_controller = wii.swing_controller:main',
            'test_publisher = wii.test_publisher:main',
            'swing_logic = wii.swing_logic:main',

        ],
    },
)
