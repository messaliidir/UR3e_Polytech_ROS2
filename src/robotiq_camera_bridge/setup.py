from setuptools import setup

package_name = 'robotiq_camera_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', ['launch/robotiq_camera_bridge.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Idir Messali',
    maintainer_email='messaliidir@gmail.com',
    description='Bridge the Robotiq Wrist Camera current.jpg HTTP endpoint into ROS 2 image topics.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robotiq_camera_bridge = robotiq_camera_bridge.robotiq_camera_bridge:main',
        ],
    },
)
