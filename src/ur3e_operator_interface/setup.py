from setuptools import setup

package_name = 'ur3e_operator_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', [
            'launch/operator_interface.launch.py',
            'launch/ur3e_full_operator.launch.py',
        ]),
        (f'share/{package_name}/config', [
            'config/ur3e_calibration.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Idir Messali',
    maintainer_email='messaliidir@gmail.com',
    description='Desktop operator interface for UR3e, Robotiq gripper, and Robotiq camera.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'operator_interface = ur3e_operator_interface.operator_interface:main',
        ],
    },
)
