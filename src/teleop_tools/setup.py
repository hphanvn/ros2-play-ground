from setuptools import find_packages, setup

package_name = 'teleop_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 Teleop Playground',
    maintainer_email='maintainer@example.com',
    description='Python operator input, network fault injection, and MCAP synchronization tools.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleop_operator = teleop_tools.operator_node:main',
            'network_fault_injector = teleop_tools.fault_injector_node:main',
            'time_sync_logger = teleop_tools.time_sync_node:main',
            'mcap_inspector = teleop_tools.mcap_inspector:main',
        ],
    },
)
