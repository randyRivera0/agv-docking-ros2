from setuptools import find_packages, setup

package_name = 'agv_guidance_pkg'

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
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='Nodos de guiado preciso y acoplamiento de AGV',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_simulator = agv_guidance_pkg.lidar_simulator:main',
            'proximity_processor = agv_guidance_pkg.proximity_processor:main',
            'docking_action_server = agv_guidance_pkg.docking_action_server:main',
            'docking_client = agv_guidance_pkg.docking_client:main',
            'console_monitor = agv_guidance_pkg.console_monitor:main',
        ],
    },
)
