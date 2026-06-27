from setuptools import find_packages, setup

package_name = 'firedrone_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team1-1a',
    maintainer_email='team1-1a@users.noreply.github.com',
    description='Drone controller, spray controller and mission state machine',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'drone_controller = firedrone_control.drone_controller:main',
            'spray_controller = firedrone_control.spray_controller:main',
            'mission_manager = firedrone_control.mission_manager:main',
            'flight_demo = firedrone_control.flight_demo:main',
        ],
    },
)
