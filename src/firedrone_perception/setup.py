from setuptools import find_packages, setup

package_name = 'firedrone_perception'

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
    description='Fire detection node (HSV now, YOLOv5-ready) for the firefighting drone simulator',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fire_detector = firedrone_perception.fire_detector:main',
        ],
    },
)
