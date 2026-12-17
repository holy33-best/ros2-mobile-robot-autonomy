from setuptools import find_packages, setup

package_name = 'aruco_perception'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jiashan Xu',
    maintainer_email='your.email@example.com',
    description='ArUco marker detection and marker-guided reactive navigation',
    license='TODO',
    entry_points={
        'console_scripts': [
            'marker_guided_controller = aruco_perception.marker_guided_controller:main',
            'image_node = aruco_perception.image_node:main',
        ],
    },
)
