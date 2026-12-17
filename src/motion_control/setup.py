from setuptools import find_packages, setup

package_name = 'motion_control'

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
    description='Open-loop and odometry-based closed-loop square driving for TurtleBot3',
    license='TODO',
    entry_points={
        'console_scripts': [
            'open_loop_square = motion_control.open_loop_square:main',
            'closed_loop_square = motion_control.closed_loop_square:main',
        ],
    },
)
