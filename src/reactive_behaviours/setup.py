from setuptools import find_packages, setup

package_name = 'reactive_behaviours'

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
    description='Priority-based reactive behaviours: obstacle avoidance, wall following and random walk',
    license='TODO',
    entry_points={
        'console_scripts': [
            'reactive_controller = reactive_behaviours.reactive_controller:main',
        ],
    },
)
