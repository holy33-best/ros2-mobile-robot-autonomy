from setuptools import find_packages, setup

package_name = 'treasure_hunt'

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
    description='Autonomous treasure hunt: zone-based exploration, Nav2, ArUco localisation with TF2',
    license='TODO',
    entry_points={
        'console_scripts': [
            'treasure_hunt = treasure_hunt.treasure_hunt_node:main',
            'image_node = treasure_hunt.image_node:main',
            'evaluation = treasure_hunt.eval_01_evaluation:main',
            'monitoring = treasure_hunt.eval_03_monitoring:main',
            'graphing = treasure_hunt.eval_04_graphing:main',
        ],
    },
)
