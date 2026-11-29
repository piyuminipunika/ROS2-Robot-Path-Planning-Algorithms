from setuptools import find_packages, setup

package_name = 'robopath_pso'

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
    maintainer='piyumi',
    maintainer_email='piyuminipunika123@gmail.com',
    description='Particle Swarm Optimization for autonomous robot path planning',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pso_planner = robopath_pso.pso_planner_node:main',
            'pso_path_follower = robopath_pso.path_follower_node:main',
        ],
    },
)
