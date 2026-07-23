from setuptools import find_packages, setup

package_name = 'robot_controller'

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
    maintainer='vikk',
    maintainer_email='vikk@todo.todo',
    description='Robot controller package',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'error_node          = robot_controller.error_node:main',
            'pid_node            = robot_controller.pid_node:main',
            'avoidance_node      = robot_controller.avoidance_node:main',
            'logger_node         = robot_controller.logger_node:main',
            'fuzzy_node          = robot_controller.fuzzy_node:main',
            'viz_node            = robot_controller.viz_node:main',
            'dwa_node            = robot_controller.dwa_node:main',
            'mpc_node            = robot_controller.mpc_node:main',
            'global_planner_node = robot_controller.global_planner_node:main',
        ],
    },
)
