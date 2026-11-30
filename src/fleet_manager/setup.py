from glob import glob

from setuptools import find_packages, setup

package_name = 'fleet_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/web', glob('web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nazlican',
    maintainer_email='uysalnazliican@gmail.com',
    description='SQLite dispatcher, Agent Cards and distributed CBAA task allocation',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'dispatcher = fleet_manager.dispatcher_node:main',
            'agent_card_publisher = fleet_manager.agent_card_publisher:main',
            'cbaa_agent = fleet_manager.cbaa_agent_node:main',
            'fleet_e2e_test = fleet_manager.fleet_e2e_test:main',
            'drpa = fleet_manager.drpa_node:main',
            'drpa_e2e_test = fleet_manager.drpa_e2e_test:main',
            'fleet_web_ui = fleet_manager.fleet_web_ui:main',
        ],
    },
)
