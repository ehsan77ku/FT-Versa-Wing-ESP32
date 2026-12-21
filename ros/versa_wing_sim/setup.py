from setuptools import find_packages, setup

package_name = 'versa_wing_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/bridge.yaml']),
        ('share/' + package_name + '/launch', ['launch/sim.launch.py'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ehsan',
    maintainer_email='ehsankushan@gmail.com',
    description='This package is intended to simulate the flight of FT Versa wing and tune PID gains',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': ['vrx = versa_wing_sim.virtual_rx:main'
        ],
    },
)
