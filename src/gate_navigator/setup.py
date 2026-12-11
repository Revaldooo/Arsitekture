from setuptools import find_packages, setup

package_name = 'gate_navigator'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dho',
    maintainer_email='faldoekasaputra3@gmail.com',
    description='Gate midpoint navigation FSM',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'navigator_node = gate_navigator.navigator_node:main',
            'twist_stamper = gate_navigator.sim_helpers:main_stamper',
            'odom_relay = gate_navigator.sim_helpers:main_relay',
        ],
    },
)
