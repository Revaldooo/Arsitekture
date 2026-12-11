from setuptools import find_packages, setup

package_name = 'robot_base'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],  # NOTE: pyserial via apt (python3-serial), JANGAN via pip
    zip_safe=True,
    maintainer='dho',
    maintainer_email='faldoekasaputra3@gmail.com',
    description='ESP32 serial bridge + differential-drive odometry',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'base_node = robot_base.base_node:main'
        ],
    },
)
