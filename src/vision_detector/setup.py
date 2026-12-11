from setuptools import find_packages, setup

package_name = 'vision_detector'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],  # NOTE: opencv/numpy via apt (python3-opencv, python3-numpy), JANGAN via pip agar cv_bridge tidak rusak
    zip_safe=True,
    maintainer='dho',
    maintainer_email='faldoekasaputra3@gmail.com',
    description='HSV red/green gate detection with midpoint target',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vision_node = vision_detector.vision_node:main'
        ],
    },
)
