from setuptools import find_packages, setup

package_name = 'rlai_perception'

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
    maintainer='aszune',
    maintainer_email='aszune@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'person_detector_node = rlai_perception.person_detector_node:main',
            'restricted_zone_monitor_node = rlai_perception.restricted_zone_monitor_node:main',
        ],
    },
)
