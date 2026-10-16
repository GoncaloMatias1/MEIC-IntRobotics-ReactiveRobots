from glob import glob

from setuptools import setup

package_name = 'arena_robots'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.wbt')),
        ('share/' + package_name + '/protos', glob('protos/*.proto')),
        ('share/' + package_name + '/resource', glob('resource/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Webots arena with 5 differential-drive robots',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'circle_commander = arena_robots.circle_commander:main',
            'sonar_commander = arena_robots.circle_commander:main',
            'metrics_recorder = arena_robots.metrics_recorder:main',
        ],
    },
)
