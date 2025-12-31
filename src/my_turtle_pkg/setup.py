from setuptools import find_packages, setup
import os 
from glob import glob
package_name = 'my_turtle_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']), 
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mg0220',
    maintainer_email='mg0220@naver.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'circle_node = my_turtle_pkg.circle_turtle:main',
            'line_follow = my_turtle_pkg.auto:main',
            'map = my_turtle_pkg.map:main',
            'goal = my_turtle_pkg.goal:main',
            'astar = my_turtle_pkg.astar:main',
           

        ],
    },
)
