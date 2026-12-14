from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'tango_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share',package_name,'launch'), glob("launch/*.launch.py")),
        (os.path.join('share',package_name,'config'), glob("config/*.yaml")),
        (os.path.join('share',package_name,'maps'), glob("maps/*.yaml")),
        (os.path.join('share',package_name,'maps'), glob("maps/*.pgm")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tango',
    maintainer_email='tango@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'tangobase_interface = tango_controller.tangobase_interface:main',
            'p2p_mqtt = tango_controller.p2p_mqtt:main',
            'p2p = tango_controller.p2p:main',
            'waypoint = tango_controller.waypoint:main',
            'follow_path = tango_controller.follow_path:main',
            'simple_mqtt = tango_controller.simple_mqtt:main',
        ],
    },
)
