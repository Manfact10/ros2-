from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'car_app'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yeahbot',
    maintainer_email='yeahbot@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'app_color_tracking = car_app.app_color_tracking:main',
            'app_lidar_controller = car_app.app_lidar_controller:main',
            'app_line_following = car_app.app_line_following:main',
            'app_hand_gesture_arm = car_app.app_hand_gesture_arm:main',
            'app_color_threshold = car_app.app_color_threshold:main',
        ],
    },
)
