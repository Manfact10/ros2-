from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'car_llm'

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
            # 'app_hand_gesture_arm = car_app.app_hand_gesture_arm:main',
            'color_rect_pick = car_llm.color_rect_pick:main',
            'garbage_class = car_llm.garbage_class:main',
            'navi_color_pick = car_llm.navi_color_pick:main',
            'navi_color_pick_signal = car_llm.navi_color_pick_signal:main',
            'cli_chat = car_llm.cli_chat:main',
            'tts_test = car_llm.tts_test:main',
        ],
    },
)
