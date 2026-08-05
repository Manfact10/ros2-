from setuptools import find_packages, setup

package_name = 'car_llm_examples'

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
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nanotrack = car_llm_examples.nanotrack:main',
            'vl_ocr = car_llm_examples.vl_ocr:main',
            'vllm_all_in_one = car_llm_examples.vllm_all_in_one:main',
            'vllm_anything_detect = car_llm_examples.vllm_anything_detect:main',
            'vllm_anything_track = car_llm_examples.vllm_anything_track:main',
            'vllm_navi_scene_understanding = car_llm_examples.vllm_navi_scene_understanding:main',
            'vllm_scene_understanding = car_llm_examples.vllm_scene_understanding:main',
            'vllm_shape_pick = car_llm_examples.vllm_shape_pick:main',
        ],
    },
)
