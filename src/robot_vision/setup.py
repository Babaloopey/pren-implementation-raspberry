from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pren12',
    maintainer_email='pren12@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_driver = robot_vision.camera_driver:main',
            'frame_saver = robot_vision.frame_saver:main',
            'bone_detector = robot_vision.bone_detector:main',
            'gesture_detector = robot_vision.gesture_detector:main',
            'vlc_streamer = robot_vision.vlc_streamer:main',
        ],
    },
)
