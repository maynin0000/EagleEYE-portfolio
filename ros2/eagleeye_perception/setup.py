from glob import glob

from setuptools import find_packages, setup

package_name = 'eagleeye_perception'

setup(
    name=package_name,
    version='0.1.0',
    # perception/ 하위 패키지도 같이 잡힌다.
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.json')),
    ],
    # numpy 는 LiDAR 점군 클러스터링에 쓴다. 파이썬 루프로는 10Hz 를 못 맞춘다.
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='MORAI 센서값 기반 측위·물체 인지 — /perception/pose · /perception/tracks 발행',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = eagleeye_perception.perception_node:main',
            'sensor_bridge = eagleeye_perception.sensor_bridge_node:main',
            'sensor_monitor = eagleeye_perception.sensor_monitor:main',
            'camera_lidar_fusion = eagleeye_perception.camera_lidar_fusion_node:main',
            'camera_tracks = eagleeye_perception.camera_tracks_node:main',
        ],
    },
)
