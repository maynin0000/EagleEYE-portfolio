from setuptools import find_packages, setup


package_name = 'eagleeye_video_bridge'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EagleEYE Team',
    maintainer_email='eagleeye@example.com',
    description='ROS 2 카메라 입력 검증과 MediaMTX WHIP 영상 송출',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_probe = eagleeye_video_bridge.camera_probe_node:main',
            'camera_whip = eagleeye_video_bridge.camera_whip_node:main',
        ],
    },
)
